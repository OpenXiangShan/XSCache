package xscache.openLLC

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import xscache.chi._

class BandwidthOrigin(implicit p: Parameters) extends LLCBundle {
  val txnID = UInt(TXNID_WIDTH.W)
  val ssqosid = UInt(10.W)
}

class BandwidthBeat(implicit p: Parameters) extends BandwidthOrigin {
  val exempt = Bool()
  val bytes = UInt(log2Ceil(beatBytes + 1).W)
}

class BandwidthEvents(implicit p: Parameters) extends LLCBundle {
  val writeReq = Valid(new BandwidthOrigin)
  val read = Valid(new BandwidthBeat)
  val write = Valid(new BandwidthBeat)
  val error = Bool()
}

class ReadRecord(implicit p: Parameters) extends BandwidthOrigin {
  val exempt = Bool()
  val valid = Bool()
  val beats = UInt(beatSize.W)
  def ownsID: Bool = valid
}

class WriteRecord(implicit p: Parameters) extends ReadRecord {
  val dbid = Valid(UInt(DBID_WIDTH.W))
  val complete = Bool()
  val transferred = Bool()
  override def ownsID: Bool = valid && !(complete && transferred)
}

class BandwidthMonitor(implicit p: Parameters) extends LLCModule with HasCHIOpcodes {
  val io = IO(new Bundle {
    val req = Flipped(Valid(new CHIREQ))
    val urgent = Input(Bool())
    val ssqosid = Input(UInt(10.W))
    val rxdat = Flipped(Valid(new CHIDAT))
    val rxrsp = Flipped(Valid(new CHIRSP))
    val txdat = Flipped(Valid(new CHIDAT))
    val transfer = Flipped(Valid(UInt(TXNID_WIDTH.W)))
    val origin = Input(new BandwidthOrigin)
    val events = Output(new BandwidthEvents)
  })

  val reads = RegInit(0.U.asTypeOf(Vec(mshrs.response + mshrs.refill, new ReadRecord)))
  val writes = RegInit(0.U.asTypeOf(Vec(mshrs.memory + 1, new WriteRecord)))
  val request = io.req.bits
  val issueRead = io.req.valid && request.opcode === ReadNoSnp
  val issueWrite = io.req.valid && request.opcode === WriteNoSnpFull
  val events = io.events

  def allocate(entries: Seq[ReadRecord], issue: Bool): Bool = {
    val free = VecInit(entries.map(entry => !entry.valid)).asUInt
    val reuse = entries.map(entry => entry.ownsID && entry.txnID === request.txnID).reduce(_ || _)
    val accept = issue && free.orR && !reuse
    val selected = PriorityEncoderOH(free)
    entries.zipWithIndex.foreach { case (entry, index) =>
      when(accept && selected(index)) {
        entry := 0.U.asTypeOf(entry)
        entry.valid := true.B
        entry.txnID := request.txnID
        entry.ssqosid := io.ssqosid
        entry.exempt := issueWrite || io.urgent
      }
    }
    accept
  }

  val readAccepted = allocate(reads.toSeq, issueRead)
  val writeAccepted = allocate(writes.toSeq, issueWrite)
  events.writeReq.valid := writeAccepted
  events.writeReq.bits.txnID := request.txnID
  events.writeReq.bits.ssqosid := io.ssqosid

  def beatMask(data: CHIDAT): UInt =
    VecInit((0 until beatSize).map(index => data.dataID === (index * beatBytes / 16).U)).asUInt

  val incoming = io.rxdat.bits
  val readMask = beatMask(incoming)
  val readHits = reads.map(entry => entry.valid && entry.txnID === incoming.txnID)
  val read = Mux1H(readHits, reads)
  events.read.valid := io.rxdat.valid && incoming.opcode === CompData && PopCount(readHits) === 1.U &&
    readMask.orR && !(read.beats & readMask).orR
  events.read.bits.txnID := incoming.txnID
  events.read.bits.ssqosid := read.ssqosid
  events.read.bits.bytes := beatBytes.U
  events.read.bits.exempt := read.exempt
  reads.zip(readHits).foreach { case (entry, hit) =>
    when(events.read.valid && hit) {
      val next = entry.beats | readMask
      entry.beats := next
      entry.valid := !next.andR
    }
  }

  val response = io.rxrsp.bits
  val hasDbid = response.opcode === DBIDResp || response.opcode === CompDBIDResp
  val hasComp = response.opcode === Comp || response.opcode === CompDBIDResp
  val rspHits = writes.map(entry => entry.ownsID && entry.txnID === response.txnID)
  val pending = Mux1H(rspHits, writes)
  val rspAccepted = io.rxrsp.valid && PopCount(rspHits) === 1.U && (hasDbid || hasComp) &&
    !(hasDbid && pending.dbid.valid || hasComp && pending.complete)

  val outgoing = io.txdat.bits
  val writeMask = beatMask(outgoing)
  val transferHits = writes.map(entry => entry.valid && !entry.transferred && entry.txnID === io.transfer.bits)
  val transferAccepted = io.transfer.valid && PopCount(transferHits) === 1.U
  val writeHits = writes.map(entry => entry.valid && entry.transferred && !entry.beats.andR &&
    entry.txnID === io.origin.txnID)
  val write = Mux1H(writeHits, writes)
  events.write.valid := io.txdat.valid && outgoing.opcode === NonCopyBackWrData && PopCount(writeHits) === 1.U &&
    write.dbid.valid && write.dbid.bits === outgoing.txnID && write.ssqosid === io.origin.ssqosid &&
    writeMask.orR && !(write.beats & writeMask).orR
  events.write.bits.txnID := io.origin.txnID
  events.write.bits.ssqosid := io.origin.ssqosid
  events.write.bits.bytes := PopCount(outgoing.be)
  events.write.bits.exempt := true.B
  writes.indices.foreach { index =>
    val entry = writes(index)
    when(transferAccepted && transferHits(index)) { entry.transferred := true.B }
    val rsp = rspAccepted && rspHits(index)
    val dat = events.write.valid && writeHits(index)
    val nextBeats = entry.beats | Mux(dat, writeMask, 0.U)
    val complete = entry.complete || rsp && hasComp
    when(rsp && hasDbid) {
      entry.dbid.valid := true.B
      entry.dbid.bits := response.dbID
    }
    when(rsp || dat) {
      entry.beats := nextBeats
      entry.complete := complete
      entry.valid := !(complete && nextBeats.andR)
    }
  }

  events.error := io.req.valid && !(readAccepted || writeAccepted) || io.rxdat.valid && !events.read.valid ||
    io.rxrsp.valid && !rspAccepted || io.transfer.valid && !transferAccepted || io.txdat.valid && !events.write.valid
  assert(!events.error, "Invalid SN bandwidth transaction or beat")
}
