package xscache.openLLC

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import xscache.chi._

class PrismVictim(implicit p: Parameters) extends LLCBundle {
  val set = UInt(setBits.W)
  val way = UInt(wayBits.W)
  val tag = UInt(tagBits.W)
  val epoch = UInt(8.W)
  val data = new DSBlock
}

/** A reserved writeback slot is released only after Comp and all external data beats. */
class PrismWriteback(implicit p: Parameters) extends LLCModule with HasCHIOpcodes {
  val io = IO(new Bundle {
    val victim = Flipped(Decoupled(new PrismVictim))
    val complete = Decoupled(new Bundle {
      val set = UInt(setBits.W)
      val way = UInt(wayBits.W)
      val tag = UInt(tagBits.W)
      val epoch = UInt(8.W)
      val error = Bool()
    })
    val request = Decoupled(new Task)
    val data = Decoupled(new TaskWithData)
    val response = Flipped(Valid(new CHIRSP))
    val externalRequest = Flipped(Valid(new CHIREQ))
    val externalData = Flipped(Valid(new CHIDAT))
    val bank = Input(UInt(bankBits.W))
    val nodeID = Input(UInt(NODEID_WIDTH.W))
    val busy = Output(Bool())
    val activeDbid = Valid(UInt(DBID_WIDTH.W))
    val rejected = Output(UInt(64.W))
  })

  require(beatSize == 2 && banks == 4)
  val busy = RegInit(false.B)
  val victim = Reg(new PrismVictim)
  val requestSent = RegInit(false.B)
  val requestExternal = RegInit(false.B)
  val haveDbid = RegInit(false.B)
  val haveComp = RegInit(false.B)
  val dataQueued = RegInit(false.B)
  val externalBeats = RegInit(0.U(beatSize.W))
  val error = RegInit(false.B)
  val dbid = Reg(UInt(DBID_WIDTH.W))
  val target = Reg(UInt(SRCID_WIDTH.W))
  val rejected = RegInit(0.U(64.W))
  val requestId = Cat(0.U(1.W), io.bank, Fill(TXNID_WIDTH - bankBits - 1, true.B))

  io.busy := busy
  io.activeDbid.valid := busy && haveDbid
  io.activeDbid.bits := dbid
  io.rejected := rejected
  io.victim.ready := !busy
  io.complete.valid := busy && requestExternal && haveDbid && haveComp && dataQueued && externalBeats.andR
  io.complete.bits.set := victim.set
  io.complete.bits.way := victim.way
  io.complete.bits.tag := victim.tag
  io.complete.bits.epoch := victim.epoch
  io.complete.bits.error := error
  io.request.valid := busy && !requestSent
  io.request.bits := 0.U.asTypeOf(new Task)
  io.request.bits.bank := io.bank
  io.request.bits.set := victim.set
  io.request.bits.tag := victim.tag
  io.request.bits.size := offsetBits.U
  io.request.bits.reqID := requestId
  io.request.bits.srcID := io.nodeID
  io.request.bits.tgtID := 0.U
  io.request.bits.txnID := requestId
  io.request.bits.chiOpcode := WriteNoSnpFull
  io.request.bits.memAttr := MemAttr()
  // The production OpenNCB requires first-attempt requests with PCrdType zero.
  io.request.bits.allowRetry := true.B
  io.request.bits.pCrdType := 0.U

  io.data.valid := busy && requestExternal && haveDbid && !dataQueued
  io.data.bits.task := io.request.bits
  io.data.bits.task.tgtID := target
  io.data.bits.task.txnID := dbid
  io.data.bits.task.chiOpcode := NonCopyBackWrData
  io.data.bits.data := victim.data

  when(io.victim.fire) {
    victim := io.victim.bits
    busy := true.B
    requestSent := false.B
    requestExternal := false.B
    haveDbid := false.B
    haveComp := false.B
    dataQueued := false.B
    externalBeats := 0.U
    error := false.B
  }
  when(io.request.fire) { requestSent := true.B }
  when(io.data.fire) { dataQueued := true.B }

  val requestObserved = io.externalRequest.valid && busy && io.externalRequest.bits.txnID === requestId
  val requestValid = requestSent && !requestExternal && io.externalRequest.bits.srcID === 2.U &&
    io.externalRequest.bits.tgtID === 0.U && io.externalRequest.bits.opcode === WriteNoSnpFull &&
    io.externalRequest.bits.addr === Cat(victim.tag, victim.set, io.bank, 0.U(offsetBits.W)) &&
    io.externalRequest.bits.size === 6.U && io.externalRequest.bits.allowRetry &&
    io.externalRequest.bits.pCrdType === 0.U
  when(requestObserved && requestValid) { requestExternal := true.B }

  val responseObserved = io.response.valid && busy && io.response.bits.txnID === requestId
  val withDbid = io.response.bits.opcode === CompDBIDResp || io.response.bits.opcode === DBIDResp
  val withComp = io.response.bits.opcode === CompDBIDResp || io.response.bits.opcode === Comp
  val responseMatches = responseObserved && requestExternal && io.response.bits.srcID === 0.U &&
    io.response.bits.tgtID === 2.U && (withDbid || withComp) &&
    (!withDbid || !haveDbid && io.response.bits.dbID < 64.U) && (!withComp || !haveComp)
  when(responseMatches) {
    when(withDbid) {
      dbid := io.response.bits.dbID
      target := io.response.bits.srcID
      haveDbid := true.B
    }
    when(withComp) {
      haveComp := true.B
    }
    when(io.response.bits.respErr.orR) { error := true.B }
  }

  val dataObserved = io.externalData.valid && busy && haveDbid &&
    io.externalData.bits.opcode === NonCopyBackWrData && io.externalData.bits.txnID === dbid &&
    io.externalData.bits.tgtID === target
  val legalBeat = io.externalData.bits.dataID === 0.U || io.externalData.bits.dataID === 2.U
  val beat = io.externalData.bits.dataID(1)
  val dataMatches = dataObserved && requestExternal && dataQueued && legalBeat && !externalBeats(beat) &&
    io.externalData.bits.srcID === 2.U && io.externalData.bits.be.andR &&
    io.externalData.bits.data === victim.data.data(beat).data
  when(dataMatches) {
    externalBeats := externalBeats | UIntToOH(beat, beatSize)
  }
  val failures = PopCount(Seq(requestObserved && !requestValid, responseObserved && !responseMatches,
    dataObserved && !dataMatches))
  rejected := rejected + failures
  when(busy) { assert(io.nodeID === 2.U, "PRISM writeback requires the frozen single-RN OpenNCB endpoints") }
  when(io.complete.fire) { busy := false.B }
  val diagnostic = new xscache.prism.PrismTrace(cacheParams.prism.exists(_.trace))
  diagnostic("writeback_request", requestObserved, "bank" -> io.bank,
    "set" -> victim.set, "way" -> victim.way, "tag" -> victim.tag,
    "epoch" -> victim.epoch, "txn" -> requestId, "matched" -> requestValid,
    "addr" -> io.externalRequest.bits.addr, "allowRetry" -> io.externalRequest.bits.allowRetry,
    "pCrdType" -> io.externalRequest.bits.pCrdType)
  diagnostic("writeback_response", responseObserved, "bank" -> io.bank,
    "txn" -> io.response.bits.txnID, "dbid" -> io.response.bits.dbID,
    "opcode" -> io.response.bits.opcode, "matched" -> responseMatches,
    "srcID" -> io.response.bits.srcID, "tgtID" -> io.response.bits.tgtID,
    "respErr" -> io.response.bits.respErr)
  diagnostic("writeback_data", dataObserved, "bank" -> io.bank, "dbid" -> dbid,
    "beat" -> io.externalData.bits.dataID, "matched" -> dataMatches,
    "txn" -> io.externalData.bits.txnID, "srcID" -> io.externalData.bits.srcID,
    "tgtID" -> io.externalData.bits.tgtID, "be" -> io.externalData.bits.be)
  diagnostic("writeback_complete", io.complete.fire, "bank" -> io.bank,
    "set" -> victim.set, "way" -> victim.way, "tag" -> victim.tag,
    "epoch" -> victim.epoch, "error" -> error)
}
