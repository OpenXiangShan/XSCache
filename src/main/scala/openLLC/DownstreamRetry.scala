package xscache.openLLC

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import xscache.chi._

class RetryRequest(implicit p: Parameters) extends LLCBundle {
  val valid = Bool()
  val waiting = Bool()
  val recipient = UInt(TGTID_WIDTH.W)
  val request = new CHIREQ
}

class DownstreamRetry(implicit p: Parameters) extends LLCModule with HasCHIOpcodes {
  val io = IO(new Bundle {
    val up = Flipped(new DecoupledNoSnpPortIO)
    val down = new DecoupledNoSnpPortIO
  })

  val depth = cacheParams.retryEntries
  require(depth >= 2)
  val requests = RegInit(VecInit(Seq.fill(depth)(0.U.asTypeOf(new RetryRequest))))
  val available = VecInit(requests.map(entry => !entry.valid))
  val rsp = io.down.rx.rsp
  val dat = io.down.rx.dat
  val reject = rsp.bits.opcode === RetryAck
  val grant = rsp.bits.opcode === PCrdGrant
  val local = reject || grant

  io.down.tx.dat <> io.up.tx.dat
  io.up.rx.dat <> dat
  io.up.rx.rsp.valid := rsp.valid && !local
  io.up.rx.rsp.bits := rsp.bits
  rsp.ready := local || io.up.rx.rsp.ready

  def matches(entry: RetryRequest, id: UInt, target: UInt): Bool =
    entry.valid && !entry.waiting && entry.request.txnID === id &&
      (!id(TXNID_WIDTH - 1) || entry.request.srcID === target)

  val rejected = requests.map(entry => matches(entry, rsp.bits.txnID, rsp.bits.tgtID))
  when(rsp.fire && reject) {
    assert(PopCount(rejected) === 1.U, "Unmatched SN RetryAck")
  }
  requests.zip(rejected).foreach { case (entry, matchRsp) =>
    val matchData = dat.fire && matches(entry, dat.bits.txnID, dat.bits.tgtID)
    when(rsp.fire && matchRsp && reject) {
      assert(!matchData, "Rejected request already returned data")
      entry.waiting := true.B
      entry.recipient := rsp.bits.tgtID
      entry.request.allowRetry := false.B
      entry.request.pCrdType := rsp.bits.pCrdType
      entry.request.tgtID := rsp.bits.srcID
    }.elsewhen(matchData || (rsp.fire && !local && matchRsp)) {
      entry.valid := false.B
    }
  }

  val credits = RegInit(VecInit(Seq.fill(depth)(0.U.asTypeOf(Valid(new Bundle {
    val source = UInt(SRCID_WIDTH.W)
    val recipient = UInt(TGTID_WIDTH.W)
    val kind = UInt(PCRDTYPE_WIDTH.W)
  })))))
  val freeCredit = VecInit(credits.map(entry => !entry.valid))
  when(rsp.fire && grant) {
    assert(freeCredit.asUInt.orR, "Unexpected excess protocol credit")
    val credit = credits(PriorityEncoder(freeCredit))
    credit.valid := true.B
    credit.bits.source := rsp.bits.srcID
    credit.bits.recipient := rsp.bits.tgtID
    credit.bits.kind := rsp.bits.pCrdType
  }
  val replay = Module(new RRArbiter(UInt(log2Ceil(depth).W), depth))
  requests.zip(replay.io.in).foreach { case (entry, port) =>
    val candidates = credits.map(credit => credit.valid && credit.bits.source === entry.request.tgtID &&
      credit.bits.recipient === entry.recipient && credit.bits.kind === entry.request.pCrdType)
    port.valid := entry.valid && entry.waiting && VecInit(candidates).asUInt.orR
    port.bits := PriorityEncoder(candidates)
  }
  when(replay.io.out.fire) {
    credits(replay.io.out.bits).valid := false.B
    requests(replay.io.chosen).valid := false.B
  }

  val incoming = io.up.tx.req
  val selected = Module(new Queue(new CHIREQ, 1, pipe = true, flow = true))
  val outgoing = selected.io.enq
  io.down.tx.req <> selected.io.deq
  val room = !incoming.bits.allowRetry || available.asUInt.orR
  replay.io.out.ready := outgoing.ready
  incoming.ready := outgoing.ready && room && !replay.io.out.valid
  outgoing.valid := replay.io.out.valid || (incoming.valid && room)
  outgoing.bits := Mux(replay.io.out.valid, requests(replay.io.chosen).request, incoming.bits)
  when(incoming.fire && incoming.bits.allowRetry) {
    val entry = requests(PriorityEncoder(available))
    entry.valid := true.B
    entry.waiting := false.B
    entry.request := incoming.bits
  }
}
