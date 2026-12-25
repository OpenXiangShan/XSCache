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
}
