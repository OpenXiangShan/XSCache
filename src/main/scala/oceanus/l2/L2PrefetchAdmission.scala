package oceanus.l2

import chisel3._
import chisel3.util._
import oceanus.compactchi.FlitREQ
import org.chipsalliance.cde.config.Parameters

/** Combinational prefetch-only history boundary. A miss must handshake with
  * the real mixed REQ arbiter/allocator; a hit can drain independently.
  * No new queue, address history, replacement policy or outstanding merge.
  */
class L2PrefetchAdmission(implicit val p: Parameters) extends Module with HasL2Params {
  val io = IO(new Bundle {
    val in = Flipped(Decoupled(new FlitREQ))
    val out = Decoupled(new FlitREQ)
    val lookup = Valid(UInt((paramL2.physicalAddrWidth - 6).W))
    val hit = Input(Bool())
    val filtered = Output(Bool())
  })
  io.lookup.valid := io.in.valid
  io.lookup.bits := io.in.bits.Addr >> 6
  val drop = paramL2.prefetchHistoryFilterEnable.B && io.hit
  io.out.bits := io.in.bits
  io.out.valid := io.in.valid && !drop
  io.in.ready := drop || io.out.ready
  io.filtered := io.in.fire && drop
  assert(!(io.filtered && io.out.fire), "history consumption is not allocator admission")
}
