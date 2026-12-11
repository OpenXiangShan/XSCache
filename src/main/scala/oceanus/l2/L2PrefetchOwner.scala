package oceanus.l2

import chisel3._
import chisel3.util._

object L2PrefetchOwnerKind {
  val None = 0
  val Prefetch = 1
  val Demand = 2
}

/** Observation only, attached to the existing TSHR address/lifetime. No PA
  * storage or protocol feedback. Tracks a proven compatible cold-read/install
  * responsibility, including RetryAck/PCrdGrant gaps and write arbitration.
  */
class L2PrefetchOwner extends Module {
  val io = IO(new Bundle {
    val start = Flipped(Valid(UInt(2.W)))
    val replace = Input(Bool())
    val cancel = Input(Bool())
    val retire = Input(Bool())
    val dirAccept = Input(Bool())
    val dataAccept = Input(Bool())
    val dirDone = Input(Bool())
    val dataDone = Input(Bool())
    val lineValid = Input(Bool())
    val kind = Output(UInt(2.W))
  })
  val owner = RegInit(0.U(2.W))
  val dirAccepted = RegInit(false.B)
  val dataAccepted = RegInit(false.B)
  val installed = dirAccepted && dataAccepted && io.dirDone && io.dataDone && io.lineValid
  val killed = io.cancel || io.retire || io.replace || installed
  // Pre-edge owner, with same-edge cancellation/completion suppression. The
  // incoming REQ (in the separate RBE) never changes this combinational value.
  io.kind := Mux(killed, 0.U, owner)
  when(owner =/= 0.U) {
    when(io.dirAccept) { dirAccepted := true.B }
    when(io.dataAccept) { dataAccepted := true.B }
  }
  when(killed) { owner := 0.U }
  when(io.start.valid && !io.cancel && !io.retire) {
    owner := io.start.bits
    dirAccepted := false.B
    dataAccepted := false.B
  }
}
