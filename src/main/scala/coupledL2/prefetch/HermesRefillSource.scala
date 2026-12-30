package xscache.coupledL2.prefetch

import chisel3._
import chisel3.util._
import zhujiang.chi.ReturnDataSource

/** Assemble provenance alongside refill beats. Only consistent, error-free,
  * explicitly identified returns train Hermes. This never controls data READY.
  */
class HermesRefillSource(sourceBits: Int) extends Module {
  val io = IO(new Bundle {
    val clear = Input(Bool())
    val priorError = Input(Bool())
    val responseComplete = Input(Bool())
    val beat = Flipped(Valid(new Bundle {
      val source = UInt(sourceBits.W)
      val last = Bool()
      val error = Bool()
    }))
    val result = Valid(Bool())
  })
  private val seen = RegInit(false.B)
  private val source = Reg(UInt(sourceBits.W))
  private val bad = RegInit(false.B)
  private val beatBad = io.beat.bits.error || !ReturnDataSource.known(io.beat.bits.source)
  private val mismatch = seen && source =/= io.beat.bits.source
  io.result.valid := !io.clear && io.responseComplete && io.beat.valid && io.beat.bits.last && seen &&
    !io.priorError && !bad && !beatBad && !mismatch
  io.result.bits := ReturnDataSource.memory(io.beat.bits.source)
  when(io.clear) {
    seen := false.B
    bad := false.B
  }.elsewhen(io.beat.valid) {
    seen := !io.beat.bits.last
    source := io.beat.bits.source
    bad := !io.beat.bits.last && (bad || beatBad || mismatch || io.priorError)
  }
}
