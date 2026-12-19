package xscache.prism

import chisel3._
import chisel3.util._

class PrismWindow extends Bundle {
  val llcHits = UInt(64.W)
  val llcLoads = UInt(64.W)
  val useful = UInt(64.W)
  val queued = UInt(64.W)
  val failed = UInt(64.W)
  val markovWays = UInt(4.W)
}

class PrismAllocation extends Bundle {
  val markovWays = UInt(4.W)
  val patWays = UInt(2.W)
}

/** Integer BMP comparison, using one shared multiplier over two cycles. */
class PrismAllocationPolicy(windowLength: Int = 100000) extends Module {
  require(windowLength > 0)
  val io = IO(new Bundle {
    val window = Flipped(Decoupled(new PrismWindow))
    val allocation = Decoupled(new PrismAllocation)
  })

  val idle :: multiplyHits :: multiplyUseful :: compare :: respond :: Nil = Enum(5)
  val state = RegInit(idle)
  val window = Reg(new PrismWindow)
  val hitProduct = Reg(UInt(128.W))
  val usefulProduct = Reg(UInt(128.W))
  val allocation = Reg(new PrismAllocation)
  val hits = Mux(window.llcLoads.orR, window.llcHits, 0.U)
  val loads = Mux(window.llcLoads.orR, window.llcLoads, 1.U)
  val useful = Mux(window.queued.orR, window.useful, 0.U)
  val queued = Mux(window.queued.orR, window.queued, 1.U)
  val multiplierA = Mux(state === multiplyHits, hits, useful)
  val multiplierB = Mux(state === multiplyHits, queued, loads)
  val product = multiplierA * multiplierB
  val weightedHits = (hitProduct << 1) +& hitProduct
  val weightedUseful = usefulProduct << 1

  io.window.ready := state === idle
  io.allocation.valid := state === respond
  io.allocation.bits := allocation
  when(io.window.fire) {
    assert(io.window.bits.markovWays === 1.U || io.window.bits.markovWays === 8.U)
    assert(io.window.bits.llcHits <= io.window.bits.llcLoads)
    window := io.window.bits
    state := multiplyHits
  }
  when(state === multiplyHits) {
    hitProduct := product
    state := multiplyUseful
  }
  when(state === multiplyUseful) {
    usefulProduct := product
    state := compare
  }
  when(state === compare) {
    allocation.markovWays := Mux(weightedHits === weightedUseful, window.markovWays,
      Mux(weightedHits > weightedUseful, 1.U, 8.U))
    val failures = window.failed * 100.U
    allocation.patWays := Mux(failures >= (BigInt(windowLength) * 30).U, 2.U,
      Mux(failures >= (BigInt(windowLength) * 15).U, 1.U, 0.U))
    state := respond
  }
  when(io.allocation.fire) { state := idle }
}
