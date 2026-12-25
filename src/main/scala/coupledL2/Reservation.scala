package xscache.coupledL2

import chisel3._
import chisel3.util._

class ReservationPort(lineBits: Int) extends Bundle {
  val current = Flipped(Valid(UInt(lineBits.W)))
  val reserve = Valid(UInt(lineBits.W))
  val snoop = Valid(UInt(lineBits.W))
  val discard = Valid(UInt(lineBits.W))
  val consume = Output(Bool())
}

class Reservation(banks: Int, lineBits: Int) extends Module {
  val io = IO(new Bundle {
    val slices = Flipped(Vec(banks, new ReservationPort(lineBits)))
    val clearL2RS = Input(Bool())
  })

  val owner = RegInit(0.U(log2Up(banks).W))
  val line = Reg(UInt(lineBits.W))
  val valid = RegInit(false.B)
  val reserve = VecInit(io.slices.map(_.reserve.valid))
  val consume = io.slices.map(_.consume).reduce(_ || _)
  assert(PopCount(reserve) <= 1.U)
  assert(!(reserve.asUInt.orR && (consume || io.clearL2RS)))

  when (reserve.asUInt.orR) {
    valid := true.B
    owner := OHToUInt(reserve)
    line := Mux1H(reserve, io.slices.map(_.reserve.bits))
  }
  for ((port, index) <- io.slices.zipWithIndex) {
    port.current.valid := valid && owner === index.U && !io.clearL2RS
    port.current.bits := line
  }
}
