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
