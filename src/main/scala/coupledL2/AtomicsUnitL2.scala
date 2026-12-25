package xscache.coupledL2

import chisel3._
import chisel3.util._

class AtomicsUnitL2 extends Module {
  val io = IO(new Bundle {
    val kind = Input(UInt(4.W))
    val size = Input(UInt(3.W))
    val oldValue = Input(UInt(128.W))
    val operands = Input(new AtomicOperands)
    val result = Output(UInt(128.W))
    val write = Output(Bool())

    def old: UInt = oldValue
  })

  val mask = FillInterleaved(8, AtomicBytes.mask(io.size))
  val left = io.oldValue(63, 0) & mask(63, 0)
  val right = io.operands.data(63, 0) & mask(63, 0)
  val signed = io.kind === L2Atomic.min || io.kind === L2Atomic.max
  val sign = Mux(signed, mask(63, 0) ^ (mask(63, 0) >> 1), 0.U)
  val less = (left ^ sign) < (right ^ sign)
  val minimum = Mux(less, left, right)
  val maximum = Mux(less, right, left)
  val value = MuxLookup(io.kind, right)(Seq(
    L2Atomic.min  -> minimum,
    L2Atomic.minu -> minimum,
    L2Atomic.max  -> maximum,
    L2Atomic.maxu -> maximum,
    L2Atomic.add -> (left + right),
    L2Atomic.and -> (left & right),
    L2Atomic.or  -> (left | right),
    L2Atomic.xor -> (left ^ right)
  ))
  val compareSwap = io.kind === L2Atomic.cas
  val equal = ((io.oldValue ^ io.operands.compare) & mask) === 0.U
  io.result := Mux(compareSwap, io.operands.data & mask, value & mask(63, 0))
  io.write := !compareSwap || equal
}
