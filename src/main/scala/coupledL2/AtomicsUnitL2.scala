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
  val value = MuxLookup(io.kind, right)(Seq(
    L2Atomic.add -> (left + right),
    L2Atomic.and -> (left & right),
    L2Atomic.or  -> (left | right),
    L2Atomic.xor -> (left ^ right)
  ))
}
