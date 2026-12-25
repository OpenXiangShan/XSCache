package xscache.coupledL2

import chisel3._
import chisel3.util._

class AtomicOperands extends Bundle {
  val data = UInt(128.W)
  val compare = UInt(128.W)
}

object AtomicBytes {

  def merge(line: UInt, value: UInt, off: UInt, size: UInt): UInt = {
    val bits = line.getWidth
    val select = FillInterleaved(8, (mask(size) << off).pad(bits / 8)(bits / 8 - 1, 0))
    val aligned = (value << Cat(off, 0.U(3.W))).pad(bits)(bits - 1, 0)
    (line & ~select) | (aligned & select)
  }

  def mask(size: UInt): UInt = MuxLookup(size, 0.U(16.W))(
    (0 to 4).map(index => index.U -> ((BigInt(1) << (1 << index)) - 1).U(16.W))
  )

  def partner(lane: UInt, size: UInt): UInt = lane ^ UIntToOH(size, 5)

  def extract(data: UInt, offset: UInt, size: UInt): UInt =
    (data >> Cat(offset, 0.U(3.W)))(127, 0) & FillInterleaved(8, mask(size))

  def operands(beat: UInt, lane: UInt, size: UInt): AtomicOperands = {
    val result = Wire(new AtomicOperands)
    result.data := extract(beat, lane, size)
    result.compare := extract(beat, partner(lane, size), size)
    result
  }
}
