package xscache.openLLC

import chisel3._
import chisel3.util._

object Atomic {
  def isRequest(opcode: UInt): Bool = opcode >= 0x28.U && opcode <= 0x39.U
  def isStore(opcode: UInt): Bool = opcode >= 0x28.U && opcode <= 0x2f.U
  def isCompare(opcode: UInt): Bool = opcode === 0x39.U
  def width(opcode: UInt, size: UInt): UInt = size - isCompare(opcode).asUInt

  def window(logBytes: UInt): UInt =
    VecInit(Seq(1, 2, 4, 8, 16, 32).map(bytes => ((BigInt(1) << bytes) - 1).U(32.W)))(logBytes)

  def valueMask(logBytes: UInt): UInt = FillInterleaved(8, window(logBytes)(15, 0))

  def extract(data: UInt, offset: UInt, logBytes: UInt): UInt =
    (data >> Cat(offset, 0.U(3.W)))(127, 0) & valueMask(logBytes)

  def place(value: UInt, offset: UInt, bits: Int): UInt =
    (value.pad(bits) << Cat(offset, 0.U(3.W)))(bits - 1, 0)

  def merge(line: UInt, value: UInt, offset: UInt, logBytes: UInt): UInt = {
    val mask = place(valueMask(logBytes), offset, 512)
    (line & ~mask) | (place(value, offset, 512) & mask)
  }

  def byteEn(lane: UInt, logBytes: UInt): UInt =
    (window(logBytes) << (lane(4, 0) & ~(UIntToOH(logBytes, 6) - 1.U)(4, 0)))(31, 0)
}
