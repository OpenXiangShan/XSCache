package xscache.openLLC

import chisel3._
import chisel3.util._

object Atomic {
  def isRequest(opcode: UInt): Bool = opcode >= 0x28.U && opcode <= 0x39.U
  def isStore(opcode: UInt): Bool = opcode >= 0x28.U && opcode <= 0x2f.U
  def isCompare(opcode: UInt): Bool = opcode === 0x39.U
  def width(opcode: UInt, size: UInt): UInt = size - isCompare(opcode).asUInt
}
