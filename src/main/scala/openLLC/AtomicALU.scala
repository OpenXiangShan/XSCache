package xscache.openLLC

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import xscache.chi.HasCHIOpcodes

class AtomicInput(implicit p: Parameters) extends LLCBundle {
  val owner = new AtomicOwner
  val opcode = UInt(OPCODE_WIDTH.W)
  val logBytes = UInt(SIZE_WIDTH.W)
  val endian = Bool()
  val oldValue = UInt(128.W)
  val operand = UInt(128.W)
  val swap = UInt(128.W)

  def old: UInt = oldValue
}

class AtomicResult(implicit p: Parameters) extends LLCBundle {
  val owner = new AtomicOwner
  val oldValue = UInt(128.W)
  val next = UInt(128.W)
  val didWrite = Bool()

  def old: UInt = oldValue
}
