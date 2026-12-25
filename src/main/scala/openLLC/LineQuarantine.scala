package xscache.openLLC

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters

class LineFault(implicit p: Parameters) extends LLCBundle {
  val task = new Task
  val data = new DSBlock
  val validBytes = UInt(blockBytes.W)
  val dirtyBytes = UInt(blockBytes.W)
  val writeback = Bool()
}
