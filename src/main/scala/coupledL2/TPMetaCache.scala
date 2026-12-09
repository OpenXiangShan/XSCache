package xscache.coupledL2

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters

class L2TPMetaRequest(implicit p: Parameters) extends L2Bundle {
  val set = UInt(setBits.W)
  val owner = UInt(tagBits.W)
  val write = Bool()
  val data = UInt(blockBits.W)
}

class L2TPMetaResult(implicit p: Parameters) extends L2Bundle {
  val set = UInt(setBits.W)
  val owner = UInt(tagBits.W)
  val write = Bool()
  val success = Bool()
  val evictedOwner = Valid(UInt(tagBits.W))
  val data = UInt(blockBits.W)
}

class L2TPMetaPort(implicit p: Parameters) extends L2Bundle {
  val request = Flipped(Decoupled(new L2TPMetaRequest))
  val result = Decoupled(new L2TPMetaResult)
}
