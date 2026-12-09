package xscache.coupledL2

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import xscache.tpmeta.TPMetaCacheEviction

class L2TPMetaRequest(implicit p: Parameters) extends L2Bundle {
  val set = UInt(setBits.W)
  val owner = UInt(tagBits.W)
  val write = Bool()
  val data = UInt(blockBits.W)
  val victimRelease = Option.when(cacheParams.shareTPMeta)(Valid(Bool()))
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
  val refillEviction = Option.when(cacheParams.shareTPMeta)(Decoupled(new TPMetaCacheEviction(setBits, tagBits)))
}
