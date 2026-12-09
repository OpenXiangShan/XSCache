package xscache.tpmeta

import chisel3._
import chisel3.util._

class TPMetaCacheRequest(lineBits: Int, ownerBits: Int, blockBits: Int) extends Bundle {
  val line = UInt(lineBits.W)
  val owner = UInt(ownerBits.W)
  val write = Bool()
  val data = UInt(blockBits.W)
}

class TPMetaCacheResult(ownerBits: Int, blockBits: Int) extends Bundle {
  val owner = UInt(ownerBits.W)
  val write = Bool()
  val success = Bool()
  val evictedOwner = Valid(UInt(ownerBits.W))
  val data = UInt(blockBits.W)
}

class TPMetaCacheEviction(locationBits: Int, ownerBits: Int) extends Bundle {
  val location = UInt(locationBits.W)
  val owner = UInt(ownerBits.W)
}

class TPMetaCachePort(lineBits: Int, ownerBits: Int, blockBits: Int, evictionLocationBits: Int = 0) extends Bundle {
  val request = Flipped(Decoupled(new TPMetaCacheRequest(lineBits, ownerBits, blockBits)))
  val result = Decoupled(new TPMetaCacheResult(ownerBits, blockBits))
  val eviction = Option.when(evictionLocationBits > 0)(Decoupled(new TPMetaCacheEviction(evictionLocationBits, ownerBits)))
}
