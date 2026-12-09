package xscache.tpmeta

import chisel3._
import chisel3.util._

class TPMetaTarget(lineBits: Int, aliasBits: Int) extends Bundle {
  val line = UInt(lineBits.W)
  val alias = UInt(aliasBits.W)
}

class TPMetaLineCodec(
  blockBytes: Int,
  lineBits: Int,
  aliasBits: Int,
  ownerBits: Int,
  minTargets: Int,
  maxTargets: Int,
  offsetBits: Int
) {
  require(maxTargets > minTargets && minTargets > 0)
  require(aliasBits > 0 && ownerBits > 0 && offsetBits > 1 && offsetBits <= lineBits)

  val blockBits = blockBytes * 8
  val lengthBits = log2Ceil(maxTargets + 1)
  private val lengthCodeBits = log2Ceil(maxTargets - minTargets + 1)
  private val fullTargetBits = lineBits + aliasBits
  private val compactTargetBits = offsetBits + aliasBits
  private val lengthStart = 1
  private val ownerStart = lengthStart + lengthCodeBits
  private val payloadStart = ownerStart + ownerBits
  require(payloadStart + maxTargets * fullTargetBits <= blockBits)

  // From the least significant bit: format, length code, owner, then target 0 onward.
  def encode(trigger: UInt, owner: UInt, length: UInt, targets: Vec[TPMetaTarget]): ValidIO[UInt] = {
    val encoded = Wire(Valid(UInt(blockBits.W)))
    val offsets = targets.map(target => target.line.zext -& trigger.zext)
    val minOffset = -(BigInt(1) << (offsetBits - 1))
    val maxOffset = -minOffset - 1
    val compact = offsets.zipWithIndex.map { case (offset, index) =>
      index.U >= length || (offset >= minOffset.S && offset <= maxOffset.S)
    }.reduce(_ && _)
    val compactTargets = targets.zip(offsets).zipWithIndex.map { case ((target, offset), index) =>
      Mux(index.U < length, Cat(target.alias, offset.asUInt(offsetBits - 1, 0)), 0.U)
    }
    val fullTargets = targets.zipWithIndex.map { case (target, index) =>
      Mux(index.U < length, Cat(target.alias, target.line), 0.U)
    }
    val packedTargets = Mux(compact, Cat(compactTargets.reverse), Cat(fullTargets.reverse))
    val lengthCode = (length - minTargets.U)(lengthCodeBits - 1, 0)
    encoded.bits := Cat(packedTargets, owner, lengthCode, compact)
    encoded.valid := length >= minTargets.U && length <= maxTargets.U
    encoded
  }

  class Decoded extends Bundle {
    val compact = Bool()
    val owner = UInt(ownerBits.W)
    val length = UInt(lengthBits.W)
    val targets = Vec(maxTargets, new TPMetaTarget(lineBits, aliasBits))
  }

  def decode(trigger: UInt, block: UInt): ValidIO[Decoded] = {
    val decoded = Wire(Valid(new Decoded))
    val code = block(ownerStart - 1, lengthStart)
    val length = code +& minTargets.U
    val compact = block(0)
    val offsetsInRange = (0 until maxTargets).map { index =>
      val fullStart = payloadStart + index * fullTargetBits
      val compactStart = payloadStart + index * compactTargetBits
      val fullLine = block(fullStart + lineBits - 1, fullStart)
      val fullAlias = block(fullStart + fullTargetBits - 1, fullStart + lineBits)
      val offset = block(compactStart + offsetBits - 1, compactStart).asSInt
      val compactAlias = block(compactStart + compactTargetBits - 1, compactStart + offsetBits)
      val compactLine = trigger.zext +& offset
      val active = index.U < length
      decoded.bits.targets(index).line := Mux(active, Mux(compact, compactLine.asUInt(lineBits - 1, 0), fullLine), 0.U)
      decoded.bits.targets(index).alias := Mux(active, Mux(compact, compactAlias, fullAlias), 0.U)
      !active || !compactLine.asUInt(compactLine.getWidth - 1, lineBits).orR
    }
    decoded.bits.length := length
    decoded.bits.owner := block(payloadStart - 1, ownerStart)
    decoded.bits.compact := compact
    decoded.valid := code <= (maxTargets - minTargets).U && (!compact || offsetsInRange.reduce(_ && _))
    decoded
  }
}
