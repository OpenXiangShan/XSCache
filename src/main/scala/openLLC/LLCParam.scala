/** *************************************************************************************
 * Copyright (c) 2020-2021 Institute of Computing Technology, Chinese Academy of Sciences
 * Copyright (c) 2020-2021 Peng Cheng Laboratory
 *
 * XiangShan is licensed under Mulan PSL v2.
 * You can use this software according to the terms and conditions of the Mulan PSL v2.
 * You may obtain a copy of Mulan PSL v2 at:
 * http://license.coscl.org.cn/MulanPSL2
 *
 * THIS SOFTWARE IS PROVIDED ON AN "AS IS" BASIS, WITHOUT WARRANTIES OF ANY KIND,
 * EITHER EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO NON-INFRINGEMENT,
 * MERCHANTABILITY OR FIT FOR A PARTICULAR PURPOSE.
 *
 * See the Mulan PSL v2 for more details.
 * *************************************************************************************
 */

package xscache.openLLC

import chisel3._
import chisel3.util._
import freechips.rocketchip.diplomacy._
import org.chipsalliance.cde.config.{Field, Parameters}
import xscache.coupledL2.L2Param
import utility.ZeroExt
import xscache.common.CacheParameters

case class ResourceConfig(refill: Int, response: Int, snoop: Int, memory: Int)

case class OpenLLCParam
(
  name: String = "LLC",
  ways: Int = 4,
  sets: Int = 128,
  blockBytes: Int = 64,
  beatBytes: Int = 32,
  mshrs: ResourceConfig = ResourceConfig(16, 16, 16, 16),
  fullAddressBits: Int = 16,
  replacement: String = "plru",
  clientCaches: Seq[L2Param] = Nil,
  banks: Int = 4,
  FPGAPlatform: Boolean = false,

  // Performance analysis
  enablePerf: Boolean = true,
  enableRollingDB: Boolean = true,
  enableCHILog: Boolean = true,
  elaboratedTopDown: Boolean = true,
  hartIds: Seq[Int] = Seq[Int](),

  // Network layer SAM
  sam: Seq[(AddressSet, Int)] = Seq(AddressSet.everything -> 0),

  tpMetaReservedWays: Int = 0,
  tpMetaOwnerBits: Option[Int] = None,
  tpMetaSharedWays: Int = 0,
  tpMetaPreferMetaInFullSet: Boolean = false
) {
  require(tpMetaReservedWays >= 0 && tpMetaReservedWays < ways)
  require(tpMetaSharedWays >= 0 && tpMetaSharedWays < ways)
  require(tpMetaReservedWays == 0 || tpMetaSharedWays == 0)
  require(tpMetaOwnerBits.forall(_ > 0))
  require(!enableTPMeta || tpMetaReservedWays + tpMetaSharedWays > 0)
  require(!shareTPMeta || enableTPMeta)
  def enableTPMeta: Boolean = tpMetaOwnerBits.isDefined
  def shareTPMeta: Boolean = tpMetaSharedWays > 0
  def ordinaryWayMask: BigInt = ((BigInt(1) << ways) - 1) & ~((BigInt(1) << tpMetaReservedWays) - 1)

  def toCacheParams: CacheParameters = CacheParameters(
    name = name,
    sets = sets,
    ways = ways,
    blockGranularity = log2Ceil(sets),
    blockBytes = blockBytes
  )
}

case object OpenLLCParamKey extends Field[OpenLLCParam](OpenLLCParam())


// common parameters used inside LLC
trait HasOpenLLCParameters {
  val p: Parameters
  def cacheParams = p(OpenLLCParamKey)

  def blockBytes = cacheParams.blockBytes
  def beatBytes = cacheParams.beatBytes
  def beatSize = blockBytes / beatBytes
  def blocks = cacheParams.ways * cacheParams.sets
  def banks = cacheParams.banks

  def wayBits = log2Ceil(cacheParams.ways)
  def setBits = log2Ceil(cacheParams.sets)
  def bankBits = log2Ceil(banks)
  def blockBits = log2Ceil(blocks)
  def offsetBits = log2Ceil(blockBytes)
  def beatBits = offsetBits - log2Ceil(beatBytes)

  def fullAddressBits = cacheParams.fullAddressBits
  def tagBits = fullAddressBits - setBits - bankBits - offsetBits
  def tpMetaBankSetBits = bankBits + setBits
  def tpMetaSourceBits = log2Ceil(numRNs)
  def tpMetaLocalOwnerBits = cacheParams.tpMetaOwnerBits.getOrElse(0)
  def tpMetaTagBits = if (cacheParams.enableTPMeta) tpMetaSourceBits + tpMetaLocalOwnerBits else 0
  def tpMetaRefillNoticeDepth = 4

  def mshrs = cacheParams.mshrs

  def numRNs = cacheParams.clientCaches.size
  def inclusion = if (numRNs == 1) "Exclusive" else "Non-inclusive"

  def topDownOpt  = if(cacheParams.elaboratedTopDown) Some(true) else None
  def hartIds = cacheParams.hartIds

  def timeoutThreshold = 20000

  def sam = cacheParams.sam

  def parseAddress(x: UInt): (UInt, UInt, UInt, UInt) = {
    val offset = x  // TODO: check address mapping
    val bank = offset >> offsetBits
    val set = bank >> bankBits
    val tag = set >> setBits
    (ZeroExt(tag, tagBits), set(setBits - 1, 0), if (bankBits == 0) 0.U(0.W) else bank(bankBits - 1, 0),
      offset(offsetBits - 1, 0))
  }

  def sizeBytesToStr(sizeBytes: Double): String = sizeBytes match {
    case _ if sizeBytes >= 1024 * 1024 => s"${sizeBytes / 1024 / 1024}MB"
    case _ if sizeBytes >= 1024        => s"${sizeBytes / 1024}KB"
    case _                             => s"${sizeBytes}B"
  }

}
