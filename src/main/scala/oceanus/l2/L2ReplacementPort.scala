package oceanus.l2

import chisel3._
import chisel3.util._

case class L2DRRIPRSQConfig(
  sramSuffix: String = "l2_rsq",
  tshrs: Int = 32,
  sets: Int = 1024,
  ways: Int = 8,
  physicalAddrWidth: Int = 24,
  tagWidth: Int = 8,
  metaWidth: Int = 8,
  offsetBits: Int = 6,
  hasMbist: Boolean = false,
  hasSramCtl: Boolean = false,
  enableUpdateDirectFire: Boolean = false,
  banks: Int = 2,
  enableSameSetLateForward: Boolean = true
) {
  require(tshrs > 1, "The engine requires at least two trackers")
  require(banks == 1 || banks == 2)
  require(sets >= 4 && isPow2(sets), "Replacement sets must be a power of two at least four")
  require(ways >= 4 && isPow2(ways), "Replacement ways must be a power of two at least four")
  require(physicalAddrWidth > offsetBits + log2Ceil(sets), "Physical address does not contain a tag")
  require(tagWidth == physicalAddrWidth - offsetBits - log2Ceil(sets), "Inconsistent replacement tag width")
  require(metaWidth > 0, "Replacement response meta width must be positive")
  val trackersPerLeaf = 8
  val trackerGroups = (tshrs + trackersPerLeaf - 1) / trackersPerLeaf
  val setBits: Int = log2Ceil(sets)
  val wayBits: Int = log2Ceil(ways)
  val tshrBits: Int = log2Ceil(tshrs) max 1
}

object L2DRRIPRSQConfig {
  def fromL2(paramL2: L2Params, tagAliasWidth: Int): L2DRRIPRSQConfig = {
    require(paramL2.replacement == "drrip")
    val offset = log2Ceil(paramL2.blockBytes)
    val sets = log2Ceil(paramL2.sets)
    L2DRRIPRSQConfig(
      sramSuffix = "l2",
      tshrs = paramL2.mshrSize,
      sets = paramL2.sets,
      ways = paramL2.ways,
      physicalAddrWidth = paramL2.physicalAddrWidth,
      tagWidth = paramL2.physicalAddrWidth - offset - sets,
      metaWidth = 5 + tagAliasWidth,
      offsetBits = offset,
      hasMbist = paramL2.hasMbist,
      hasSramCtl = paramL2.hasSramCtl,
      enableUpdateDirectFire = paramL2.enableUpdateDirectFire
    )
  }
}

class L2DRRIPRSQUOPs extends Bundle {
  val DirRd = Bool()
  val ReplRd = Bool()
  val DirRel = Bool()
}

class L2DRRIPRSQUpdatePayload(val config: L2DRRIPRSQConfig) extends L2DRRIPRSQUOPs {
  val set = UInt(config.setBits.W)
  val wayOH = UInt(config.ways.W)
  val prefetch = Bool()
  val localValid = Bool()
  val wOnly = Bool()
}

class L2DRRIPRSQReplRdRequest(val config: L2DRRIPRSQConfig) extends Bundle {
  val paddr = UInt(config.physicalAddrWidth.W)
  val prefetch = Bool()
  val miss = Bool()
}

class L2DRRIPRSQReplResp(val config: L2DRRIPRSQConfig) extends Bundle {
  val retry = Bool()
  val way = UInt(config.wayBits.W)
  val paddr = UInt(config.physicalAddrWidth.W)
  val meta = UInt(config.metaWidth.W)
}

class L2DRRIPRSQReplDirectoryRead(val config: L2DRRIPRSQConfig) extends Bundle {
  val tracker = UInt(config.tshrBits.W)
  val paddr = UInt(config.physicalAddrWidth.W)
  val set = UInt(config.setBits.W)
  val candidate = UInt(config.wayBits.W)
  val miss = Bool()
}

class L2DRRIPRSQReplDirectoryReadResp(val config: L2DRRIPRSQConfig) extends Bundle {
  val tracker = UInt(config.tshrBits.W)
  val retry = Bool()
  val wayOH = UInt(config.ways.W)
  val hasInvalid = Bool()
  val trainPsel = Bool()
  val tag = UInt(config.tagWidth.W)
  val meta = UInt(config.metaWidth.W)
}

class L2DRRIPRSQDebug(val config: L2DRRIPRSQConfig) extends Bundle {
  val readValid = Input(Bool())
  val readSet = Input(UInt(config.setBits.W))
  val readReady = Output(Bool())
  val respValid = Output(Bool())
  val respSet = Output(UInt(config.setBits.W))
  val respRepl = Output(UInt((2 * config.ways).W))
  val respOrigin = Output(UInt(config.ways.W))
  val psel = Output(UInt(10.W))
  val rrpvRead = Output(Bool())
  val originRead = Output(Bool())
  val bankRead = Output(Vec(config.banks,Bool()))
  val bankWrite = Output(Vec(config.banks,Bool()))

  val allocated = Output(UInt(config.tshrs.W))
  val dropped = Output(UInt(config.tshrs.W))
  val write = Output(UInt(config.tshrs.W))
  val published = Output(UInt(config.tshrs.W))
  val trackerOccupancy = Output(UInt((log2Ceil(config.tshrs + 1) max 1).W))
  val valid = Output(Vec(config.tshrs, Bool()))
  val code = Output(Vec(config.tshrs, UInt(3.W)))
}

class L2DRRIPRSQEngineIO(val config: L2DRRIPRSQConfig) extends Bundle {
  val ready = Output(Bool())
  val directoryInitialized = Input(Bool())

  val replRd = Vec(config.tshrs, Flipped(Decoupled(new L2DRRIPRSQReplRdRequest(config))))
  val dirRd = Vec(config.tshrs, Flipped(Decoupled(new L2DRRIPRSQUpdatePayload(config))))
  val dirRel = Vec(config.tshrs, Flipped(Decoupled(new L2DRRIPRSQUpdatePayload(config))))

  val replDirectoryRead = Decoupled(new L2DRRIPRSQReplDirectoryRead(config))
  val replDirectoryReadResp = Flipped(Decoupled(new L2DRRIPRSQReplDirectoryReadResp(config)))
  val replDirectoryS3 = Flipped(Valid(UInt(config.tshrBits.W)))
  val replDirectoryS3Candidate = Output(UInt(config.wayBits.W))

  val replRdRetry = Output(Vec(config.tshrs, Bool()))
  val replResp = Vec(config.tshrs, Decoupled(new L2DRRIPRSQReplResp(config)))
  val dirRdUpdateFire = Output(Vec(config.tshrs, Bool()))
  val dirRelUpdateFire = Output(Vec(config.tshrs, Bool()))
  val dirRelUpdateDone = Output(Vec(config.tshrs, Bool()))

  val debug = new L2DRRIPRSQDebug(config)
}

/** One direct, unencoded REQ endpoint. Retry qualifies only a request fire. */
class L2ReplacementREQPort(c: L2DRRIPRSQConfig) extends Bundle {
  val rd = Decoupled(new L2DRRIPRSQReplRdRequest(c))
  val retry = Input(Bool())
  val resp = Flipped(Decoupled(new L2DRRIPRSQReplResp(c)))
}

class L2ReplacementPort(c: L2DRRIPRSQConfig) extends Bundle {
  val req = new L2ReplacementREQPort(c)
  val hit = Decoupled(new L2DRRIPRSQUpdatePayload(c))
  val release = Decoupled(new L2DRRIPRSQUpdatePayload(c))
  val releaseDone = Input(Bool())
}
