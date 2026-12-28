package oceanus

import chisel3._
import circt.stage.{ChiselStage, FirtoolOption}
import chisel3.util._
import org.chipsalliance.cde.config._
import chisel3.stage.ChiselGeneratorAnnotation
import utility._
import utility.sram.{SramBroadcastBundle, SramHelper}
import oceanus.l2._
import oceanus.chi._
import xscache.oceanus.compactchi.{CCHIParameters, CCHIParametersKey}
import scala.collection.mutable.ArrayBuffer

/* Release-oriented generation top for the Oceanus L2 (L2Top), configured after
 * the Kunminghu V2 DefaultConfig (XiangShan top/Configs.scala):
 *  - 2MB L2 in 4 slices (banks): 1024 sets x 8 ways x 64B per slice.
 *    The 8-way DRRIP configuration matches Kunminghu V2's L2 associativity
 *    and CoupledL2's default replacement policy.
 *  - mshrSize = 32
 *  - 48-bit physical address, CHI Issue E, 256-bit data width
 *  - data ECC (secded) enabled
 *  - MBIST enabled, SRAM ctl disabled (Kunminghu DFTOptions defaults)
 *  - performance, debug, and trace instrumentation disabled
 *
 * Firtool options follow the XiangShan release flow (XiangShan Makefile
 * MFC_ARGS), so the generated Verilog carries no location-info comments and no
 * shared port declarations, and is parseable by XiangShan scripts/parser.py.
 */
class Top_L2Top(val l2cfg: L2Configuration, val withPerf: Boolean = false)(implicit val p: Parameters) extends Module with HasL2Params {

  val module = Module(new L2Top(l2cfg))

  val io = IO(module.io.cloneType)

  io <> module.io

  // DFT broadcast for the mbist-enabled SRAMs: genRam marks every SRAM
  // broadcast bundle DontCare and queues it (SramHelper.scala:174-180);
  // collect and drive them all from this top-level input — the same
  // mechanism coupledL2/XiangShan use (their cache top calls
  // genBroadCastBundleTop and forwards io.dft).
  val dft = IO(Input(new SramBroadcastBundle))
  SramHelper.genBroadCastBundleTop() := dft

  // Performance instrumentation (--perf): same collect pattern as
  // TestTop_L2Top. The perf counter registers elaborate only when
  // enablePerfPrint is set, which the App ties to withPerf.
  if (withPerf) {
    val log = IO(new Bundle {
      val dump = Input(Bool())
      val clean = Input(Bool())
    })

    val timer = WireDefault(0.U(64.W))
    val logEnable = WireDefault(false.B)
    val clean = WireDefault(false.B)
    val dump = WireDefault(false.B)

    timer := 0.U
    logEnable := true.B
    clean := log.clean
    dump := log.dump

    dontTouch(timer)
    dontTouch(logEnable)
    dontTouch(clean)
    dontTouch(dump)

    XSLog.collect(timer, logEnable, clean, dump)
  }
}

object Top_L2Top extends App {

  val usage = """
Usage: Top_L2Top [<--option> <values>]

      --slices <slice_num>      specify the number of L2 slices, 4 by default;
                                external SAM supports 1 to 4 slices
      --tshr <tshr_num>         specify the number of TSHRs (mshrSize), 32 by
                                default; must be >= 4, power of two recommended
      --exchange-e1             select two PA[6] DCache channels (default for 4 slices)
      --no-exchange-e1          use the original single DCache channel
      --l2-drrip-release-update <0|1>
                                enable DRRIP updates on EVT release (1, default)
      --l2-hoha <0|1>           hit-oriented hybrid arbitration (default 1)
      --l2-early-ds-read <0|1>  admit local ReadShared hits on idle DS slots (default 1)
      --l2-speculative-dir-read <0|1>
                                probe idle Directory slots on REQ SKID enqueue
                                (defaults to --l2-early-dir-read, normally 1)
      --l2-early-dir-read <0|1> admit fresh REQ reads on idle Directory slots (default 1)
      --l2-update-direct-fire <0|1>
                                finish selected hit/release hints at handshake;
                                drop them if the tracker is unavailable (default 0)
      --l2-hitfp-all <0|1>      set all four hit fast paths (1, default)
      --l2-hitfp-ds-flow <0|1>  flow the DS response into the REQ wait (1, default)
      --l2-hitfp-ds-issue <0|1> issue CompData on the DS response (1, default)
      --l2-hitfp-dir-flow <0|1> fire REQ on the directory response (1, default)
      --l2-hitfp-early-inactive <0|1>
                                predict proxy write-FSM inactivation (1, default)
      --perf                    enable all performance counters (XSPerf) and
                                expose the log dump/clean pins; off by default
  """

  if (args.contains("--help"))
  {
    println(usage)
    System.exit(0)
  }

  // These are bare flags; drop them before the sliding two-arg option parse.
  val genPerf = args.contains("--perf")
  val forceExchange = args.contains("--exchange-e1")
  val disableExchange = args.contains("--no-exchange-e1")
  require(!(forceExchange && disableExchange), "Conflicting Exchange E1 options")
  val optArgs = args.filterNot(Set("--perf", "--exchange-e1", "--no-exchange-e1"))

  var varArgs = ArrayBuffer(optArgs.toIndexedSeq:_*)
  var varArgsDropped = 0

  var numSlices = 4
  var numTshr = 32
  var enableDRRIPReleaseUpdate = true
  var enableHOHA = L2Params().enableHOHA
  var speculativeDirRead = Option.empty[Boolean]
  var earlyDirRead = true
  var earlyDSRead = true
  var enableReplUpdateDirectFire = false
  var hitfpAll = true
  var hitfpDsRespFlow = true
  var hitfpDsRespIssue = true
  var hitfpDirRespFlow = true
  var hitfpEarlyInactive = true

  def parseBoolean(option: String, value: String): Boolean = {
    require(value == "0" || value == "1", s"$option expects 0 or 1, got $value")
    value == "1"
  }

  val varArgsToDrop = optArgs.sliding(2, 1).zipWithIndex.collect {
    case (Array("--slices", value), i) => (numSlices = value.toInt, i)
    case (Array("--tshr", value), i) => (numTshr = value.toInt, i)
    case (Array("--l2-drrip-release-update", value), i) =>
      (enableDRRIPReleaseUpdate = parseBoolean("--l2-drrip-release-update", value), i)
    case (Array("--l2-hoha", value), i) =>
      (enableHOHA = parseBoolean("--l2-hoha", value), i)
    case (Array("--l2-early-ds-read", value), i) =>
      (earlyDSRead = parseBoolean("--l2-early-ds-read", value), i)
    case (Array("--l2-speculative-dir-read", value), i) =>
      (speculativeDirRead = Some(parseBoolean("--l2-speculative-dir-read", value)), i)
    case (Array("--l2-early-dir-read", value), i) =>
      (earlyDirRead = parseBoolean("--l2-early-dir-read", value), i)
    case (Array("--l2-update-direct-fire", value), i) =>
      (enableReplUpdateDirectFire = parseBoolean("--l2-update-direct-fire", value), i)
    // hit fast paths default on; --l2-hitfp-all sets all four, the
    // individual options after it override selectively
    case (Array("--l2-hitfp-all", value), i) =>
      hitfpAll = parseBoolean("--l2-hitfp-all", value)
      hitfpDsRespFlow = hitfpAll
      hitfpDsRespIssue = hitfpAll
      hitfpDirRespFlow = hitfpAll
      hitfpEarlyInactive = hitfpAll
      ((), i)
    case (Array("--l2-hitfp-ds-flow", value), i) =>
      (hitfpDsRespFlow = parseBoolean("--l2-hitfp-ds-flow", value), i)
    case (Array("--l2-hitfp-ds-issue", value), i) =>
      (hitfpDsRespIssue = parseBoolean("--l2-hitfp-ds-issue", value), i)
    case (Array("--l2-hitfp-dir-flow", value), i) =>
      (hitfpDirRespFlow = parseBoolean("--l2-hitfp-dir-flow", value), i)
    case (Array("--l2-hitfp-early-inactive", value), i) =>
      (hitfpEarlyInactive = parseBoolean("--l2-hitfp-early-inactive", value), i)
  }

  varArgsToDrop.map(_._2).foreach(i => {
    varArgs.remove(i - varArgsDropped, 2)
    varArgsDropped = varArgsDropped + 2
  })
  varArgs.trimToSize()

  require(numSlices >= 1 && numSlices <= 4, s"Unsupported slice count $numSlices under eSAM")
  require(numTshr >= 4, s"TSHR count $numTshr too small (reservation table needs >= 4)")
  require(!forceExchange || numSlices == 4, "Exchange E1 requires four L2 slices")

  val upstream = if (numSlices == 4 && !disableExchange) {
    new L2UpstreamTable(
      Seq(0, 1).map(i => L2UpstreamTableEntry(L2UpstreamPortType.Type1, i)) ++
        L2UpstreamTable.defaults.type4
    )
  } else L2UpstreamTable.defaults

  val l2cfg = new L2Configuration(
    nodeId = 0,
    eSAM = true,
    slices = 0 until numSlices,
    upstream = upstream
  )

  // Kunminghu V2 DefaultConfig alignment, see the class comment above
  val config = new Config((_, _, _) => {
    case L2ParamsKey => L2Params (
      physicalAddrWidth = 48,
      mshrSize = numTshr,
      ways = 8,
      sets = 1024,
      replacement = "drrip",
      blockBytes = 64,
      dataSRAMSplit = 4,
      enableDataECC = true,
      hasMbist = true,
      hasSramCtl = false,
      dataECC = Some("secded"),
      enableDRRIPReleaseUpdate = enableDRRIPReleaseUpdate,
      enableHOHA = enableHOHA,
      enableSpeculativeDirRead = speculativeDirRead.getOrElse(earlyDirRead),
      enableEarlyDirRead = earlyDirRead,
      enableEarlyDSRead = earlyDSRead,
      enableReplUpdateDirectFire = enableReplUpdateDirectFire,
      hitFastPathDsRespFlow = hitfpDsRespFlow,
      hitFastPathDsRespIssue = hitfpDsRespIssue,
      hitFastPathDirRespFlow = hitfpDirRespFlow,
      hitFastPathEarlyInactive = hitfpEarlyInactive
    )
    case CHIParametersKey => CHIParameters (
      issue = EnumCHIIssue.E,
      nodeIdWidth = 11,
      reqAddrWidth = 48,
      dataWidth = 256
    )
    case CCHIParametersKey => CCHIParameters()
    case LogUtilsOptionsKey => LogUtilsOptions(
      enableDebug = false,
      enablePerf = genPerf,
      fpgaPlatform = false
    )
    case PerfCounterOptionsKey => PerfCounterOptions (
      enablePerfPrint = genPerf,
      enablePerfDB = false,
      perfLevel = XSPerfLevel.VERBOSE,
      0
    )
  })

  // Same firtool options as the XiangShan release flow (XiangShan Makefile MFC_ARGS)
  val releaseFirtoolOptions = Seq(
    FirtoolOption("-O=release"),
    FirtoolOption("--disable-annotation-unknown"),
    FirtoolOption("--lowering-options=explicitBitcast,disallowLocalVariables,disallowPortDeclSharing,locationInfoStyle=none")
  )

  (new ChiselStage).execute(varArgs.toArray,
    ChiselGeneratorAnnotation(() => new Top_L2Top(l2cfg, genPerf)(config)) +: releaseFirtoolOptions)
}
