package oceanus

import chisel3._
import circt.stage.ChiselStage
import chisel3.util._
import chisel3.stage.ChiselGeneratorAnnotation
import freechips.rocketchip.amba.axi4._
import freechips.rocketchip.diplomacy._
import org.chipsalliance.cde.config._
import scala.collection.mutable.ArrayBuffer
import utility._
import oceanus.l2.{L2Configuration, L2Params, L2ParamsKey, L2Top}
import oceanus.chi.{CHIParameters, CHIParametersKey, EnumCHIChannel, EnumCHIIssue}
import xscache.oceanus.compactchi.{CCHIParameters, CCHIParametersKey}
import oceanus.chi.bundle.{CHIBundleDAT, CHIBundleREQ, CHIBundleRSP, CHIBundleSNP}
import oceanus.chi.link.OceanusChannelAdapter
import xscache.chi.{ChannelIO, CHIIssue, HasCHIMsgParameters, Issue}
import xscache.coupledL2.L2Param
import xscache.openLLC.{OpenLLC, OpenLLCParam, OpenLLCParamKey, OpenNCB, ResourceConfig}
import cc.xiangshan.openncb.{EnumAXIMasterOrder, EnumCHIDataCheck, NCBParameters, NCBParametersKey}

/*  Oceanus L2 (CCHI upstream / CHI RN-F downstream) -> OpenLLC -> OpenNCB -> AXI4.
 *
 *       CCHI upstream ports (exported, one Type-1 + two Type-4 per L2)
 *                     |
 *                L2Top x numL2
 *                     |  CHIRNFInterface (oceanus.chi bundles)
 *           [OceanusChannelAdapter]  (flit-width matched configs, see below)
 *                     |  PortIO (xscache.chi legacy bundles)
 *                 OpenLLC rn(i)
 *                     |
 *                 OpenLLC sn -> OpenNCB -> AXI4 (exported as axi_m0_*)
 *
 *  The oceanus CHIParameters below is pinned so that every oceanus flit is
 *  bit-width-identical to its legacy Eb counterpart (REQ 162 / SNP 115 /
 *  RSP 73 / DAT 422); OceanusChannelAdapter re-slices the raw flits.
 *
 *  Top-level port naming follows the Cohestra V3 contract (CHIron
 *  cchi/cohestra/cohestra_v3), exported pin-by-pin via suggestName:
 *    cchi_t1p{G}_{rxevt,rxreq,txsnp,txrsp,rxrsp,txdat,rxdat}_{valid,ready,bits_*}
 *      - Type-1 ports of every L2's L2UpstreamTable (default: one per L2);
 *        G is a global running port index across L2s
 *      - DUT inputs on rx*, DUT outputs on tx*
 *    cchi_t4p{G}_{rxreq,txdat}_*
 *      - Type-4 ports of every L2's table (default: two per L2), same global
 *        running index (defaults reproduce cchi_t4p{2i}/cchi_t4p{2i+1})
 *    axi_m0_{awvalid,awready,awid,awaddr,awlen,awsize,awburst,
 *            wvalid,wready,wdata,wstrb,wlast,
 *            bvalid,bready,bid,bresp,
 *            arvalid,arready,arid,araddr,arlen,arsize,arburst,
 *            rvalid,rready,rid,rdata,rresp,rlast}
 *      - flat AXI4 master port toward memory (DUT is the master)
 *    clock / reset (high-active)
 *  Internal CCHI channel names (UpEVT/DnSNP/...) intentionally do not appear
 *  in the emitted port names.
 *
 *  Known boundary: every L2 here keeps L2UpstreamTable.defaults, i.e. a single
 *  Type-1 port with nid 0. L2Top demuxes upstream-bound RSP/DAT by
 *  TgtID == port nid, and response TgtID echoes the client's SrcID, so the
 *  harness contract is FIXED: upstream.type1.nodeid must be all zeros
 *  (one zero per L2). Any distinct harness node ID masks that L2's responses
 *  at the demux and deadlocks (verified 2026-10: VL + VCS, l3, watchdog on the
 *  first dataless upstream response). TestTop_L2Avocado/Cornetto/Biscotto/
 *  ZhuJiang instead parameterize per-L2 Type-1 nids and require distinct
 *  harness node IDs — do not mix the two contracts.
 */
class TestTop_L2OpenLLC(val numL2: Int, val numSlices: Int)(implicit p: Parameters) extends LazyModule
  with HasCHIMsgParameters {

  override lazy val desiredName: String = "TestTop_L2OpenLLC"

  val l3Bridge = LazyModule(new OpenNCB())

  val mem = new AXI4SlaveNode(Seq(new AXI4SlavePortParameters(
    slaves = Seq(new AXI4SlaveParameters(
      address = Seq(new AddressSet(0, 0xffff_ffffL)),
      supportsWrite = new TransferSizes(1, 64),
      supportsRead = new TransferSizes(1, 64)
    )),
    beatBytes = 32
  )))

  mem :=
    AXI4Xbar() :=
    l3Bridge.axi4node

  lazy val module = new LazyModuleImp(this) {

    // Each L2 instance takes its own CHI node ID (0 until numL2) as SrcID on
    // the RN-F link toward OpenLLC; OpenLLC itself is node numL2 (l3.io.nodeID)
    // and learns each RN's ID per port (rnID), so IDs must be distinct per L2.
    // NOTE: upstream Type-1 nids stay at the default 0 for every L2 (see the
    // header "Known boundary"); harness upstream.type1.nodeid must be all zeros.
    val l2s = Seq.tabulate(numL2)(i => Module(new L2Top(
      new L2Configuration(nodeId = i, eSAM = true, slices = 0 until numSlices))))
    val l3 = Module(new OpenLLC())

    // -- Cohestra V3 pin-level export ------------------------------------------
    // Every external pin is an individual IO named via suggestName, so emitted
    // port names follow the cohestra_v3 contract (see header) regardless of how
    // the internal bundles/channels are named.

    /* Export a Decoupled channel as {prefix}_valid / {prefix}_ready /
     * {prefix}_bits_<field> pins. dutDrives = true for channels the DUT
     * sources (valid/bits are outputs, ready is an input). */
    def exportChannel[T <: Bundle](prefix: String, chan: ReadyValidIO[T], dutDrives: Boolean): Unit = {
      val vld = IO(if (dutDrives) Output(Bool()) else Input(Bool())).suggestName(s"${prefix}_valid")
      val rdy = IO(if (dutDrives) Input(Bool()) else Output(Bool())).suggestName(s"${prefix}_ready")
      if (dutDrives) { vld := chan.valid; chan.ready := rdy }
      else           { chan.valid := vld; rdy := chan.ready }
      chan.bits.elements.foreach { case (name, field) =>
        val pin = IO(if (dutDrives) Output(chiselTypeOf(field)) else Input(chiselTypeOf(field)))
          .suggestName(s"${prefix}_bits_${name}")
        if (dutDrives) pin := field else field := pin
      }
    }

    /* Export an AXI4 channel as flat axi_m0_<chan><sig> pins over a field
     * whitelist (lock/cache/prot/qos/user/echo sidebands stay internal). */
    def exportAXIChannel[T <: Bundle](chan: ReadyValidIO[T], chanName: String,
                                      fields: Seq[String], dutDrives: Boolean): Unit = {
      val vld = IO(if (dutDrives) Output(Bool()) else Input(Bool())).suggestName(s"axi_m0_${chanName}valid")
      val rdy = IO(if (dutDrives) Input(Bool()) else Output(Bool())).suggestName(s"axi_m0_${chanName}ready")
      if (dutDrives) { vld := chan.valid; chan.ready := rdy }
      else           { chan.valid := vld; rdy := chan.ready }
      fields.foreach { name =>
        val field = chan.bits.elements(name)
        val pin = IO(if (dutDrives) Output(chiselTypeOf(field)) else Input(chiselTypeOf(field)))
          .suggestName(s"axi_m0_${chanName}${name}")
        if (dutDrives) pin := field else field := pin
      }
    }

    // -- Exported upstream CCHI ports from each L2's L2UpstreamTable
    // (default: one Type-1 + two Type-4 per L2); global running port indices
    // across L2s, so defaults reproduce cchi_t1p{i}, cchi_t4p{2i}, cchi_t4p{2i+1}
    var t1PortIdx = 0
    var t4PortIdx = 0
    l2s.foreach { l2 =>
      l2.io.t1p.foreach { port =>
        val g = t1PortIdx; t1PortIdx += 1
        exportChannel(s"cchi_t1p${g}_rxevt", port.UpEVT, dutDrives = false)
        exportChannel(s"cchi_t1p${g}_rxreq", port.UpREQ, dutDrives = false)
        exportChannel(s"cchi_t1p${g}_txsnp", port.DnSNP, dutDrives = true)
        exportChannel(s"cchi_t1p${g}_txrsp", port.DnRSP, dutDrives = true)
        exportChannel(s"cchi_t1p${g}_rxrsp", port.UpRSP, dutDrives = false)
        exportChannel(s"cchi_t1p${g}_txdat", port.DnDAT, dutDrives = true)
        exportChannel(s"cchi_t1p${g}_rxdat", port.UpDAT, dutDrives = false)
      }
      l2.io.t4p.foreach { port =>
        val g = t4PortIdx; t4PortIdx += 1
        exportChannel(s"cchi_t4p${g}_rxreq", port.UpREQ, dutDrives = false)
        exportChannel(s"cchi_t4p${g}_txdat", port.DnDAT, dutDrives = true)
      }
    }

    // -- Downstream CHI: oceanus CHIRNFInterface <-> legacy PortIO via OceanusChannelAdapter
    l2s.zipWithIndex.foreach { case (l2, i) =>
      val rn = l3.io.rn(i)

      // L2 TX -> L3 (oceanus channel source -> ChannelIO sink)
      val adpTxReq = Wire(ChannelIO(new CHIBundleREQ))
      OceanusChannelAdapter.connectRX(l2.io.chi.txreq, adpTxReq, EnumCHIChannel.REQ)
      rn.tx.req.flitpend := adpTxReq.flitpend
      rn.tx.req.flitv    := adpTxReq.flitv
      rn.tx.req.flit     := adpTxReq.flit
      adpTxReq.lcrdv     := rn.tx.req.lcrdv

      val adpTxRsp = Wire(ChannelIO(new CHIBundleRSP))
      OceanusChannelAdapter.connectRX(l2.io.chi.txrsp, adpTxRsp, EnumCHIChannel.RSP)
      rn.tx.rsp.flitpend := adpTxRsp.flitpend
      rn.tx.rsp.flitv    := adpTxRsp.flitv
      rn.tx.rsp.flit     := adpTxRsp.flit
      adpTxRsp.lcrdv     := rn.tx.rsp.lcrdv

      val adpTxDat = Wire(ChannelIO(new CHIBundleDAT))
      OceanusChannelAdapter.connectRX(l2.io.chi.txdat, adpTxDat, EnumCHIChannel.DAT)
      rn.tx.dat.flitpend := adpTxDat.flitpend
      rn.tx.dat.flitv    := adpTxDat.flitv
      rn.tx.dat.flit     := adpTxDat.flit
      adpTxDat.lcrdv     := rn.tx.dat.lcrdv

      // L3 -> L2 RX (ChannelIO source -> oceanus channel sink)
      val adpRxSnp = Wire(ChannelIO(new CHIBundleSNP))
      adpRxSnp.flitpend := rn.rx.snp.flitpend
      adpRxSnp.flitv    := rn.rx.snp.flitv
      adpRxSnp.flit     := rn.rx.snp.flit
      rn.rx.snp.lcrdv   := adpRxSnp.lcrdv
      OceanusChannelAdapter.connectTX(adpRxSnp, l2.io.chi.rxsnp, EnumCHIChannel.SNP)

      val adpRxRsp = Wire(ChannelIO(new CHIBundleRSP))
      adpRxRsp.flitpend := rn.rx.rsp.flitpend
      adpRxRsp.flitv    := rn.rx.rsp.flitv
      adpRxRsp.flit     := rn.rx.rsp.flit
      rn.rx.rsp.lcrdv   := adpRxRsp.lcrdv
      OceanusChannelAdapter.connectTX(adpRxRsp, l2.io.chi.rxrsp, EnumCHIChannel.RSP)

      val adpRxDat = Wire(ChannelIO(new CHIBundleDAT))
      adpRxDat.flitpend := rn.rx.dat.flitpend
      adpRxDat.flitv    := rn.rx.dat.flitv
      adpRxDat.flit     := rn.rx.dat.flit
      rn.rx.dat.lcrdv   := adpRxDat.lcrdv
      OceanusChannelAdapter.connectTX(adpRxDat, l2.io.chi.rxdat, EnumCHIChannel.DAT)

      // link-active / sactive / sysco
      rn.tx.linkactivereq       := l2.io.chi.txlinkactivereq
      l2.io.chi.txlinkactiveack := rn.tx.linkactiveack
      l2.io.chi.rxlinkactivereq := rn.rx.linkactivereq
      rn.rx.linkactiveack       := l2.io.chi.rxlinkactiveack
      rn.txsactive              := l2.io.chi.txsactive
      l2.io.chi.rxsactive       := rn.rxsactive
      rn.syscoreq               := l2.io.chi.syscoreq
      l2.io.chi.syscoack        := rn.syscoack
    }

    // -- L3 downstream SN port -> OpenNCB -> AXI4
    l3.io.sn <> l3Bridge.module.io.chi
    l3.io.nodeID := numL2.U(NODEID_WIDTH.W)
    l3.io.debugTopDown := DontCare

    // -- AXI4 memory master, flat cohestra_v3 naming (axi_m0_*); DUT is the master
    val memAxi = mem.in.head._1
    exportAXIChannel(memAxi.aw, "aw", Seq("id", "addr", "len", "size", "burst"), dutDrives = true)
    exportAXIChannel(memAxi.w,  "w",  Seq("data", "strb", "last"),               dutDrives = true)
    exportAXIChannel(memAxi.b,  "b",  Seq("id", "resp"),                         dutDrives = false)
    exportAXIChannel(memAxi.ar, "ar", Seq("id", "addr", "len", "size", "burst"), dutDrives = true)
    exportAXIChannel(memAxi.r,  "r",  Seq("id", "data", "resp", "last"),         dutDrives = false)

    // -- Logging
    val log = IO(new Bundle {
      val dump = Input(Bool())
      val clean = Input(Bool())
    })

    val cycle = RegInit(0.U(64.W))
    cycle := cycle + 1.U

    val timer = WireDefault(0.U(64.W))
    val logEnable = WireDefault(false.B)
    val clean = WireDefault(false.B)
    val dump = WireDefault(false.B)

    timer := cycle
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

object TestTop_L2OpenLLC extends App {

  val usage = """
Usage: TestTop_L2OpenLLC [<--option> <values>]

      --l2 <l2_num>             specify the number of Oceanus L2 instances, 1 by default
      --slices <slice_num>      specify the number of slices per L2, 2 by default;
                                external SAM supports 1 to 4 slices
      --tshrs <n>               TSHR entries per slice (L2 MSHR equivalent), 16 by default;
                                the last 3 entries are reserved (EVB/L1EVT/L3SNP)
      --l2-sets <n>             L2 sets per slice, 32 by default (power of two)
      --l2-ways <n>             L2 ways per slice, 4 by default (power of two)
      --l2-replacement <pol>    L2 replacement policy (drrip only)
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
      --llc-sets <n>            OpenLLC sets per bank, 64 by default (power of two)
      --llc-ways <n>            OpenLLC ways per bank, 4 by default (power of two)
      --llc-banks <n>           OpenLLC banks, 1 by default (power of two)
      --llc-mshr-memory <n>     OpenLLC memory-class MSHRs, 16 by default; size to
                                >= slices * (tshrs - 3) to absorb L2 parallelism
      --llc-mshr-refill <n>     OpenLLC refill-class MSHRs, 16 by default
      --noperf                  disable all DUT performance counters (drops the
                                LogPerfEndpoint bulk; much faster firtool/verilation)
  """

  if (args.contains("--help"))
  {
    println(usage)
    System.exit(0)
  }

  var numL2 = 1
  var numSlices = 2
  var noPerf = false
  var tshrs = 16
  var l2Sets = 32
  var l2Ways = 4
  var l2Replacement = "drrip"
  var l2DRRIPReleaseUpdate = true
  var enableHOHA = L2Params().enableHOHA
  var speculativeDirRead = Option.empty[Boolean]
  var earlyDirRead = true
  var earlyDSRead = true
  var l2ReplUpdateDirectFire = false
  var l2HitfpAll = true
  var l2HitfpDsRespFlow = true
  var l2HitfpDsRespIssue = true
  var l2HitfpDirRespFlow = true
  var l2HitfpEarlyInactive = true
  var llcSets = 64
  var llcWays = 4
  var llcBanks = 1
  var llcMshrMemory = 16
  var llcMshrRefill = 16

  val varArgs = ArrayBuffer[String]()
  var i = 0
  while (i < args.length) {
    args(i) match {
      case "--l2"     => numL2 = args(i + 1).toInt; i += 2
      case "--slices" => numSlices = args(i + 1).toInt; i += 2
      case "--noperf" => noPerf = true; i += 1
      case "--tshrs"  => tshrs = args(i + 1).toInt; i += 2
      case "--l2-sets"  => l2Sets = args(i + 1).toInt; i += 2
      case "--l2-ways"  => l2Ways = args(i + 1).toInt; i += 2
      case "--l2-replacement" => l2Replacement = args(i + 1); i += 2
      case "--l2-drrip-release-update" => l2DRRIPReleaseUpdate = args(i + 1) == "1"; i += 2
      case "--l2-hoha" =>
        require(i + 1 < args.length && Set("0", "1")(args(i + 1)),
          "--l2-hoha expects 0 or 1")
        enableHOHA = args(i + 1) == "1"; i += 2
      case "--l2-early-ds-read" =>
        require(i + 1 < args.length && Set("0", "1")(args(i + 1)),
          "--l2-early-ds-read expects 0 or 1")
        earlyDSRead = args(i + 1) == "1"; i += 2
      case "--l2-speculative-dir-read" =>
        require(i + 1 < args.length && Set("0", "1")(args(i + 1)),
          "--l2-speculative-dir-read expects 0 or 1")
        speculativeDirRead = Some(args(i + 1) == "1"); i += 2
      case "--l2-early-dir-read" =>
        require(i + 1 < args.length && Set("0", "1")(args(i + 1)),
          "--l2-early-dir-read expects 0 or 1")
        earlyDirRead = args(i + 1) == "1"; i += 2
      case "--l2-update-direct-fire" =>
        require(i + 1 < args.length && (args(i + 1) == "0" || args(i + 1) == "1"),
          "--l2-update-direct-fire expects 0 or 1")
        l2ReplUpdateDirectFire = args(i + 1) == "1"; i += 2
      // hit fast paths default on; --l2-hitfp-all sets all four, the
      // individual options after it override selectively
      case "--l2-hitfp-all" =>
        l2HitfpAll = args(i + 1) == "1"
        l2HitfpDsRespFlow = l2HitfpAll
        l2HitfpDsRespIssue = l2HitfpAll
        l2HitfpDirRespFlow = l2HitfpAll
        l2HitfpEarlyInactive = l2HitfpAll; i += 2
      case "--l2-hitfp-ds-flow" => l2HitfpDsRespFlow = args(i + 1) == "1"; i += 2
      case "--l2-hitfp-ds-issue" => l2HitfpDsRespIssue = args(i + 1) == "1"; i += 2
      case "--l2-hitfp-dir-flow" => l2HitfpDirRespFlow = args(i + 1) == "1"; i += 2
      case "--l2-hitfp-early-inactive" => l2HitfpEarlyInactive = args(i + 1) == "1"; i += 2
      case "--llc-sets" => llcSets = args(i + 1).toInt; i += 2
      case "--llc-ways" => llcWays = args(i + 1).toInt; i += 2
      case "--llc-banks" => llcBanks = args(i + 1).toInt; i += 2
      case "--llc-mshr-memory" => llcMshrMemory = args(i + 1).toInt; i += 2
      case "--llc-mshr-refill" => llcMshrRefill = args(i + 1).toInt; i += 2
      case other      => varArgs += other; i += 1
    }
  }
  varArgs.trimToSize()

  require(numL2 >= 1, s"Unsupported L2 count $numL2")
  require(numSlices >= 1 && numSlices <= 4, s"Unsupported slice count $numSlices under eSAM")
  require(tshrs >= 4, s"Unsupported TSHR count $tshrs (3 entries are reserved)")
  require(isPow2(l2Sets) && isPow2(l2Ways), s"L2 sets/ways must be powers of two: $l2Sets/$l2Ways")
  require(isPow2(llcSets) && isPow2(llcWays) && isPow2(llcBanks),
    s"LLC sets/ways/banks must be powers of two: $llcSets/$llcWays/$llcBanks")
  require(llcMshrMemory >= 1 && llcMshrRefill >= 1,
    s"LLC MSHR counts must be positive: memory=$llcMshrMemory refill=$llcMshrRefill")

  val config = new Config((_, _, _) => {
    case L2ParamsKey => L2Params (
      physicalAddrWidth = 48,
      mshrSize = tshrs,
      ways = l2Ways,
      sets = l2Sets,
      replacement = l2Replacement,
      enableDRRIPReleaseUpdate = l2DRRIPReleaseUpdate,
      enableHOHA = enableHOHA,
      enableSpeculativeDirRead = speculativeDirRead.getOrElse(earlyDirRead),
      enableEarlyDirRead = earlyDirRead,
      enableEarlyDSRead = earlyDSRead,
      enableReplUpdateDirectFire = l2ReplUpdateDirectFire,
      hitFastPathDsRespFlow = l2HitfpDsRespFlow,
      hitFastPathDsRespIssue = l2HitfpDsRespIssue,
      hitFastPathDirRespFlow = l2HitfpDirRespFlow,
      hitFastPathEarlyInactive = l2HitfpEarlyInactive
    )
    case CHIParametersKey => CHIParameters (
      issue = EnumCHIIssue.E,
      nodeIdWidth = 11,
      reqAddrWidth = 48,
      reqRsvdcWidth = 4,
      datRsvdcWidth = 4,
      dataWidth = 256,
      dataCheckPresent = true,
      poisonPresent = true,
      mpamPresent = true
    )
    case CHIIssue => Issue.Eb
    case CCHIParametersKey => CCHIParameters()
    // CHIAddrWidthKey / CHIDataCheckKey / CHIPoisonKey defaults (48 / oddparity / true)
    // already match the oceanus CHIParameters above.
    case OpenLLCParamKey => OpenLLCParam(
      ways = llcWays,
      sets = llcSets,
      banks = llcBanks,
      mshrs = ResourceConfig(
        refill = llcMshrRefill,
        response = 16,
        snoop = 16,
        memory = llcMshrMemory
      ),
      clientCaches = Seq.fill(numL2)(L2Param(ways = l2Ways, sets = l2Sets)),
      fullAddressBits = 48,
      hartIds = 0 until numL2,
      enableRollingDB = false,
      enableCHILog = false
    )
    case NCBParametersKey => new NCBParameters(
      axiMasterOrder      = EnumAXIMasterOrder.WriteAddress,
      readCompDMT         = false,
      writeCancelable     = false,
      writeNoError        = true,
      axiBurstAlwaysIncr  = true,
      chiDataCheck        = EnumCHIDataCheck.OddParity
    )
    case LogUtilsOptionsKey => LogUtilsOptions(
      enableDebug = false,
      enablePerf = !noPerf,
      fpgaPlatform = false
    )
    case PerfCounterOptionsKey => PerfCounterOptions (
      enablePerfPrint = !noPerf,
      enablePerfDB = false,
      perfLevel = if (noPerf) XSPerfLevel.NORMAL else XSPerfLevel.VERBOSE,
      0
    )
  })

  val top = DisableMonitors(p => LazyModule(new TestTop_L2OpenLLC(numL2, numSlices)(p)))(config)

  (new ChiselStage).execute(varArgs.toArray,
    ChiselGeneratorAnnotation(() => top.module) +: TestTopFirtoolOptions())
}
