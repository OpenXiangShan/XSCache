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

package xscache.coupledL2.prefetch

import chisel3._
import chisel3.util._
import utility._
import org.chipsalliance.cde.config.Parameters
import utility.mbist.MbistPipeline
import xscache.coupledL2._
import xscache.coupledL2.utils._
import xscache.chi.{CHIREQ, CHIRSP, HasCHIOpcodes, MPAM, MemAttr, OrderEncodings, SAM}

class DecoupledBusyGate[T <: Data](gen: T) extends Module {
  val io = IO(new Bundle {
    val in = Flipped(Decoupled(gen.cloneType))
    val out = Decoupled(gen.cloneType)
    val busy = Input(Bool())
  })

  private val presented = RegInit(false.B)
  private val enabled = !io.busy || presented
  io.out.valid := io.in.valid && enabled
  io.out.bits := io.in.bits
  io.in.ready := io.out.ready && enabled

  when(io.out.fire) {
    presented := false.B
  }.elsewhen(io.out.valid) {
    presented := true.B
  }
}

/* virtual address */
trait HasPrefetcherHelper extends HasCircularQueuePtrHelper with HasCoupledL2Parameters with HasPrefetchParameters {
  // filter
  val TRAIN_FILTER_SIZE = 4
  val REQ_FILTER_SIZE = 16
  val TLB_REPLAY_CNT = 10

  // parameters
  val BLK_ADDR_RAW_WIDTH = 10
  val REGION_SIZE = 1024
  val PAGE_OFFSET = pageOffsetBits
  val VADDR_HASH_WIDTH = 5

  // vaddr:
  // |       tag               |     index     |    offset    |
  // |       block addr                        | block offset |
  // |       region addr       |        region offset         |
  val BLOCK_OFFSET = offsetBits
  val REGION_OFFSET = log2Up(REGION_SIZE)
  val REGION_BLKS = REGION_SIZE / blockBytes
  val INDEX_BITS = log2Up(REGION_BLKS)
  val TAG_BITS = fullVAddrBits - REGION_OFFSET
  val PTAG_BITS = fullAddressBits - REGION_OFFSET
  val BLOCK_ADDR_BITS = fullVAddrBits - BLOCK_OFFSET

  // hash related
  val HASH_TAG_WIDTH = VADDR_HASH_WIDTH + BLK_ADDR_RAW_WIDTH

  def get_tag(vaddr: UInt) = {
    require(vaddr.getWidth == fullVAddrBits)
    vaddr(vaddr.getWidth - 1, REGION_OFFSET)
  }

  def get_ptag(vaddr: UInt) = {
    require(vaddr.getWidth == fullAddressBits)
    vaddr(vaddr.getWidth - 1, REGION_OFFSET)
  }

  def get_index(addr: UInt) = {
    require(addr.getWidth >= REGION_OFFSET)
    addr(REGION_OFFSET - 1, BLOCK_OFFSET)
  }

  def get_index_oh(vaddr: UInt): UInt = {
    UIntToOH(get_index(vaddr))
  }

  def get_block_addr(addr: UInt): UInt = {
    addr(addr.getWidth - 1, BLOCK_OFFSET)
  }

  def _vaddr_hash(x: UInt): UInt = {
    val width = VADDR_HASH_WIDTH
    val low = x(width - 1, 0)
    val mid = x(2 * width - 1, width)
    val high = x(3 * width - 1, 2 * width)
    low ^ mid ^ high
  }

  def block_hash_tag(vaddr: UInt): UInt = {
    val blk_addr = get_block_addr(vaddr)
    val low = blk_addr(BLK_ADDR_RAW_WIDTH - 1, 0)
    val high = blk_addr(BLK_ADDR_RAW_WIDTH - 1 + 3 * VADDR_HASH_WIDTH, BLK_ADDR_RAW_WIDTH)
    val high_hash = _vaddr_hash(high)
    Cat(high_hash, low)
  }

  def region_hash_tag(vaddr: UInt): UInt = {
    val region_tag = get_tag(vaddr)
    val low = region_tag(BLK_ADDR_RAW_WIDTH - 1, 0)
    val high = region_tag(BLK_ADDR_RAW_WIDTH - 1 + 3 * VADDR_HASH_WIDTH, BLK_ADDR_RAW_WIDTH)
    val high_hash = _vaddr_hash(high)
    Cat(high_hash, low)
  }

  def region_to_block_addr(tag: UInt, index: UInt): UInt = {
    Cat(tag, index)
  }

  def toBinary(n: Int): String = n match {
    case 0 | 1 => s"$n"
    case _ => s"${toBinary(n / 2)}${n % 2}"
  }
}

class PrefetchReq(implicit p: Parameters) extends PrefetchBundle {
  val tag = UInt(fullTagBits.W)
  val pc = UInt(fullVAddrBits.W)
  val set = UInt(setBits.W)
  // NOTE: the vaddr is the virtual address of prefetch paddr without offset bits.
  val vaddr = vaddrBitsOpt.map(_ => UInt(vaddrBitsOpt.get.W))
  val needT = Bool()
  val source = UInt(sourceIdBits.W)
  val pfSource = UInt(MemReqSource.reqSourceBits.W)
  val hermes = Bool()
  val hermesBypass = Bool()

  // CDP
  val cdpPfDepth = if (hasCDP) Some(UInt(cdpPfDepthBits.get.W)) else None

  def addr: UInt = Cat(tag, set, 0.U(offsetBits.W))
  def setaddr: UInt = Cat(tag, set)
  def hermesSourceCode: UInt = MuxLookup(pfSource, 15.U)(Seq(
    MemReqSource.Prefetch2L2Stream.id.U  -> 0.U,
    MemReqSource.Prefetch2L2Stride.id.U  -> 1.U,
    MemReqSource.Prefetch2L2Berti.id.U   -> 2.U,
    MemReqSource.Prefetch2L2SMS.id.U     -> 3.U,
    MemReqSource.Prefetch2L2NL.id.U      -> 4.U,
    MemReqSource.Prefetch2L2BOP.id.U     -> 5.U,
    MemReqSource.Prefetch2L2PBOP.id.U    -> 6.U,
    MemReqSource.Prefetch2L2TP.id.U      -> 7.U,
    MemReqSource.Prefetch2L2CDP.id.U     -> 8.U,
    MemReqSource.CPULoadData.id.U        -> 9.U
  ))
  def isBOP:Bool = pfSource === MemReqSource.Prefetch2L2BOP.id.U
  def isPBOP:Bool = pfSource === MemReqSource.Prefetch2L2PBOP.id.U
  def isSMS:Bool = pfSource === MemReqSource.Prefetch2L2SMS.id.U
  def isTP:Bool = pfSource === MemReqSource.Prefetch2L2TP.id.U
  def isNL:Bool = pfSource === MemReqSource.Prefetch2L2NL.id.U
  def isCDP:Bool = pfSource === MemReqSource.Prefetch2L2CDP.id.U
  def needAck:Bool = pfSource === MemReqSource.Prefetch2L2BOP.id.U || pfSource === MemReqSource.Prefetch2L2PBOP.id.U
  def fromL2:Bool =
    pfSource === MemReqSource.Prefetch2L2BOP.id.U ||
      pfSource === MemReqSource.Prefetch2L2PBOP.id.U ||
      pfSource === MemReqSource.Prefetch2L2SMS.id.U ||
      pfSource === MemReqSource.Prefetch2L2TP.id.U  ||
      pfSource === MemReqSource.Prefetch2L2NL.id.U  ||
      pfSource === MemReqSource.Prefetch2L2CDP.id.U
}

class PrefetchResp(implicit p: Parameters) extends PrefetchBundle {
  // val id = UInt(sourceIdBits.W)
  val tag = UInt(fullTagBits.W)
  val set = UInt(setBits.W)
  val vaddr = vaddrBitsOpt.map(_ => UInt(vaddrBitsOpt.get.W))
  val pfSource = UInt(MemReqSource.reqSourceBits.W)

  def addr = Cat(tag, set, 0.U(offsetBits.W))
  def isBOP: Bool = pfSource === MemReqSource.Prefetch2L2BOP.id.U
  def isPBOP: Bool = pfSource === MemReqSource.Prefetch2L2PBOP.id.U
  def isSMS: Bool = pfSource === MemReqSource.Prefetch2L2SMS.id.U
  def isTP: Bool = pfSource === MemReqSource.Prefetch2L2TP.id.U
  def isNL: Bool = pfSource === MemReqSource.Prefetch2L2NL.id.U
  def fromL2: Bool =
    pfSource === MemReqSource.Prefetch2L2BOP.id.U ||
      pfSource === MemReqSource.Prefetch2L2PBOP.id.U ||
      pfSource === MemReqSource.Prefetch2L2SMS.id.U ||
      pfSource === MemReqSource.Prefetch2L2TP.id.U  ||
      pfSource === MemReqSource.Prefetch2L2NL.id.U  ||
      pfSource === MemReqSource.Prefetch2L2CDP.id.U
}

class PrefetchTrain(implicit p: Parameters) extends PrefetchBundle {
  val tag = UInt(fullTagBits.W)
  val set = UInt(setBits.W)
  val needT = Bool()
  val source = UInt(sourceIdBits.W)
  val vaddr = vaddrBitsOpt.map(_ => UInt(vaddrBitsOpt.get.W))
  val pc = pcBitOpt.map(_ => UInt(pcBitOpt.get.W))
  val hit = Bool()
  val prefetched = Bool()
  val pfsource = UInt(PfSource.pfSourceBits.W)
  val reqsource = UInt(MemReqSource.reqSourceBits.W)

  val evict_tag = Option.when(hasCDP) (UInt(fullTagBits.W))
  val evict_set = Option.when(hasCDP) (UInt(setBits.W))

  // this is for CDP: train CDP when valid address req comes to MainPipe
  val cdp_vpn_train_valid     = Option.when(hasCDP) (Bool())

  val cdp_filter_train_hit    = Option.when(hasCDP) (Bool())
  val cdp_filter_train_evict  = Option.when(hasCDP) (Bool())

  // clarify whether the train is for CDP or other prefetcher
  val is_cdp_train    = Option.when(hasCDP) (Bool())
  val is_other_train  = Option.when(hasCDP) (Bool())
  
  def addr: UInt = Cat(tag, set, 0.U(offsetBits.W))
  def evict_addr: UInt = Cat(evict_tag.getOrElse(0.U(fullTagBits.W)), evict_set.getOrElse(0.U(setBits.W)), 0.U(offsetBits.W))
}

class PrefetchIO(implicit p: Parameters) extends PrefetchBundle {
  val train = Flipped(DecoupledIO(new PrefetchTrain))
  val tlb_req = new L2ToL1TlbIO(nRespDups= 1)
  val req = DecoupledIO(new PrefetchReq)
  val resp = Flipped(DecoupledIO(new PrefetchResp))
  val recv_addr = Flipped(ValidIO(new Bundle() {
    val addr = UInt(64.W)
    val pc = UInt(64.W)
    val pfSource = UInt(MemReqSource.reqSourceBits.W)
    val hermes = Bool()
    val hermesBypass = Bool()
  }))
}

class PrefetchTopIO(implicit p: Parameters) extends PrefetchBundle {
  val train = Vec(banks, Flipped(DecoupledIO(new PrefetchTrain)))
  val tlb_req = new L2ToL1TlbIO(nRespDups= 1)
  val req = Vec(banks, DecoupledIO(new PrefetchReq))
  val hermesReq = DecoupledIO(new PrefetchReq)
  val l1Hermes = Flipped(DecoupledIO(new HermesRequest))
  val stash_txreq = DecoupledIO(new CHIREQ)
  val stash_rxrsp = Flipped(DecoupledIO(new CHIRSP))
  val hnCBusy = Input(Vec(1 << bankBits, UInt(3.W)))
  val snCBusy = Input(UInt(3.W))
  val cbusySamples = Flipped(Vec(2, Valid(new utility.CBusySample(
    math.max(1, (cacheParams.hnNodeIds ++ cacheParams.snNodeIds).distinct.size)
  ))))
  val txreqHardStall = Input(Bool())
  val l2PfqBusy = Output(Bool())
  val resp = Vec(banks, Flipped(DecoupledIO(new PrefetchResp)))
  val recv_addr = Flipped(ValidIO(new Bundle() {
    val addr = UInt(64.W)
    val pc = UInt(64.W)
    val pfSource = UInt(MemReqSource.reqSourceBits.W)
    val hermes = Bool()
    val hermesBypass = Bool()
  }))
  val l3_recv = Input(new PrefetchRecv)
}

class Prefetcher(implicit p: Parameters) extends PrefetchModule {
  override val banks = 1 << bankBits

  val io = IO(new PrefetchTopIO)
  val tpio = IO(new Bundle() {
    val tpmeta_port = if (hasTPPrefetcher) Some(new tpmetaPortIO(hartIdLen, fullAddressBits, offsetBits)) else None
  })
  val cdpio = IO(new Bundle {
    val cdp_trigger = if (hasCDP) Some(Vec(banks, Flipped(ValidIO(new CDPDetectTask(dataBits=blockBits))))) else None
    val pfStat = if (hasCDP) Some(Input(new PrefetchStat)) else None
  })
  val hartId = IO(Input(UInt(hartIdLen.W)))
  val pfCtrlFromCore = IO(Input(new PrefetchCtrlFromCore))
  val l2ToL1PfCtrl = IO(Output(new L2ToL1PfCtrl))
  val pfFeedbackVec = IO(Input(Vec(banks, new PrefetchFeedbackBundle())))

  val prefetchController = Module(new PrefetchController)
  prefetchController.io.pfFeedbackVec := pfFeedbackVec

  // l2 receive need 2 cycles to transmit from core
  val streamDegree = prefetchController.io.l2PfFbCtrl.streamDegree
  val strideDegree = prefetchController.io.l2PfFbCtrl.strideDegree
  val bertiDegree = prefetchController.io.l2PfFbCtrl.bertiDegree
  val smsDegree = prefetchController.io.l2PfFbCtrl.smsDegree
  val vbopDegree = prefetchController.io.l2PfFbCtrl.vbopDegree
  val pbopDegree = prefetchController.io.l2PfFbCtrl.pbopDegree
  val tpDegree = prefetchController.io.l2PfFbCtrl.tpDegree

  // CHI E.b CBusy[1:0]: 00 <50%, 01 >50%, 10 >75%, 11 >90%.
  // HN hint is per-bank; SN hint is global because DMT CompData comes from SN.
  val bankCBusy = io.hnCBusy.map(_(1, 0))
  private val completers = (cacheParams.hnNodeIds ++ cacheParams.snNodeIds).distinct
  private val pressureMode = utility.CBusyRuntimeConfig.mode(
    s"prefetchCBusyMode${cacheParams.hartId}", if (completers.nonEmpty) 2 else 0
  )
  private val pressurePredictor = Module(new utility.CBusyPredictor(math.max(1, completers.size)))
  utility.CBusyRuntimeConfig.connect(pressurePredictor.io.config, "bopCbusy", cacheParams.hartId.toString)
  pressurePredictor.io.samples := io.cbusySamples
  for (lane <- 0 until 2) {
    pressurePredictor.io.samples(lane).valid := io.cbusySamples(lane).valid && pressureMode === 2.U
  }
  if (completers.isEmpty) {
    assert(pressureMode =/= 2.U, "Predictive CBusy requires explicit completer node IDs")
  }
  private val predictedPressure = utility.CBusyPolicy.max(pressurePredictor.io.state.toSeq)
  private val predictedSnPressure = utility.CBusyPolicy.max(completers.zipWithIndex.collect {
    case (id, i) if cacheParams.snNodeIds.contains(id) => pressurePredictor.io.state(i)
  })
  private val snPressure = utility.CBusyPolicy.select(pressureMode, io.snCBusy, predictedSnPressure)
  private val snEndpoints = cacheParams.snNodeIds.distinct
  private val snHistory = Module(new utility.SnPrefetchPressure(math.max(1, snEndpoints.size)))
  private val snStopEnable = Constantin.createRecord(s"snPrefetchPressureEnable${cacheParams.hartId}", initValue = true)
  private val snWindowSamples = Constantin.createRecord(s"snPrefetchWindowSamples${cacheParams.hartId}", initValue = 16)
  private val snHighPercent = Constantin.createRecord(s"snPrefetchHighPercent${cacheParams.hartId}", initValue = 50)
  private val snLowPercent = Constantin.createRecord(s"snPrefetchLowPercent${cacheParams.hartId}", initValue = 25)
  private val snIdleCycles = Constantin.createRecord(s"snPrefetchIdleCycles${cacheParams.hartId}", initValue = 1024)
  assert(snWindowSamples >= 1.U && snWindowSamples <= 65535.U)
  assert(snLowPercent < snHighPercent && snHighPercent <= 100.U)
  assert(snIdleCycles <= "hffffffff".U)
  snHistory.io.windowSamples := snWindowSamples(15, 0)
  snHistory.io.highPercent := snHighPercent(6, 0)
  snHistory.io.lowPercent := snLowPercent(6, 0)
  snHistory.io.idleCycles := snIdleCycles(31, 0)
  for (lane <- 0 until 2) {
    val sample = io.cbusySamples(lane)
    val snMatch = snEndpoints.map(id => sample.bits.endpoint === completers.indexOf(id).U)
    snHistory.io.samples(lane).valid := sample.valid &&
      (if (snMatch.nonEmpty) VecInit(snMatch).asUInt.orR else false.B)
    snHistory.io.samples(lane).bits.endpoint := (if (snMatch.nonEmpty) OHToUInt(VecInit(snMatch)) else 0.U)
    snHistory.io.samples(lane).bits.busy := sample.bits.busy
  }
  private val snPrefetchBlocked = snStopEnable && snHistory.io.blocked.asUInt.orR
  private val snRetry = Module(new utility.SnPrefetchRetry)
  private val snRetryCycles = Constantin.createRecord(s"snPrefetchRetryCycles${cacheParams.hartId}", initValue = 1024)
  assert(snRetryCycles >= 1.U && snRetryCycles <= "hffffffff".U)
  snRetry.io.interval := snRetryCycles(31, 0)
  snRetry.io.blocked := snPrefetchBlocked
  l2ToL1PfCtrl.snPrefetchBlocked := snPrefetchBlocked
  l2ToL1PfCtrl.snPrefetchRetry := snRetry.io.generateAllowed && snRetry.io.source =/= 2.U
  l2ToL1PfCtrl.snPrefetchRetryStream := snRetry.io.source === 1.U
  l2ToL1PfCtrl.snPrefetchRetryEpoch := snRetry.io.epoch
  private val snBlockedPrev = RegNext(snPrefetchBlocked, false.B)
  XSPerfAccumulate("sn_prefetch_high_samples", PopCount(snHistory.io.samples.map(s =>
    s.valid && (s.bits.busy(2) || s.bits.busy(1, 0) >= 2.U))))
  XSPerfAccumulate("sn_prefetch_low_samples", PopCount(snHistory.io.samples.map(s =>
    s.valid && !s.bits.busy(2) && s.bits.busy(1, 0) < 2.U)))
  XSPerfAccumulate("sn_prefetch_blocked_cycles", snPrefetchBlocked)
  XSPerfAccumulate("sn_prefetch_stop_events", snPrefetchBlocked && !snBlockedPrev)
  XSPerfAccumulate("sn_prefetch_resume_events", !snPrefetchBlocked && snBlockedPrev)
  XSPerfAccumulate("sn_prefetch_windows", PopCount(snHistory.io.windowDone))
  XSPerfAccumulate("sn_prefetch_retry_sent", snPrefetchBlocked && snRetry.io.sent)
  XSPerfAccumulate("sn_prefetch_retry_generated", snPrefetchBlocked && snRetry.io.generated)
  val bankFarOff = RegInit(VecInit(Seq.fill(banks)(false.B)))
  val snFarOff = RegInit(false.B)
  for (i <- 0 until banks) {
    val raw = Mux(bankCBusy(i) > io.snCBusy(1, 0), bankCBusy(i), io.snCBusy(1, 0))
    val pressure = utility.CBusyPolicy.select(pressureMode, Cat(0.U(1.W), raw), predictedPressure)
    bankFarOff(i) := pressure >= 2.U
  }
  snFarOff := snPressure >= 2.U
  val pftFarOff = VecInit(bankFarOff.map(_ || snFarOff))
  l2ToL1PfCtrl.streamDegree := streamDegree
  l2ToL1PfCtrl.strideDegree := strideDegree
  l2ToL1PfCtrl.bertiDegree := bertiDegree
  l2ToL1PfCtrl.smsDegree := smsDegree
  XSPerfAccumulate("pftq_cbusy_stall", PopCount(pftFarOff))
  XSPerfAccumulate("pftq_hn_faroff", PopCount(bankFarOff))
  XSPerfAccumulate("pftq_sn_faroff", snFarOff)

  val pfRcv_en = RegNextN(pfCtrlFromCore.l2_pf_master_en && pfCtrlFromCore.l2_pf_recv_en, 2, Some(true.B))
  val pbop_en = pfCtrlFromCore.l2_pf_master_en && pfCtrlFromCore.l2_pbop_en
  val vbop_en = pfCtrlFromCore.l2_pf_master_en && pfCtrlFromCore.l2_vbop_en
  val tp_en = pfCtrlFromCore.l2_pf_master_en && pfCtrlFromCore.l2_tp_en
  val cdp_en = false.B
  val delay_latency = pfCtrlFromCore.l2_pf_delay_latency

  /**
   * TLB request arbitration logic.
   *
   * WARNING:
   * 1. `req_kill` is always low in both BOP and CDP, so it is not considered here.
   * 2. The request → response → PMP response pipeline takes three cycles.
   *    Request-response pairing is guaranteed by the prefetchers.
   */
  val bop_tlb_req = WireInit(0.U.asTypeOf(new L2ToL1TlbIO(nRespDups= 1)))
  val cdp_tlb_req = WireInit(0.U.asTypeOf(new L2ToL1TlbIO(nRespDups= 1)))

  val tlbReqArb = Module(new Arbiter(new L2TlbReq, 2))
  tlbReqArb.io.in(0) <> bop_tlb_req.req
  tlbReqArb.io.in(1) <> cdp_tlb_req.req
  tlbReqArb.io.out <> io.tlb_req.req
  io.tlb_req.req_kill := false.B

  bop_tlb_req.resp.valid := io.tlb_req.resp.valid
  bop_tlb_req.resp.bits := io.tlb_req.resp.bits
  bop_tlb_req.pmp_resp := io.tlb_req.pmp_resp
  
  cdp_tlb_req.resp.valid := io.tlb_req.resp.valid
  cdp_tlb_req.resp.bits := io.tlb_req.resp.bits
  cdp_tlb_req.pmp_resp := io.tlb_req.pmp_resp

  io.tlb_req.resp.ready := true.B

  val stashPrefetcher = Module(new StashPrefetcher)
  // Runtime stash throttles are opt-in for both congestion and TXREQ pressure.
  val stashCBusyGateEnable = Constantin.createRecord(s"stashCBusyGateEnable${cacheParams.hartId}", initValue = false)
  val stashTxreqGateEnable = Constantin.createRecord(s"stashTxreqGateEnable${cacheParams.hartId}", initValue = false)
  val l2HardCnt = RegInit(0.U(3.W))
  when(io.txreqHardStall) {
    l2HardCnt := Mux(l2HardCnt === 7.U, l2HardCnt, l2HardCnt + 1.U)
  }.otherwise {
    l2HardCnt := 0.U
  }
  val l2Hard = l2HardCnt >= 2.U
  stashPrefetcher.io.recv := io.l3_recv
  stashPrefetcher.io.allow := VecInit(pftFarOff.map(off =>
    (!stashCBusyGateEnable || !off) && (!stashTxreqGateEnable || !l2Hard)))
  XSPerfAccumulate("pftq_l2hard", l2Hard)
  io.stash_txreq <> stashPrefetcher.io.txreq
  stashPrefetcher.io.rxrsp <> io.stash_rxrsp

  // =================== Prefetchers =====================
  // TODO: consider separate VBOP and PBOP in prefetch param
  val pbop = if (hasBOP) Some(
    Module(new PBestOffsetPrefetch()(p.alterPartial({
      case L2ParamKey =>
        val l2Params = p(L2ParamKey)
        l2Params.copy(prefetch = Seq(BOPParameters(
            virtualTrain = false,
            badScore = 1,
            crossPage = false,
            useDelayOut = false,
            enableStudentCover = true,
            studentPoolSize = 8,
            studentFilterTableBits = 2048,
            studentHashMode = "bop_rr",
            studentCovThreshold = 5,
            issueGateEnable = true,
            issueConfThreshold = 14,
            offsetList = Seq(
              -32, -30, -27, -25, -24, -20, -18, -16, -15,
              -12, -10, -9, -8, -6, -5, -4, -3, -2, -1,
              1, 2, 3, 4, 5, 6, 8, 9, 10,
              12, 15, 16, 18, 20, 24, 25, 27, 30
            )
          )) ++ l2Params.prefetch.filterNot(_.isInstanceOf[BOPParameters])
        )
    })))
  ) else None

  val vbop = if (hasBOP) Some(
    Module(new VBestOffsetPrefetch()(p.alterPartial({
      case L2ParamKey =>
        val l2Params = p(L2ParamKey)
        l2Params.copy(prefetch = Seq(BOPParameters(
            badScore = 2,
            crossPage = true,
            useDelayOut = true,
            enableStudentCover = true,
            studentPoolSize = 4,
            studentFilterTableBits = 4096,
            studentHashMode = "pairs_low9",
            studentCovThreshold = 0,
            issueGateEnable = true,
            issueConfThreshold = 14,
            offsetList = Seq(
              -117, -147, -91, 117, 147, 91,
              -256, -250, -243, -240, -225, -216, -200,
              -192, -180, -162, -160, -150, -144, -135, -128,
              -125, -120, -108, -100, -96, -90, -81, -80,
              -75, -72, -64, -60, -54, -50, -48, -45,
              -40, -36, 32, 36, 40, 45, 48,
              50, 54, 60, 64, 72, 75, 80, 81,
              90, 96, 100, 108, 120, 125, 128, 135,
              144, 150, 160, 162, 180, 192, 200, 216,
              225, 240, 243, 250 /*, 256*/
            )
          )) ++ l2Params.prefetch.filterNot(_.isInstanceOf[BOPParameters])
        )
    })))
  ) else None

  val tp = if (hasTPPrefetcher) Some(Module(new TemporalPrefetch())) else None
  // define Next-Line Prefetcher
  val nl = if (hasNLPrefetcher) Some(Module(new NextLinePrefetch())) else None

  val cdp = if (hasCDP) Some(Module(new CDPPrefetcher())) else None

  // prefetch from upper level
  val pfRcv = if (hasReceiver) Some(Module(new PrefetchReceiver())) else None

  val train = Wire(DecoupledIO(new PrefetchTrain))
  val resp = Wire(DecoupledIO(new PrefetchResp))
  fastArb(io.train, train, Some("prefetch_train"))
  fastArb(io.resp, resp, Some("prefetch_resp"))

  val hermesL2Enable = Constantin.createRecord(
    s"hermesL2Enable${cacheParams.hartId}", initValue = 0
  )
  val hermesDemandQ = Module(new Queue(new PrefetchReq, entries = 4))
  val hermesDemandAttempt = Module(new utility.SnPrefetchAttempt)
  hermesDemandAttempt.io.blocked := snPrefetchBlocked
  hermesDemandAttempt.io.grant := snRetry.io.generateAllowed && snRetry.io.source === 2.U
  hermesDemandAttempt.io.epoch := snRetry.io.epoch
  hermesDemandAttempt.io.accepted := hermesDemandQ.io.enq.fire
  val hermesDemandMiss = hermesL2Enable.orR && hermesDemandAttempt.io.allow && train.valid &&
    MemReqSource.isCPUReq(train.bits.reqsource) && !train.bits.hit
  hermesDemandQ.io.enq.valid := hermesDemandMiss
  hermesDemandQ.io.enq.bits := 0.U.asTypeOf(new PrefetchReq)
  hermesDemandQ.io.enq.bits.tag := train.bits.tag
  hermesDemandQ.io.enq.bits.set := train.bits.set
  hermesDemandQ.io.enq.bits.pc := train.bits.pc.getOrElse(0.U)
  hermesDemandQ.io.enq.bits.needT := train.bits.needT
  hermesDemandQ.io.enq.bits.source := train.bits.source
  hermesDemandQ.io.enq.bits.pfSource := MemReqSource.CPULoadData.id.U
  hermesDemandQ.io.enq.bits.hermes := false.B
  hermesDemandQ.io.enq.bits.hermesBypass := false.B
  XSPerfAccumulate("hermes_l2_demand_miss_candidate", hermesDemandMiss)
  XSPerfAccumulate("hermes_l2_demand_miss_drop", hermesDemandQ.io.enq.valid && !hermesDemandQ.io.enq.ready)

  prefetchController.io.isDemandTrain := train.valid && (
    MemReqSource.isCPUReq(train.bits.reqsource) || MemReqSource.isL1Prefetch(train.bits.reqsource)
  )
  // =================== Connection for each Prefetcher =====================
  // Rcv > NL > VBOP > PBOP > TP > CDP
  train.ready := true.B
  if (hasBOP) {
    val vbop_train_buf = Module(new Queue(new PrefetchTrain, entries = 4))
    vbop_train_buf.io.enq.valid := train.valid && train.bits.is_other_train.getOrElse(true.B)
    vbop_train_buf.io.enq.bits  := train.bits
    XSPerfAccumulate("vbop_train_drop", vbop_train_buf.io.enq.valid && !vbop_train_buf.io.enq.ready)
    XSPerfAccumulate("vbop_train_accept", vbop_train_buf.io.enq.fire)

    vbop.get.io.enable := vbop_en
    vbop.get.io.fdbkDegree := vbopDegree
    vbop.get.io.pfCtrlOfDelayLatency := delay_latency
    vbop.get.io.train <> vbop_train_buf.io.deq
    vbop.get.io.resp <> resp
    vbop.get.io.resp.valid := resp.valid && resp.bits.isBOP
    vbop.get.io.tlb_req <> bop_tlb_req

    val pbop_train_buf = Module(new Queue(new PrefetchTrain, entries = 4))
    pbop_train_buf.io.enq.valid := train.valid && train.bits.is_other_train.getOrElse(true.B)
    pbop_train_buf.io.enq.bits  := train.bits
    XSPerfAccumulate("pbop_train_drop", pbop_train_buf.io.enq.valid && !pbop_train_buf.io.enq.ready)
    XSPerfAccumulate("pbop_train_accept", pbop_train_buf.io.enq.fire)

    pbop.get.io.enable := pbop_en
    pbop.get.io.fdbkDegree := pbopDegree
    pbop.get.io.pfCtrlOfDelayLatency := delay_latency
    pbop.get.io.train <> pbop_train_buf.io.deq
    pbop.get.io.resp <> resp
    pbop.get.io.resp.valid := resp.valid && resp.bits.isPBOP
  }
  if (hasReceiver) {
    pfRcv.get.io.enable := pfRcv_en
    pfRcv.get.io.recv_addr := ValidIODelay(io.recv_addr, 2)
    assert(!pfRcv.get.io.req.valid || pfRcv.get.io.req.bits.hermesBypass ||
      pfRcv.get.io.req.bits.pfSource === MemReqSource.Prefetch2L2SMS.id.U ||
      pfRcv.get.io.req.bits.pfSource === MemReqSource.Prefetch2L2Stream.id.U ||
      pfRcv.get.io.req.bits.pfSource === MemReqSource.Prefetch2L2Stride.id.U ||
      pfRcv.get.io.req.bits.pfSource === MemReqSource.Prefetch2L2Berti.id.U
    )
  }

  if (hasNLPrefetcher) {
    val nl_train_buf = Module(new Queue(new PrefetchTrain, entries = 4))
    nl_train_buf.io.enq.valid := train.valid && (train.bits.reqsource =/= MemReqSource.L1DataPrefetch.id.U) && train.bits.is_other_train.getOrElse(true.B)
    nl_train_buf.io.enq.bits  := train.bits
    XSPerfAccumulate("nl_train_drop", nl_train_buf.io.enq.valid && !nl_train_buf.io.enq.ready)
    XSPerfAccumulate("nl_train_accept", nl_train_buf.io.enq.fire)

    nl.get.io.enable := true.B
    nl.get.io.train <> nl_train_buf.io.deq
    nl.get.io.resp <> resp
  }

  if (hasTPPrefetcher) {
    val tp_train_buf = Module(new Queue(new PrefetchTrain, entries = 4))
    tp_train_buf.io.enq.valid := train.valid && (train.bits.reqsource =/= MemReqSource.L1DataPrefetch.id.U) && train.bits.is_other_train.getOrElse(true.B)
    tp_train_buf.io.enq.bits  := train.bits
    XSPerfAccumulate("tp_train_drop", tp_train_buf.io.enq.valid && !tp_train_buf.io.enq.ready)
    XSPerfAccumulate("tp_train_accept", tp_train_buf.io.enq.fire)

    tp.get.io.enable := tp_en
    tp.get.io.fdbkDegree := tpDegree
    tp.get.io.train <> tp_train_buf.io.deq
    tp.get.io.resp <> resp
    tp.get.io.hartid := hartId

    tp.get.io.tpmeta_port <> tpio.tpmeta_port.get
  }
  if (hasCDP) {
    cdp.get.io.enable := cdp_en

    // Train
    cdp.get.io.vpnTrain.valid  := train.valid && train.bits.cdp_vpn_train_valid.get && train.bits.reqsource =/= MemReqSource.L1DataPrefetch.id.U
    cdp.get.io.vpnTrain.bits   := train.bits

    cdp.get.io.filterTrain.valid := train.valid && (train.bits.cdp_filter_train_hit.get || train.bits.cdp_filter_train_evict.get) && train.bits.reqsource =/= MemReqSource.L1DataPrefetch.id.U
    cdp.get.io.filterTrain.bits  := train.bits

    // Trigger
    cdp.get.io.l2DetectTriggers <> cdpio.cdp_trigger.get
    cdp.get.io.pfStat <> cdpio.pfStat.get

    // tlb req
    cdp.get.io.tlbReq <> cdp_tlb_req

  }
  private val mbistPl = MbistPipeline.PlaceMbistPipeline(2, "MbistPipeL2Prefetcher", cacheParams.hasMbist && (hasBOP || hasTPPrefetcher || hasCDP))

  // =================== Connection of all Prefetchers =====================
  /* prefetchers -> pftQueue -> pipe -> Slices.SinkA */
  private val SRC_NUM = 6
  private val Seq(rcv_idx, nl_idx, vbop_idx, pbop_idx, tp_idx, cdp_idx) = (0 until SRC_NUM).toSeq

  val receiverArb = Module(new Arbiter(new PrefetchReq, 2))
  receiverArb.io.in(0).valid := false.B
  receiverArb.io.in(0).bits := 0.U.asTypeOf(new PrefetchReq)
  pfRcv.foreach { receiver => receiverArb.io.in(0) <> receiver.io.req }
  receiverArb.io.in(1) <> hermesDemandQ.io.deq
  val reqs = Seq(
    Some(receiverArb.io.out),
    if (hasNLPrefetcher) Some(nl.get.io.req) else None,
    if (hasBOP) Some(vbop.get.io.req) else None,
    if (hasBOP) Some(pbop.get.io.req) else None,
    if (hasTPPrefetcher) Some(tp.get.io.req) else None,
    if (hasCDP) Some(cdp.get.io.pftReq) else None
  )
  val reqsValid = reqs.map(_.map(_.valid).getOrElse(false.B))
  val reqsBits = reqs.map(_.map(_.bits).getOrElse(0.U.asTypeOf(new PrefetchReq)))
  val hermesReqsBits = Wire(Vec(SRC_NUM, new PrefetchReq))
  hermesReqsBits := VecInit(reqsBits)
  val hermesIssueAttempt = Module(new utility.SnPrefetchAttempt)
  hermesIssueAttempt.io.blocked := snPrefetchBlocked
  hermesIssueAttempt.io.grant := snRetry.io.sendAllowed && hermesDemandQ.io.deq.valid
  hermesIssueAttempt.io.epoch := snRetry.io.epoch
  val hermesL2 = Module(new HermesL2Filter(SRC_NUM))
  hermesL2.io.enable := hermesL2Enable.orR
  val demandHermesCandidate = VecInit(reqsValid.zip(hermesReqsBits).map { case (valid, req) =>
    valid && req.pfSource === MemReqSource.CPULoadData.id.U && !req.hermesBypass
  })
  hermesL2.io.candidateValid := demandHermesCandidate
  hermesL2.io.candidateAddr := VecInit(hermesReqsBits.map(_.addr))
  hermesL2.io.candidatePc := VecInit(hermesReqsBits.map(_.pc))
  hermesL2.io.candidateSource := VecInit(hermesReqsBits.map(_.pfSource))
  hermesL2.io.candidateBypass := VecInit(hermesReqsBits.map(_.hermesBypass))
  hermesL2.io.feedback := pfFeedbackVec
  for (i <- 0 until SRC_NUM) {
    val retryDemand = (i == rcv_idx).B && receiverArb.io.chosen === 1.U
    hermesReqsBits(i).hermes := hermesL2.io.hermes(i) &&
      (!snPrefetchBlocked || (hermesIssueAttempt.io.allow && retryDemand))
  }
  val hermesReqQ = Module(new Queue(new PrefetchReq, entries = 8))
  val hermesReqGate = Module(new DecoupledBusyGate(new PrefetchReq))
  val hermesCBusyGateEnable = Constantin.createRecord("hermesCBusyGateEnable", initValue = true)
  hermesReqGate.io.busy := hermesCBusyGateEnable.orR && snPrefetchBlocked && !snRetry.io.sendAllowed
  val hermesReqVec = VecInit(reqsValid.zip(hermesReqsBits).map { case (valid, req) => valid && req.hermes })
  val hermesReqOH = PriorityEncoderOH(hermesReqVec.asUInt)
  val hermesArb = Module(new RRArbiter(new PrefetchReq, 2))
  hermesArb.io.in(0).valid := io.l1Hermes.valid
  hermesArb.io.in(0).bits := 0.U.asTypeOf(new PrefetchReq)
  hermesArb.io.in(0).bits.tag := parseFullAddress(io.l1Hermes.bits.addr)._1
  hermesArb.io.in(0).bits.set := parseFullAddress(io.l1Hermes.bits.addr)._2
  hermesArb.io.in(0).bits.pc := io.l1Hermes.bits.pc
  hermesArb.io.in(0).bits.pfSource := io.l1Hermes.bits.source
  hermesArb.io.in(0).bits.hermes := true.B
  hermesArb.io.in(0).bits.hermesBypass := true.B
  io.l1Hermes.ready := hermesArb.io.in(0).ready
  hermesArb.io.in(1).valid := hermesReqVec.asUInt.orR
  hermesArb.io.in(1).bits := ParallelPriorityMux(hermesReqOH.asBools, hermesReqsBits)
  hermesReqQ.io.enq <> hermesArb.io.out
  hermesReqGate.io.in <> hermesReqQ.io.deq
  io.hermesReq <> hermesReqGate.io.out
  hermesIssueAttempt.io.accepted := hermesArb.io.in(1).fire
  snRetry.io.pending := hermesReqQ.io.deq.valid || hermesDemandQ.io.deq.valid ||
    io.l1Hermes.valid || pfCtrlFromCore.snPrefetchRetryPending
  snRetry.io.generated := pfCtrlFromCore.snPrefetchRetryGenerated ||
    (snPrefetchBlocked && hermesDemandQ.io.enq.fire)
  snRetry.io.presented := io.hermesReq.valid
  snRetry.io.sent := io.hermesReq.fire
  val hermesCandidateFire = VecInit((0 until SRC_NUM).map { j =>
    hermesReqOH(j) && hermesArb.io.in(1).fire
  })
  hermesL2.io.candidateFire := hermesCandidateFire
  XSPerfAccumulate("hermes_l2_candidate_fire", PopCount(hermesCandidateFire))
  XSPerfAccumulate("hermes_l1_req_received", io.l1Hermes.fire)
  XSPerfAccumulate("hermes_l2_req_enqueued", hermesArb.io.in(1).fire)
  XSPerfAccumulate("hermes_req_sent", io.hermesReq.fire)
  l2ToL1PfCtrl.hermesFeedback := hermesL2.io.l1Feedback
  val reqsSetAddr = hermesReqsBits.map(_.setaddr)
  val pftQueue = Seq.tabulate(banks) { _ =>
    Module(new OverwriteQueue(
      gen = new PrefetchReq,
      entries = inflightEntries,
      hasFlow = true
    ))
  }
  val pipe = Seq.tabulate(banks) { _ => Module(new Pipeline(new PrefetchReq, 1)) }
  val select = Wire(Vec(banks, Vec(SRC_NUM, Bool())))
  val selectOH = Wire(Vec(banks, Vec(SRC_NUM, Bool())))
  io.l2PfqBusy := VecInit(pftQueue.map(_.io.full)).asUInt.orR

  for (i <- 0 until banks) {
    // Keep enqueue enabled on CBusy so a full pftQueue can overwrite the oldest
    // request. Only dequeue/issue is held, otherwise stale prefetch is frozen.
    val reqsAllowed = Seq(
      true.B,
      true.B,
      vbopDegree.orR,
      pbopDegree.orR,
      tpDegree.orR,
      false.B
    )
    select(i) := VecInit(reqsValid.zip(reqsSetAddr).zip(reqsAllowed).zip(hermesReqsBits).map {
      case (((valid, addr), allowed), req) =>
        valid && req.pfSource =/= MemReqSource.CPULoadData.id.U && !req.hermes && allowed && bank_eq(addr, i, bankBits)
    })
    selectOH(i) := VecInit(PriorityEncoderOH(select(i).asUInt).asBools)
    pftQueue(i).io.enq.valid := select(i).asUInt.orR
    pftQueue(i).io.enq.bits := ParallelPriorityMux(select(i).asUInt, hermesReqsBits)
    pipe(i).io.in.valid := pftQueue(i).io.deq.valid && !pftFarOff(i)
    pipe(i).io.in.bits := pftQueue(i).io.deq.bits
    pftQueue(i).io.deq.ready := pipe(i).io.in.ready && !pftFarOff(i)
    io.req(i) <> pipe(i).io.out
  }
  val pftqDeqHold = VecInit((0 until banks).map { i =>
    pftQueue(i).io.deq.valid && pftFarOff(i)
  })
  val pftqOverwrite = VecInit((0 until banks).map { i =>
    pftQueue(i).io.full && pftQueue(i).io.enq.fire && !pftQueue(i).io.deq.fire
  })
  val pftqIssueFire = VecInit((0 until banks).map { i =>
    pipe(i).io.in.fire
  })
  val pftFarOffPrev = RegNext(pftFarOff, VecInit(Seq.fill(banks)(false.B)))
  val pftqReleaseBurst = VecInit((0 until banks).map { i =>
    pftFarOffPrev(i) && !pftFarOff(i) && pftQueue(i).io.deq.valid
  })
  XSPerfAccumulate("pftq_deq_hold", PopCount(pftqDeqHold))
  XSPerfAccumulate("pftq_full", PopCount(VecInit(pftQueue.map(_.io.full))))
  XSPerfAccumulate("pftq_enq_fire", PopCount(VecInit(pftQueue.map(_.io.enq.fire))))
  XSPerfAccumulate("pftq_overwrite", PopCount(pftqOverwrite))
  XSPerfAccumulate("pftq_issue_fire", PopCount(pftqIssueFire))
  XSPerfAccumulate("pftq_release_burst", PopCount(pftqReleaseBurst))

  for ((reqOpt, j) <- reqs.zipWithIndex) {
    reqOpt.foreach { req =>
      val enqAck = (0 until banks).map(i => selectOH(i)(j)).reduce(_ || _)
      val hermesAck = hermesReqOH(j) && hermesArb.io.in(1).ready
      val demandFiltered = demandHermesCandidate(j) && !hermesReqsBits(j).hermes
      req.ready := Mux(demandHermesCandidate(j), hermesAck || demandFiltered, hermesAck || enqAck)
    }
  }

  val reqsFire = reqs.map(_.map(_.fire).getOrElse(false.B))

  // Per-engine lifecycle at the prefetch arbitration boundary. `dropProxy`
  // means the engine presented a request but lost this cycle's selection; the
  // overwrite queue has no source-tagged drop output in this revision.
  val lifecycleNames = Seq("L1", "NextLine", "VBOP", "PBOP", "TP", "CDP")
  for ((name, i) <- lifecycleNames.zipWithIndex) {
    XSPerfAccumulate(s"l2prefetchReq$name", reqsValid(i))
    XSPerfAccumulate(s"l2prefetchPipeReq$name", reqsFire(i))
    XSPerfAccumulate(s"l2prefetchDropProxy$name", reqsValid(i) && !reqsFire(i))
  }

  XSPerfAccumulate("prefetch_train_valid", train.valid)
  XSPerfAccumulate("prefetch_train_in_valid", PopCount(io.train.map(_.valid)))
  XSPerfAccumulate("prefetch_resp_valid", resp.valid)
  XSPerfAccumulate("prefetch_resp_in_valid", PopCount(io.resp.map(_.valid)))
  XSPerfAccumulate("prefetch_req_fromL1", reqsValid(rcv_idx))
  XSPerfAccumulate("prefetch_req_fromVBOP", reqsValid(vbop_idx))
  XSPerfAccumulate("prefetch_req_fromPBOP", reqsValid(pbop_idx))
  XSPerfAccumulate("prefetch_req_fromBOP", reqsValid(vbop_idx) || reqsValid(pbop_idx))
  XSPerfAccumulate("prefetch_req_fromTP", reqsValid(tp_idx))
  XSPerfAccumulate("prefetch_req_fromNL", reqsValid(nl_idx))
  XSPerfAccumulate("prefetch_req_fromCDP", reqsValid(cdp_idx))

  XSPerfAccumulate("prefetch_req_selectL1", reqsFire(rcv_idx))
  XSPerfAccumulate("prefetch_req_selectVBOP", reqsFire(vbop_idx))
  XSPerfAccumulate("prefetch_req_selectPBOP", reqsFire(pbop_idx))
  XSPerfAccumulate("prefetch_req_selectBOP", reqsFire(vbop_idx) || reqsFire(pbop_idx))
  XSPerfAccumulate("prefetch_req_selectTP", reqsFire(tp_idx))
  XSPerfAccumulate("prefetch_req_selectNL", reqsFire(nl_idx))
  XSPerfAccumulate("prefetch_req_selectCDP", reqsFire(cdp_idx))
  XSPerfAccumulate("prefetch_req_SMS_other_overlapped",
    reqsValid(rcv_idx) &&
      (reqsValid(vbop_idx) || reqsValid(pbop_idx) || reqsValid(tp_idx) || reqsValid(nl_idx) || reqsValid(cdp_idx))
  )

  // NOTE: set basicDB false when debug over
  // TODO: change the enable signal to not target the BOP
  class TrainEntry extends Bundle{
    val paddr = UInt(fullAddressBits.W)
    val vaddr = UInt(fullVAddrBits.W)
    val needT = Bool()
    val hit = Bool()
    val prefetched = Bool()
    val source = UInt(sourceIdBits.W)
    val pfsource = UInt(PfSource.pfSourceBits.W)
    val reqsource = UInt(MemReqSource.reqSourceBits.W)
  }
  val trainTT = ChiselDB.createTable("L2PrefetchTrainTable", new TrainEntry, basicDB = false)
  val e1 = Wire(new TrainEntry)
  e1.paddr := train.bits.addr
  e1.vaddr := train.bits.vaddr.getOrElse(0.U) << offsetBits
  e1.needT := train.bits.needT
  e1.hit := train.bits.hit
  e1.prefetched := train.bits.prefetched
  e1.source := train.bits.source
  e1.pfsource := train.bits.pfsource
  e1.reqsource := train.bits.reqsource
  trainTT.log(
    data = e1,
    en = train.valid,
    site = "L2Train",
    clock, reset
  )

  class PrefetchEntry extends Bundle{
    val paddr = UInt(fullAddressBits.W)
    val needT = Bool()
    val pfsource = UInt(MemReqSource.reqSourceBits.W)
  }
  val pfTT = ChiselDB.createTable("L2PrefetchReqTable", new PrefetchEntry, basicDB = false)
  for (i <- 0 until banks) {
    val e2 = Wire(new PrefetchEntry)
    e2.paddr := io.req(i).bits.addr
    e2.needT := io.req(i).bits.needT
    e2.pfsource := io.req(i).bits.pfSource
    pfTT.log(
      data = e2,
      en = io.req(i).fire,
      site = "L2PrefetchReq",
      clock, reset
    )
  }
}
