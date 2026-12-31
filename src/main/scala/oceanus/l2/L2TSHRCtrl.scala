// Intent (audit-fix-1): filter TSHR candidates before PriorityMux and omit
// CDP half queues/counters when the top disables CDP observation.
package oceanus.l2

// Intent (1c-2): buffer lossy CDP half-lines per slice without cache backpressure;
// preserve parallel training/eviction events and count all disabled training.

import chisel3._
import chisel3.util._
import utility._
import oceanus.chi.bundle._
import oceanus.compactchi._
import oceanus.l2._
import oceanus.l2.L2Common._
import oceanus.l2.L2Directory._
import oceanus.l2.L2DataStorage._
import oceanus.l2.tshr._
import org.chipsalliance.cde.config.Parameters
import freechips.rocketchip.util.SeqBoolBitwiseOps
import freechips.rocketchip.util.SeqToAugmentedSeq
import oceanus.compactchi.CCHIOpcode._
import xscache.oceanus.compactchi.HasCCHIParameters


trait L2SliceLocatable {

  val sliceNum: Int
  val sliceIdx: Int
  val sliceNID: Int

  def getTSHRIdFromDnTxnID(txnId: UInt) = txnId >> log2Ceil(sliceNum)

  def getTSHRIdFromUpTxnID(txnId: UInt) = txnId

  def getSliceIdxFromTxnID(txnId: UInt) = if (sliceNum > 1) txnId(log2Ceil(sliceNum) - 1, 0) else 0.U

  def routeSliceFromTxnID(txnId: UInt) = getSliceIdxFromTxnID(txnId) === sliceIdx.U

  def getTxnIDFromTSHRId(tshrId: Int) = (tshrId.U << log2Ceil(sliceNum)) | sliceIdx.U(log2Ceil(sliceNum).W)
}

object L2TSHRCtrl {
  val stallNames = Seq("quota", "lost_arb", "no_slot", "req_busy", "reserved",
    "req_busy_stash", "req_busy_other")
}

class L2TSHRCtrl(val sliceNum: Int, val sliceIdx: Int, val sliceNID: Int, val nodeId: Int, val pfTrainEnable: Boolean = false)(implicit val p: Parameters) extends Module
    with HasL2Params 
    with L2SliceLocatable
    with HasCCHIParameters {

  // Phase 1b: broadcast context beside REQ; only the allocator-selected RBE
  // accepts it, using exactly the existing alloc/reuse REQ pulse.
  val io = IO(new Bundle {
    val consts = Input(new L2SliceConsts(sliceNum))

    val UpRXEVT = Flipped(Decoupled(new FlitEVT))
    val DnRXSNP = Flipped(Decoupled(new CHIBundleSNP))
    val UpRXREQ = Flipped(Decoupled(new FlitREQ))
    val PfRXREQ = Flipped(Decoupled(new FlitREQ))
    val UpRXREQTrain = if (pfTrainEnable) Some(Input(new L2PrefetchTrainContext)) else None

    val UpTXSNP = Decoupled(new FlitSNP)

    val DnTXREQ = Decoupled(new CHIBundleREQ)

    val UpRXRSP = Flipped(Valid(new FlitUpRSP))
    val UpRXDAT = Flipped(Valid(new FlitUpDAT))
    val UpTXRSP = Decoupled(new FlitDnRSP)
    val UpTXDAT = Decoupled(new FlitDnDAT)

    val DnRXRSP = Flipped(Valid(new CHIBundleRSP))
    val DnRXDAT = Flipped(Valid(new CHIBundleDAT))
    val DnTXRSP = Decoupled(new CHIBundleRSP)
    val DnTXDAT = Decoupled(new CHIBundleDAT)

    val toPCreditPool = Vec(paramL2.mshrSize, Valid(new L2PCreditPool.Entry))
    val fromPCreditPool = Input(Vec(paramL2.mshrSize, Bool()))

    val toClientTableREQ = Output(Vec(paramL2.mshrSize, UInt(paramCCHI.UpstreamNodeID_Width.W)))
    val fromClientTableREQ = Input(Vec(paramL2.mshrSize, Vec(1, Bool()))) // TODO: parameterize with coherent l2 client count

    val toClientTableEVT = Output(Vec(paramL2.mshrSize, UInt(paramCCHI.UpstreamNodeID_Width.W)))
    val fromClientTableEVT = Input(Vec(paramL2.mshrSize, Vec(1, Bool()))) // TODO: parameterize with coherent l2 client count

    val bopTrain = Valid(new L2PrefetchTrain(pfTrainEnable))
    // R10: raw pulses and physical source identities before local selection.
    val bopTrainRaw = if (pfTrainEnable) Some(Output(Vec(nMSHR, Bool()))) else None
    val trainSourceNID = if (pfTrainEnable) Some(Output(Vec(nMSHR, UInt(paramCCHI.UpstreamNodeID_Width.W)))) else None
    val cdpData = Decoupled(new L2CDPHalf)
    val cdpTrain = Output(Vec(paramL2.mshrSize, Valid(new L2CDPTrain)))
    val cdpEvict = Output(Vec(paramL2.mshrSize, Valid(new L2CDPEvict)))
    val cdpHalfDrops = Output(UInt(64.W))
    val cdpCollisionDrops = Output(UInt(64.W))
    val trainDisabled = Output(UInt(64.W))
  })

  // ResetGen synchronizes the normal-mode root. Asynchronous trunks and equal-
  // depth branches preserve immediate assertion and align local reset release.
  private val resetTshrGroupSize = paramL2.resetTreeTshrGroupSize
  private val resetTree = new L2ResetTreeContext(
    reset,
    paramL2.resetInputPipelineStages,
    asynchronous = !paramL2.bypassResetGen,
    trunkCount = if (paramL2.bypassResetGen) 0 else paramL2.resetTreeTrunkCount
  )
  private val resetBranchDepth = if (paramL2.resetInputPipelineStages == 0) 0 else 1
  private def resetBranch(name: String): Reset = {
    val consumers = name match {
      case "control_reset" => Seq("evb_queue", "request_entry_pipelines", "dn_rx_input_pipeline", "up_rx_input_pipeline", "evb_retry", "evbBlockedLen")
      case "tshr_alloc_reset" => Seq("L2TSHRAlloc")
      case "up_txevb_reset" => Seq("TSHRsToUpTXEVB")
      case "up_txsnp_reset" => Seq("TSHRsToUpTXSNP")
      case "up_txrsp_reset" => Seq("TSHRsToUpTXRSP")
      case "up_txdat_reset" => Seq("TSHRsToUpTXDAT")
      case "dn_txreq_reset" => Seq("TSHRsToDnTXREQ")
      case "dn_txrsp_reset" => Seq("TSHRsToDnTXRSP")
      case "dn_txdat_reset" => Seq("TSHRsToDnTXDAT")
      case "replacement_reset" => Seq("L2ReplacementEngine")
      case "directory_reset" => Seq("Directory")
      case "data_storage_reset" => Seq("DataStorage")
      case groupName if groupName.startsWith("tshr_group_") =>
        val group = groupName.stripPrefix("tshr_group_").stripSuffix("_reset").toInt
        val first = group * resetTshrGroupSize
        val end = math.min(first + resetTshrGroupSize, paramL2.mshrSize)
        (first until end).map(i => s"L2TSHR_$i")
      case _ => Seq.empty
    }
    resetTree.branch(name, resetBranchDepth, consumers)
  }
  private val controlReset = resetBranch("control_reset")
  private val tshrResetBranches = Seq.tabulate(
    (paramL2.mshrSize + resetTshrGroupSize - 1) / resetTshrGroupSize
  ) { group =>
    val first = group * resetTshrGroupSize
    val end = math.min(first + resetTshrGroupSize, paramL2.mshrSize)
    val name = if (resetTshrGroupSize == 1) s"tshr_${first}_core_reset" else s"tshr_group_${group}_core_reset"
    resetTree.branch(name, resetBranchDepth, (first until end).map(i => s"L2TSHR_$i.core"))
  }
  private val tshrReqResetBranches = Seq.tabulate(paramL2.mshrSize) { i =>
    resetTree.branch(s"tshr_${i}_req_reset", resetBranchDepth, Seq(s"L2TSHR_$i.vPipeREQ"))
  }
  private val tshrSnpResetBranches = Seq.tabulate(paramL2.mshrSize) { i =>
    resetTree.branch(s"tshr_${i}_snp_reset", resetBranchDepth, Seq(s"L2TSHR_$i.vPipeSNP"))
  }
  private val tshrEvtResetBranches = Seq.tabulate(paramL2.mshrSize) { i =>
    resetTree.branch(s"tshr_${i}_evt_reset", resetBranchDepth, Seq(s"L2TSHR_$i.vPipeEVT"))
  }

  private def entryPipeline[T <: Bundle](
    input: DecoupledIO[T], mode: String, name: String
  ): DecoupledIO[T] = {
    if (mode == "direct") {
      input
    } else if (mode == "pipe") {
      val queue = withReset(controlReset) {
        Module(new Queue(chiselTypeOf(input.bits), entries = 1, pipe = true, flow = false))
      }
      queue.suggestName(name)
      queue.io.enq <> input
      queue.io.deq
    } else {
      val queue = withReset(controlReset) {
        Module(new CompressingQueue(chiselTypeOf(input.bits)))
      }
      queue.suggestName(name)
      queue.io.enq <> input
      queue.io.deq
    }
  }

  private def outputPipeline[T <: Bundle](
    input: DecoupledIO[T], output: DecoupledIO[T], mode: String, name: String
  ): Unit = {
    if (mode == "direct") {
      output <> input
    } else {
      val entries = if (mode == "skid_half") 1 else 2
      val queue = Module(new Queue(chiselTypeOf(input.bits), entries = entries, pipe = false, flow = false))
      queue.suggestName(name)
      queue.io.enq <> input
      output <> queue.io.deq
    }
  }

  val dnRxSnpEntry = entryPipeline(
    io.DnRXSNP, paramL2.dnRxSnpInputMode, "dn_rxsnp_entry_queue")

  // Keep the training context in the same entry as its REQ across stalls and refills.
  private val entryCycle = withReset(controlReset) { RegInit(0.U(32.W)) }
  entryCycle := entryCycle + 1.U
  val upRxReqInput = Wire(Decoupled(new Bundle {
    val req = new FlitREQ
    val train = if (pfTrainEnable) Some(new L2PrefetchTrainContext) else None
    val arrived = UInt(32.W)
    val demand = Bool()
  }))
  upRxReqInput.valid := io.UpRXREQ.valid
  upRxReqInput.bits.req := io.UpRXREQ.bits
  upRxReqInput.bits.train.foreach(_ := io.UpRXREQTrain.get)
  upRxReqInput.bits.arrived := entryCycle
  upRxReqInput.bits.demand := true.B
  io.UpRXREQ.ready := upRxReqInput.ready

  val pfRxReqInput = Wire(chiselTypeOf(upRxReqInput))
  pfRxReqInput.valid := io.PfRXREQ.valid
  pfRxReqInput.bits.req := io.PfRXREQ.bits
  pfRxReqInput.bits.train.foreach(ctx => ctx := 0.U.asTypeOf(ctx))
  pfRxReqInput.bits.arrived := entryCycle
  pfRxReqInput.bits.demand := false.B
  io.PfRXREQ.ready := pfRxReqInput.ready

  val tshrs = Seq.tabulate(paramL2.mshrSize) { i =>
    withReset(tshrResetBranches(i / resetTshrGroupSize)) {
      Module(new L2TSHR(sliceNum, i, pfTrainEnable))
    }
  }

  private val dropEmpty = WireDefault(false.B)
  private val dropFull = WireDefault(false.B)
  private val dropSkid = WireDefault(false.B)
  private val demandTail = WireDefault(false.B)
  private val olderPrefetch = WireDefault(false.B)
  val upRxReqPayload = if (paramL2.upRxReqInputMode == "skid") {
    val demandQ = withReset(controlReset) { Module(new CompressingQueue(chiselTypeOf(upRxReqInput.bits))) }
    val prefetchQ = withReset(controlReset) { Module(new CompressingQueue(chiselTypeOf(pfRxReqInput.bits))) }
    demandQ.io.enq <> upRxReqInput
    if (p(L2PrefetchInflightDedupKey)) {
      withReset(controlReset) {
        val stage = Module(new Queue(chiselTypeOf(pfRxReqInput.bits), 1, pipe = true, flow = false))
        stage.io.enq <> pfRxReqInput
        val pf = stage.io.deq
        val line = pf.bits.req.Addr >> 6
        val hits = tshrs.map(t => t.io.valid && t.reqInFlight.get && (t.io.toAlloc.paddr >> 6) === line)
        val hitReq = ParallelOR(hits)
        val full = ParallelOR(hits.zip(tshrs).map { case (hit, t) => hit && t.io.toAlloc.busy.REQ })

        // The head also covers the PF being allocated this cycle, independent
        // of allocator ready. When full, the last enqueue is exactly the tail.
        val head = prefetchQ.io.deq
        val enq = prefetchQ.io.enq
        val lastLine = RegEnable(line, enq.fire)
        val hitSkid = (head.valid && (head.bits.req.Addr >> 6) === line) ||
          (!enq.ready && lastLine === line)
        val drop = hitReq || hitSkid
        enq.bits := pf.bits
        enq.valid := pf.valid && !drop
        pf.ready := drop || enq.ready

        // Count each consumed duplicate once. A matching TSHR takes precedence.
        dropEmpty := pf.fire && hitReq && !full
        dropFull := pf.fire && full
        dropSkid := pf.fire && !hitReq && hitSkid
      }
    } else {
      prefetchQ.io.enq <> pfRxReqInput
    }

    val selected = Wire(Decoupled(chiselTypeOf(upRxReqInput.bits)))
    arb(Seq(demandQ.io.deq, prefetchQ.io.deq), selected, Some("up_rxreq_class"))
    demandTail := !demandQ.io.enq.ready
    // Compare ages modulo 2^32. Simultaneous arrivals are peers.
    olderPrefetch := prefetchQ.io.deq.valid && !prefetchQ.io.deq.fire &&
      (entryCycle - prefetchQ.io.deq.bits.arrived) > (entryCycle - demandQ.io.deq.bits.arrived)
    selected
  } else {
    // Preserve a single demand-first admission before the direct/pipe path.
    val merged = Wire(Decoupled(chiselTypeOf(upRxReqInput.bits)))
    arb(Seq(upRxReqInput, pfRxReqInput), merged, Some("up_rxreq_class"))
    entryPipeline(merged, paramL2.upRxReqInputMode, "up_rxreq_entry_queue")
  }
  val upRxReqEntry = Wire(Decoupled(new FlitREQ))
  upRxReqEntry.valid := upRxReqPayload.valid
  upRxReqEntry.bits := upRxReqPayload.bits.req
  upRxReqPayload.ready := upRxReqEntry.ready

  val upRxEvtEntry = entryPipeline(
    io.UpRXEVT, paramL2.upRxEvtInputMode, "up_rxevt_entry_queue")

  // The compressing FIFO cuts both flow-through and downstream-ready backpressure.
  val arbEVB = Wire(Decoupled(new L2VPipeREQ.FlitEVB))
  val EVB = Wire(Decoupled(new L2VPipeREQ.FlitEVB))
  val evb_queue = withReset(controlReset) {
    Module(new CompressingQueue(new L2VPipeREQ.FlitEVB, supportEject = true))
  }
  evb_queue.io.enq <> arbEVB
  EVB <> evb_queue.io.deq

  val evb_eject = evb_queue.io.deq.valid && !evb_queue.io.deq.ready && !evb_queue.io.enq.ready
  evb_queue.io.eject.get := evb_eject

  // Register ejection notification for one cycle to isolate retry backpressure.
  val evb_retry = withReset(controlReset) {
    RegInit(0.U(paramL2.mshrSize.W))
  }
  evb_retry := Mux(evb_eject, UIntToOH(EVB.bits.TshrId, paramL2.mshrSize), 0.U)

  // -- RX channel connections
  tshrs.zipWithIndex.foreach { case (t, i) =>
    t.io.req_reset := tshrReqResetBranches(i)
    t.io.snp_reset := tshrSnpResetBranches(i)
    t.io.evt_reset := tshrEvtResetBranches(i)
    t.io.consts.tshrId := i.U
    t.io.consts.sliceIdx := io.consts.sliceIdx
    t.io.consts.sliceNID := io.consts.sliceNID
    t.io.consts.nodeId := io.consts.nodeId
    t.io.consts.clientNID := io.consts.clientNID
    t.io.consts.pfSrcID := io.consts.pfSrcID
  }

  val dnRxRspValid = if (paramL2.enableDnRxInputPipeline) {
    withReset(controlReset) {
      RegNext(io.DnRXRSP.valid, false.B)
    }
  } else {
    io.DnRXRSP.valid
  }
  val dnRxRspBits = if (paramL2.enableDnRxInputPipeline) {
    RegEnable(io.DnRXRSP.bits, io.DnRXRSP.valid)
  } else {
    io.DnRXRSP.bits
  }
  val dnRxDatValid = if (paramL2.enableDnRxInputPipeline) {
    withReset(controlReset) {
      RegNext(io.DnRXDAT.valid, false.B)
    }
  } else {
    io.DnRXDAT.valid
  }
  val dnRxDatBits = if (paramL2.enableDnRxInputPipeline) {
    RegEnable(io.DnRXDAT.bits, io.DnRXDAT.valid)
  } else {
    io.DnRXDAT.bits
  }

  val upRxRspValid = if (paramL2.enableUpRxInputPipeline) {
    withReset(controlReset) {
      RegNext(io.UpRXRSP.valid, false.B)
    }
  } else {
    io.UpRXRSP.valid
  }
  val upRxRspBits = if (paramL2.enableUpRxInputPipeline) {
    RegEnable(io.UpRXRSP.bits, io.UpRXRSP.valid)
  } else {
    io.UpRXRSP.bits
  }
  val upRxDatValid = if (paramL2.enableUpRxInputPipeline) {
    withReset(controlReset) {
      RegNext(io.UpRXDAT.valid, false.B)
    }
  } else {
    io.UpRXDAT.valid
  }
  val upRxDatBits = if (paramL2.enableUpRxInputPipeline) {
    RegEnable(io.UpRXDAT.bits, io.UpRXDAT.valid)
  } else {
    io.UpRXDAT.bits
  }

  tshrs.foreach { case t =>
    t.io.UpRXEVT := upRxEvtEntry.bits
    t.io.DnRXSNP := dnRxSnpEntry.bits
    t.io.UpRXEVB := EVB.bits
    t.demandSelected := upRxReqPayload.bits.demand
    t.io.UpRXREQ := upRxReqEntry.bits
    t.io.UpRXREQTrain.foreach(_ := upRxReqPayload.bits.train.get)

    t.io.UpRXRSP.valid := upRxRspValid && getTSHRIdFromUpTxnID(upRxRspBits.TxnID) === t.tshrId.U
    t.io.UpRXRSP.bits := upRxRspBits

    t.io.UpRXDAT.valid := upRxDatValid && getTSHRIdFromUpTxnID(upRxDatBits.TxnID) === t.tshrId.U
    t.io.UpRXDAT.bits := upRxDatBits

    t.io.DnRXRSP.valid := dnRxRspValid && getTSHRIdFromDnTxnID(dnRxRspBits.TxnID.get) === t.tshrId.U
    t.io.DnRXRSP.bits := dnRxRspBits

    t.io.DnRXDAT.valid := dnRxDatValid && getTSHRIdFromDnTxnID(dnRxDatBits.TxnID.get) === t.tshrId.U
    t.io.DnRXDAT.bits := dnRxDatBits
  }

  assert(!upRxRspValid || (PopCount(tshrs.map(_.io.UpRXRSP.valid)) =/= 0.U), "UpRXRSP valid but no TSHR selected, flit lost")
  assert(!upRxDatValid || (PopCount(tshrs.map(_.io.UpRXDAT.valid)) =/= 0.U), "UpRXDAT valid but no TSHR selected, flit lost")
  assert(!dnRxRspValid || (PopCount(tshrs.map(_.io.DnRXRSP.valid)) =/= 0.U), "DnRXRSP valid but no TSHR selected, flit lost")
  assert(!dnRxDatValid || (PopCount(tshrs.map(_.io.DnRXDAT.valid)) =/= 0.U), "DnRXDAT valid but no TSHR selected, flit lost")

  io.bopTrain := L2PrefetchTrainSelect.local(tshrs.map(_.io.bopTrain))
  val rawBopTrains = PopCount(tshrs.map(_.io.bopTrain.valid))
  val eligibleBopTrains = PopCount(tshrs.map(t => L2PrefetchTrainSelect.enabled(t.io.bopTrain)))
  XSPerfAccumulate("bop_train_raw", rawBopTrains)
  XSPerfAccumulate("bop_train_eligible", eligibleBopTrains)
  XSPerfAccumulate("bop_train_disabled", rawBopTrains - eligibleBopTrains)
  XSPerfAccumulate("bop_train_local_unselected", eligibleBopTrains - io.bopTrain.valid.asUInt)
  XSPerfAccumulate("bop_train_slice_selected", io.bopTrain.valid)

  if (pfTrainEnable) {
    tshrs.zipWithIndex.foreach { case (t,i) =>
      io.bopTrainRaw.get(i) := t.io.bopTrain.valid
      io.trainSourceNID.get(i) := t.io.bopTrain.bits.sourceId.get >> paramCCHI.TxnID_Width
    }
  }
  if (p(L2CDPObserveEnableKey)) {
    val cdpQueue = Module(new L2CDPHalfQueue)
    val cdpValids = tshrs.map(_.io.cdpData.valid)
    cdpQueue.io.in.valid := cdpValids.reduce(_ || _)
    cdpQueue.io.in.bits := PriorityMux(tshrs.map(t => t.io.cdpData.valid -> t.io.cdpData.bits))
    io.cdpData <> cdpQueue.io.out
    io.cdpHalfDrops := cdpQueue.io.dropped
    val cdpCollisionDrops = RegInit(0.U(64.W))
    val cdpLineCount = PopCount(cdpValids)
    when(cdpLineCount > 1.U) { cdpCollisionDrops := cdpCollisionDrops + ((cdpLineCount - 1.U) << 1) }
    io.cdpCollisionDrops := cdpCollisionDrops
    tshrs.zipWithIndex.foreach { case (t, i) =>
      io.cdpTrain(i) := t.io.cdpTrain
      io.cdpEvict(i) := t.io.cdpEvict
    }
    // Count all eligible demand training, including ordinary CDP hits, before
    // any lossy arbiter; simultaneous disabled events all count independently.
    val trainDisabled = RegInit(0.U(64.W))
    val disabledThisCycle = PopCount(tshrs.map(t => t.io.cdpTrain.valid &&
      !t.io.cdpTrain.bits.trainEnable))
    trainDisabled := trainDisabled + disabledThisCycle
    io.trainDisabled := trainDisabled
    XSPerfAccumulate("trainEnableZero", disabledThisCycle)
  } else {
    io.cdpData.valid := false.B
    io.cdpData.bits := 0.U.asTypeOf(io.cdpData.bits)
    io.cdpTrain := 0.U.asTypeOf(io.cdpTrain)
    io.cdpEvict := 0.U.asTypeOf(io.cdpEvict)
    io.cdpHalfDrops := 0.U
    io.cdpCollisionDrops := 0.U
    io.trainDisabled := 0.U
  }
  // ----------------------------------------------------------------

  // Per-slice BOP effectiveness. Sum EVERY TSHR event: OR would lose
  // simultaneous completions. Each metric has one counting boundary only;
  // REQ/TSHR/SNP provide pulses, and XSPerf accumulates only here. Nested
  // eviction/snoop ownership follows the first actual valid -> I local write.
  val bopPerf = Wire(Vec(L2BOPPerf.names.size, UInt(log2Ceil(paramL2.mshrSize + 1).W)))
  L2BOPPerf.names.zipWithIndex.foreach { case (name, i) =>
    bopPerf(i) := PopCount(tshrs.map(_.io.bopPerf(i)))
    XSPerfAccumulate(s"bop_$name", bopPerf(i))
  }

  // -- TSHR Allocation connections
  val tshrAlloc = withReset(resetBranch("tshr_alloc_reset")) {
    Module(new L2TSHRAlloc(new L2TSHRAllocConfig(
      cluster = Seq(Seq(L2TSHRAllocTarget.EVT, L2TSHRAllocTarget.EVB), Seq(L2TSHRAllocTarget.SNP, L2TSHRAllocTarget.REQ)), // TODO: parameterize clustering
      resv = Seq(
        (paramL2.mshrSize - 1, L2TSHRResvTarget.L2EVB),
        (paramL2.mshrSize - 2, L2TSHRResvTarget.L1EVT),
        (paramL2.mshrSize - 3, L2TSHRResvTarget.L3SNP)) // TODO: parameterize reservation
    )))
  }

  tshrAlloc.io.fromTSHRCtrl.RXEVT <> upRxEvtEntry
  tshrAlloc.io.fromTSHRCtrl.RXSNP <> dnRxSnpEntry
  tshrAlloc.io.fromTSHRCtrl.RXEVB <> EVB
  tshrAlloc.io.fromTSHRCtrl.RXREQ <> upRxReqEntry
  tshrAlloc.io.pfSrcID.foreach(_ := io.consts.pfSrcID)

  // Observation only. rxq includes unaccepted ingress, dual_blocked requires a resident tail.
  val dualPerf = IO(Output(new Bundle {
    val relieved = Bool()
    val blocked = Bool()
    val causes = Vec(L2TSHRCtrl.stallNames.size, Bool())
  }))
  withReset(controlReset) {
    val head = upRxReqEntry
    val headDemand = upRxReqPayload.bits.demand
    val stalled = head.valid && !head.ready
    val waitCycles = entryCycle - upRxReqPayload.bits.arrived
    // In direct mode the input is the head itself, never a following REQ.
    val behind = (paramL2.upRxReqInputMode != "direct").B && (demandTail || io.UpRXREQ.valid)
    val pfBlocksDemand = stalled && !headDemand && behind
    val demandBlocksDemand = stalled && headDemand && behind
    XSPerfAccumulate("rxq_pf_blocks_demand", pfBlocksDemand)
    XSPerfAccumulate("rxq_demand_blocks_demand", demandBlocksDemand)
    XSPerfAccumulate("rxq_pf_stalled", stalled && !headDemand)
    XSPerfAccumulate("rxq_demand_stalled", stalled && headDemand)
    val reason = tshrAlloc.reqStall
    val busy = reason.busySlots.orR
    val busyStash = (reason.busySlots & VecInit(tshrs.map(_.activeStash)).asUInt).orR
    val causes = Seq(reason.quota, reason.lostArb, reason.noSlot, busy, reason.reserved,
      busyStash, busy && !busyStash)
    // A full CompressingQueue cannot refill on a pop. Consecutive blocked
    // cycles therefore refer to exactly one tail, even if the cause changes.
    val blocked = stalled && headDemand && demandTail
    val firstBlock = blocked && !RegNext(blocked, false.B)
    dualPerf.blocked := blocked
    XSPerfAccumulate("dual_blocked_requests", firstBlock)
    XSPerfAccumulate("dual_blocked_cycles", blocked)
    // When full, the most recent admitted demand is exactly the resident tail.
    val lastDemandLine = RegEnable(io.UpRXREQ.bits.Addr >> 6, io.UpRXREQ.fire)
    val sameLine = lastDemandLine === (head.bits.Addr >> 6)
    XSPerfAccumulate("dual_blocked_cycles_same_line", blocked && sameLine)
    XSPerfAccumulate("dual_blocked_cycles_diff_line", blocked && !sameLine)
    XSPerfAccumulate("dual_blocked_requests_same_line", firstBlock && sameLine)
    XSPerfAccumulate("dual_blocked_requests_diff_line", firstBlock && !sameLine)
    L2TSHRCtrl.stallNames.zip(causes).zipWithIndex.foreach { case ((name, cause), i) =>
      dualPerf.causes(i) := blocked && cause
      XSPerfAccumulate(s"dual_blocked_requests_$name", firstBlock && cause)
      XSPerfAccumulate(s"dual_blocked_cycles_$name", blocked && cause)
      XSPerfAccumulate(s"dual_blocked_cycles_diff_line_$name", blocked && !sameLine && cause)
      XSPerfAccumulate(s"rxq_demand_stalled_$name", stalled && headDemand && cause)
      XSPerfAccumulate(s"rxq_stall_$name", cause)
      XSPerfAccumulate(s"rxq_pf_blocks_demand_$name", cause && pfBlocksDemand)
      XSPerfAccumulate(s"rxq_demand_blocks_demand_$name", cause && demandBlocksDemand)
    }

    // Split rxq_demand_stalled_req_busy_stash by the matching slot's REQ RBE.
    // Without the training sideband a Type-1 prefetch cannot be distinguished
    // from CPU demand. Do not emit a guessed breakdown in that configuration.
    if (pfTrainEnable && p(PerfCounterOptionsKey).enablePerfPrint) {
      val held = stalled && headDemand && busyStash
      val occupants = tshrs.map(_.reqOccupant.get)
      val internalPf = (reason.busySlots & VecInit(occupants.map(_.internalPf)).asUInt).orR
      val cpu = (reason.busySlots & VecInit(occupants.map(_.dcacheDemand)).asUInt).orR
      // Count each head once, even if it loses arbitration between two busy
      // cycles. A fire or an empty head ends its lifetime at the allocator.
      val seen = RegInit(false.B)
      seen := stalled && (seen || held)
      val first = held && !seen
      XSPerfAccumulate("rxq_demand_stalled_req_busy_stash_requests", first)
      for ((name, matches) <- Seq("internal_pf" -> internalPf,
                                 "dcache_demand" -> (!internalPf && cpu),
                                 "other" -> (!internalPf && !cpu))) {
        XSPerfAccumulate(s"rxq_demand_stalled_req_busy_stash_${name}_requests", first && matches)
        XSPerfAccumulate(s"rxq_demand_stalled_req_busy_stash_${name}_cycles", held && matches)
      }
    }

    // Sample at allocator fire. Keep timestamps live across perf clean.
    val sample = head.fire && headDemand
    val relieved = sample && olderPrefetch
    dualPerf.relieved := relieved
    XSPerfAccumulate("dual_relieved_requests", relieved)
    XSPerfAccumulate("dual_relieved_wait", Mux(relieved, waitCycles, 0.U))
    XSPerfAccumulate("dual_relieved_ge_1000", relieved && waitCycles >= 1000.U)
    XSPerfAccumulate("rxq_demand_in", io.UpRXREQ.fire)
    XSPerfAccumulate("rxq_pf_in", io.PfRXREQ.fire)
    XSPerfAccumulate("rxq_pf_inflight_drop_empty", dropEmpty)
    XSPerfAccumulate("rxq_pf_inflight_drop_full", dropFull)
    XSPerfAccumulate("rxq_pf_inflight_drop_skid", dropSkid)
    XSPerfAccumulate("dual_both_enq", io.UpRXREQ.fire && io.PfRXREQ.fire)
    XSPerfAccumulate("rxq_demand_out", sample)
    XSPerfAccumulate("rxq_demand_wait_sum", Mux(sample, waitCycles, 0.U))
    val edges = Seq(0, 1, 2, 3, 4, 5, 8, 16, 32, 64, 128, 256, 512, 1000)
    edges.zip(edges.tail).foreach { case (lo, hi) =>
      XSPerfAccumulate(s"rxq_wait_${lo}_${hi}", sample && waitCycles >= lo.U && waitCycles < hi.U)
    }
    XSPerfAccumulate("rxq_wait_ge_1000", sample && waitCycles >= 1000.U)
  }

  tshrs.foreach { case t =>
    tshrAlloc.io.fromTSHR(t.tshrId).bits := t.io.toAlloc
    tshrAlloc.io.fromTSHR(t.tshrId).valid := t.io.valid
    t.io.fromAlloc := tshrAlloc.io.toTSHR(t.tshrId)
  }
  // ----------------------------------------------------------------

  // -- TX channel connections
  // Admission advances only on enqueue. A rejected head in a full queue is
  // ejected so an independently deliverable EVB can expose the dependency escape.
  tshrs.foreach { t =>
    t.io.evb_retry := evb_retry(t.tshrId)
  }
  withReset(resetBranch("up_txevb_reset")) {
    hierarchicalFastArb(tshrs.map(_.io.UpTXEVB), arbEVB, Some("TSHRsToUpTXEVB"), rotateOnBlock = false)
  }

  XSPerfAccumulate("TSHRsToUpTXEVB_blocked", EVB.valid && !EVB.ready)
  XSPerfAccumulate("TSHRsToUpTXEVB_eject", evb_eject)
  XSPerfAccumulate("TSHRsToUpTXEVB_retry", evb_retry.orR)
  val evbBlockedLen = withReset(controlReset) {
    RegInit(0.U(32.W))
  }
  when (EVB.fire) {
    evbBlockedLen := 0.U
  }.elsewhen (EVB.valid && !EVB.ready) {
    evbBlockedLen := evbBlockedLen + 1.U
  }
  XSPerfHistogram("TSHRsToUpTXEVB_blocked_len", evbBlockedLen, EVB.fire, 0, 40, 2, right_strict = true)
  XSPerfHistogram("TSHRsToUpTXEVB_blocked_len", evbBlockedLen, EVB.fire, 40, 800, 40, left_strict = true)

  withReset(resetBranch("up_txsnp_reset")) {
    fastArb(tshrs.map(_.io.UpTXSNP), io.UpTXSNP, Some("TSHRsToUpTXSNP"))
  }
  withReset(resetBranch("up_txrsp_reset")) {
    fastArb(tshrs.map(_.io.UpTXRSP), io.UpTXRSP, Some("TSHRsToUpTXRSP"))
  }
  withReset(resetBranch("up_txdat_reset")) {
    fastArb(tshrs.map(_.io.UpTXDAT), io.UpTXDAT, Some("TSHRsToUpTXDAT"))
  }
  withReset(resetBranch("dn_txreq_reset")) {
    val arbOutput = Wire(Decoupled(new CHIBundleREQ))
    fastArb(tshrs.map(_.io.DnTXREQ), arbOutput, Some("TSHRsToDnTXREQ"))
    outputPipeline(arbOutput, io.DnTXREQ, paramL2.dnTxReqOutputMode, "dn_txreq_output_queue")
  }
  withReset(resetBranch("dn_txrsp_reset")) {
    val arbOutput = Wire(Decoupled(new CHIBundleRSP))
    hierarchicalFastArb(tshrs.map(_.io.DnTXRSP), arbOutput, Some("TSHRsToDnTXRSP"),
      groupSize = 8, rotateOnBlock = false)
    outputPipeline(arbOutput, io.DnTXRSP, paramL2.dnTxRspOutputMode, "dn_txrsp_output_queue")
  }
  withReset(resetBranch("dn_txdat_reset")) {
    val arbOutput = Wire(Decoupled(new CHIBundleDAT))
    fastArb(tshrs.map(_.io.DnTXDAT), arbOutput, Some("TSHRsToDnTXDAT"))
    outputPipeline(arbOutput, io.DnTXDAT, paramL2.dnTxDatOutputMode, "dn_txdat_output_queue")
  }
  // ----------------------------------------------------------------

  // -- Directory connections
  val directory = withReset(resetBranch("directory_reset")) {
    Module(new Directory)
  }
  directory.resetRoot := resetTree.subtreeRoot("directory_internal")

  private val engineConfig = L2DRRIPRSQConfig.fromL2(paramL2, paramCCHI.TagAlias_Width)
  val replacement = withReset(resetBranch("replacement_reset")) {
    Module(new L2ReplacementEngine(engineConfig, groupedReset = true))
  }
  replacement.trackerReset.get.zipWithIndex.foreach { case (leaf, group) =>
    val first = group * engineConfig.trackersPerLeaf
    val end = math.min(first + engineConfig.trackersPerLeaf, engineConfig.tshrs)
    leaf := resetTree.branch(s"tracker_group_${group}_reset", resetBranchDepth,
      (first until end).map(i => s"replacement.tracker_$i"))
  }
  replacement.io.directoryInitialized := directory.io.initialized
  replacement.io.debug.readValid := false.B
  replacement.io.debug.readSet := 0.U
  for ((t, i) <- tshrs.zipWithIndex) {
    val port = t.io.replacement
    replacement.io.replRd(i) <> port.req.rd
    port.req.retry := replacement.io.replRdRetry(i)
    port.req.resp <> replacement.io.replResp(i)
    replacement.io.dirRd(i) <> port.repl_hit_update
    replacement.io.dirRel(i) <> port.repl_release_update
    port.repl_release_update_done := replacement.io.dirRelUpdateDone(i)
  }
  directory.io.replRead <> replacement.io.replDirectoryRead
  replacement.io.replDirectoryReadResp <> directory.io.replReadResp
  replacement.io.replDirectoryS3 <> directory.io.replReadS3
  directory.io.replReadLateCandidate := replacement.io.replDirectoryS3Candidate

  directory.io.toDir.zip(tshrs.map(_.io.toDir)).foreach { case (sink, source) => { 
    sink := source 
  }}

  directory.io.fromDir.zip(tshrs.map(_.io.fromDir)).foreach { case (source, sink) => {
    sink := source
  }}

  directory.io.tshrIdle := tshrs.map(!_.io.valid)

  // Only a fresh REQ owns an early read. A same-cycle merge also asserts
  // alloc.REQ, but shares its slot with another allocation. Leave merged
  // requests and active-slot reuse to the normal Directory proxy.
  directory.io.earlyDirRead.foreach { early =>
    val ownerOH = VecInit(tshrAlloc.io.toTSHR.map { slot =>
      val a = slot.alloc
      a.REQ && !a.EVT && !a.EVB && !a.SNP
    }).asUInt
    early.valid := ownerOH.orR
    early.bits.paddr := upRxReqEntry.bits.Addr
    early.bits.ownerOH := ownerOH
    for ((t, i) <- tshrs.zipWithIndex) {
      t.io.earlyDirReadAccepted.get := early.ready && ownerOH(i)
      when (early.ready && ownerOH(i)) {
        assert(upRxReqEntry.fire && !t.io.valid)
        assert(tshrAlloc.io.toTSHR(i).paddr === early.bits.paddr)
      }
    }
  }

  // ----------------------------------------------------------------

  // -- Data Storage connections
  val dataStorage = withReset(resetBranch("data_storage_reset")) {
    Module(new DataStorage)
  }

  // Qualify the Directory hit and DS slot once. Only the responding
  // TSHR can accept; a busy DS leaves its normal read request intact.
  dataStorage.io.earlyRead.foreach { early =>
    val hit = directory.io.earlyDSRead.get
    val eligible = VecInit(tshrs.map(_.io.earlyDSReadEligible.get)).asUInt
    early.bits := hit.bits
    early.valid := hit.valid && eligible.orR
    tshrs.foreach(_.io.earlyDSReadReady.get := hit.valid && early.ready)
    when (early.fire) {
      assert(eligible === UIntToOH(hit.bits.owner, paramL2.mshrSize))
      assert((directory.io.toDir(hit.bits.owner).PADDR >> offsetBits)(setBits - 1, 0) === hit.bits.set)
      assert(directory.io.fromDir(hit.bits.owner).META.way === hit.bits.way)
    }
  }

  dataStorage.io.fromTSHR.zip(tshrs.map(_.io.toDS)).foreach { case (sink, source) => {
    sink := source
  }}

  dataStorage.io.toTSHR.zip(tshrs.map(_.io.fromDS)).foreach { case (source, sink) => {
    sink := source
  }}
  // ----------------------------------------------------------------

  // -- TSHR Inter-Unlocking connections
  tshrs.map(_.io.self_unlock_dir).zipWithIndex.foreach { case (sink, i) => {
    sink := tshrs.map(_.io.peer_unlock_dir(i)).orR
  }}

  tshrs.map(_.io.self_unlock_dir_tshrId).zipWithIndex.foreach { case (sink, i) => {
    sink := Mux1H(tshrs.map(_.io.peer_unlock_dir(i)), tshrs.map(_.tshrId.U))
  }}

  tshrs.map(_.io.self_unlock_ds).zipWithIndex.foreach { case (sink, i) => {
    sink := tshrs.map(_.io.peer_unlock_ds(i)).orR
  }}

  tshrs.map(_.io.self_unlock_dir_ack).zipWithIndex.foreach { case (sink, i) => {
    sink := tshrs.map(t => t.io.peer_unlock_ack && t.io.peer_unlock_ack_tshrId === i.U).orR
  }}
  // ----------------------------------------------------------------

  // -- P-Credit Pool connections
  io.toPCreditPool.zip(tshrs.map(_.io.toPCreditPool)).foreach { case (sink, source) => {
    sink := source
  }}

  io.fromPCreditPool.zip(tshrs.map(_.io.fromPCreditPool)).foreach { case (source, sink) => {
    sink := source
  }}
  // ----------------------------------------------------------------

  // -- Client Table connections
  io.toClientTableREQ.zip(tshrs.map(_.io.toClientTableREQ)).foreach { case (sink, source) => {
    sink := source
  }}

  io.fromClientTableREQ.zip(tshrs.map(_.io.fromClientTableREQ)).foreach { case (source, sink) => {
    sink := source
  }}

  io.toClientTableEVT.zip(tshrs.map(_.io.toClientTableEVT)).foreach { case (sink, source) => {
    sink := source
  }}

  io.fromClientTableEVT.zip(tshrs.map(_.io.fromClientTableEVT)).foreach { case (source, sink) => {
    sink := source
  }}
  // ----------------------------------------------------------------

  println(resetTree.graphString)
}
