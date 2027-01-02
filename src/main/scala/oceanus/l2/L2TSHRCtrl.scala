package oceanus.l2

import chisel3._
import chisel3.util._
import utility._
import oceanus.chi.bundle._
import oceanus.compactchi._
import oceanus.l2._
import oceanus.l2.L2Common._
import oceanus.l2.L2AddressMapping.{indexed, localBit}
import oceanus.l2.L2Directory._
import oceanus.l2.L2DataStorage._
import oceanus.l2.tshr._
import org.chipsalliance.cde.config.Parameters
import freechips.rocketchip.util.SeqBoolBitwiseOps
import freechips.rocketchip.util.SeqToAugmentedSeq
import xscache.oceanus.compactchi.HasCCHIParameters


trait L2SliceLocatable {

  val sliceNum: Int
  val sliceIdx: Int
  val sliceNID: Int

  def getTSHRIdFromDnTxnID(txnId: UInt) = txnId >> log2Ceil(sliceNum)

  def getSliceIdxFromTxnID(txnId: UInt) = if (sliceNum > 1) txnId(log2Ceil(sliceNum) - 1, 0) else 0.U

  def routeSliceFromTxnID(txnId: UInt) = getSliceIdxFromTxnID(txnId) === sliceIdx.U

  def getTxnIDFromTSHRId(tshrId: Int) = (tshrId.U << log2Ceil(sliceNum)) | sliceIdx.U(log2Ceil(sliceNum).W)
}

class L2TSHRCtrl(val sliceNum: Int, val sliceIdx: Int, val sliceNID: Int, val nodeId: Int,
                 upstreamLayout: Option[L2UpstreamLayout] = None)(implicit val p: Parameters) extends Module
    with HasL2Params 
    with L2SliceLocatable
    with HasCCHIParameters {

  // Standalone slice generators use the original shared upstream interface.
  private val layout = upstreamLayout.getOrElse(new L2UpstreamLayout(
    new L2Configuration(nodeId, eSAM = true, slices = 0 until sliceNum), paramL2))
  private val affinity = layout.affinity

  val io = IO(new Bundle {
    val consts = Input(new L2SliceConsts(sliceNum))

    val upstream = new L2SliceUpstreamPort(layout)

    val DnRXSNP = Flipped(Decoupled(new CHIBundleSNP))
    val snpProbeSetBit = Option.when(layout.predecodeSnp)(Input(Bool()))
    val DnTXREQ = Decoupled(new CHIBundleREQ)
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
      case "control_reset" => Seq("replacement_allow_queue", "tshr_allocation_order", "evb_queue", "request_entry_pipelines", "dn_rx_input_pipeline", "up_rx_input_pipeline", "evb_retry", "evbBlockedLen")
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

  // -- Slice entry pipelines -------------------------------------------
  val dnRxSnpEntry = withReset(controlReset) {
    entryPipeline(io.DnRXSNP, paramL2.dnRxSnpInputMode, "dn_rxsnp_entry_queue")
  }
  val upstreamFabric = withReset(controlReset) {
    Module(new L2SliceUpstreamFabric(layout, sliceIdx))
  }
  upstreamFabric.io.upstream <> io.upstream
  val upRxReqEntry = upstreamFabric.io.req
  val upRxEvtEntry = upstreamFabric.io.evt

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
  val tshrs = Seq.tabulate(paramL2.mshrSize) { i =>
    withReset(tshrResetBranches(i / resetTshrGroupSize)) {
      Module(new L2TSHR(sliceNum, i, affinity))
    }
  }

  tshrs.zipWithIndex.foreach { case (t, i) =>
    t.io.req_reset := tshrReqResetBranches(i)
    t.io.snp_reset := tshrSnpResetBranches(i)
    t.io.evt_reset := tshrEvtResetBranches(i)
    t.io.consts.tshrId := i.U
    t.io.consts.sliceIdx := io.consts.sliceIdx
    t.io.consts.sliceNID := io.consts.sliceNID
    t.io.consts.nodeId := io.consts.nodeId
    t.io.consts.clientNID := io.consts.clientNID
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

  // The allocator chooses ownership of REQ/EVT. Existing transactions
  // receive RSP/DAT through a one-hot selection and shared payload bus.
  tshrs.zipWithIndex.foreach { case (t, i) =>
    t.io.UpRXEVT := upRxEvtEntry.bits
    t.io.DnRXSNP := dnRxSnpEntry.bits
    t.io.UpRXEVB := EVB.bits
    t.io.UpRXREQ := upRxReqEntry.bits

    t.io.UpRXRSP.valid := upstreamFabric.io.rsp.valid(i)
    t.io.UpRXRSP.bits := upstreamFabric.io.rsp.bits
    t.io.UpRXDAT.valid := upstreamFabric.io.dat.valid(i)
    t.io.UpRXDAT.bits := upstreamFabric.io.dat.bits

    upstreamFabric.io.UpTXSNP(i) <> t.io.UpTXSNP
    upstreamFabric.io.UpTXRSP(i) <> t.io.UpTXRSP
    upstreamFabric.io.UpTXDAT(i).connect(t)

    t.io.DnRXRSP.valid := dnRxRspValid && getTSHRIdFromDnTxnID(dnRxRspBits.TxnID.get) === t.tshrId.U
    t.io.DnRXRSP.bits := dnRxRspBits

    t.io.DnRXDAT.valid := dnRxDatValid && getTSHRIdFromDnTxnID(dnRxDatBits.TxnID.get) === t.tshrId.U
    t.io.DnRXDAT.bits := dnRxDatBits
  }

  assert(!dnRxRspValid || (PopCount(tshrs.map(_.io.DnRXRSP.valid)) =/= 0.U), "DnRXRSP valid but no TSHR selected, flit lost")
  assert(!dnRxDatValid || (PopCount(tshrs.map(_.io.DnRXDAT.valid)) =/= 0.U), "DnRXDAT valid but no TSHR selected, flit lost")
  // ----------------------------------------------------------------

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

  // One allocation order per slice. Normal Directory and DS reads and
  // direct hit returns issue at most once per lifetime. They can share
  // age even when each resource has a different set of eligible TSHRs.
  val tshr_allocated = VecInit(tshrAlloc.io.toTSHR.map(_.alloc.asUInt.orR)).asUInt
  val tshr_allocation_order = withReset(controlReset) {
    L2TSHRAge.allocationOrder(tshr_allocated)
  }
  upstreamFabric.io.allocationOrder := tshr_allocation_order

  // Compute set parity once per incoming line, in parallel with allocation.
  // The allocator still compares true physical addresses, including EVB.
  private val setBitsBySource = Option.when(affinity)(Seq(
    localBit(upRxReqEntry.bits.Addr), localBit(upRxEvtEntry.bits.Addr),
    localBit(dnRxSnpEntry.bits.Addr.get << 3), localBit(EVB.bits.Addr)))

  tshrs.foreach { case t =>
    t.io.allocationSetBit.foreach { bit =>
      val a = tshrAlloc.io.toTSHR(t.tshrId).alloc
      bit := Mux1H(Seq(a.REQ, a.EVT, a.SNP, a.EVB), setBitsBySource.get)
    }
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

  // Keep these leaves in the original trunk allocation order.
  upstreamFabric.io.snpReset := resetBranch("up_txsnp_reset")
  upstreamFabric.io.rspReset := resetBranch("up_txrsp_reset")
  upstreamFabric.io.datReset := resetBranch("up_txdat_reset")

  withReset(resetBranch("dn_txreq_reset")) {
    val arbOutput = Wire(Decoupled(new CHIBundleREQ))
    // Age continuous downstream requests independently of the slot lifetime.
    val tx = tshrs.map(_.io.DnTXREQ)
    val want = VecInit(tx.map(_.valid)).asUInt
    val win = L2TSHRAge.oldestWaiting(want, arbOutput.ready)
    arbOutput.valid := want.orR
    arbOutput.bits := Mux1H(win, tx.map(_.bits))
    tx.zipWithIndex.foreach { case (req, i) => req.ready := win(i) && arbOutput.ready }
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
  directory.io.allocationOrder := tshr_allocation_order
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

  // Only block the replacement admission handshake. In particular, leave
  // hit/release training and the fixed S4 return path independent of parking.
  val replacement_allow = {
    val queue = withReset(controlReset) {
      Module(new L2ReplacementRetryQueue(paramL2.mshrSize, paramL2.sets, paramL2.ways))
    }
    val requests = tshrs.map(_.io.replacement.req)
    queue.io.order := tshr_allocation_order
    queue.io.live := VecInit(tshrs.map(_.io.valid)).asUInt
    queue.io.set := VecInit(requests.map(_.rd.bits.paddr(offsetBits + setBits - 1, offsetBits)))
    queue.io.request := VecInit(requests.map(_.rd.valid)).asUInt
    queue.io.accepted := VecInit(requests.map(r => r.rd.fire && !r.retry)).asUInt
    queue.io.returned := VecInit(requests.map(_.resp.fire)).asUInt
    queue.io.retry := VecInit(requests.map(r => r.resp.fire && r.resp.bits.retry)).asUInt
    queue.io.locked := directory.io.retryLocked
    queue.io.release := directory.io.retryRelease
    queue.io.allow
  }

  for ((t, i) <- tshrs.zipWithIndex) {
    val port = t.io.replacement
    replacement.io.replRd(i).bits := port.req.rd.bits
    replacement.io.replRd(i).valid := port.req.rd.valid && replacement_allow(i)
    port.req.rd.ready := replacement.io.replRd(i).ready && replacement_allow(i)
    port.req.retry := replacement.io.replRdRetry(i)
    port.req.resp <> replacement.io.replResp(i)
    if (affinity) {
      // The victim response holds a local set, not the physical channel bit.
      // Restore PA[6] before self-alias checks, snooping or EVB allocation.
      port.req.resp.bits.paddr := indexed(replacement.io.replResp(i).bits.paddr, (sliceIdx % 2 == 1).B)
    }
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

  // -- Directory admission ------------------------------------------------
  // REQ and SNP share a fixed-priority allocation cluster. Its head address
  // is known before the PA match or owner encoding. Keep the allocator PA
  // physical; only the arrays use the exchanged set bit.
  val dir_snp_head = paramL2.earlySnpDirRead.B && dnRxSnpEntry.valid
  val dir_snp_addr = dnRxSnpEntry.bits.Addr.get << 3
  val dir_req_addr = upRxReqEntry.bits.Addr

  directory.io.speculativeDirRead.foreach { probe =>
    val req = io.upstream.UpRXREQ
    val snp = io.DnRXSNP
    val reqEmpty = !upRxReqEntry.valid
    val reqProbe = req.fire && (reqEmpty || upRxReqEntry.fire)
    val snpProbe = paramL2.speculativeSnpDirRead.B && snp.fire && !dnRxSnpEntry.valid && !req.fire

    // A REQ enqueue into an empty SKID keeps its existing S1 opportunity,
    // even with a SNP at allocation. Probe SNP only into an empty SNP SKID.
    // The address mux never waits for the allocator to accept a REQ head.
    probe.prefer := reqEmpty && (!dir_snp_head || req.fire)
    probe.valid := reqProbe || snpProbe
    probe.snp := snpProbe

    // Every valid REQ probe has req.fire, and every SNP probe excludes it.
    // Select the payload without waiting for SNP routing or SKID occupancy.
    // Only speculative S1 uses the sideband. The SKIDs keep physical addresses;
    // the allocation path independently derives its index from the stored head.
    def probeAddr(addr: UInt, setBit: Option[Bool]): UInt = setBit.map(indexed(addr, _)).getOrElse(addr)
    val reqProbeAddr = probeAddr(req.bits.Addr, io.upstream.reqProbeSetBit)
    val snpProbeAddr = probeAddr(snp.bits.Addr.get << 3, io.snpProbeSetBit)
    probe.paddr := (if (paramL2.speculativeSnpDirRead)
      Mux(req.fire, reqProbeAddr, snpProbeAddr) else reqProbeAddr)
    io.upstream.reqProbeSetBit.foreach { bit =>
      when (req.valid) { assert(bit === localBit(req.bits.Addr)) }
    }
    io.snpProbeSetBit.foreach { bit =>
      when (snp.valid) { assert(bit === localBit(snp.bits.Addr.get << 3)) }
    }

    // Each source has a non-flowing queue. Its next head proves line
    // identity without putting a second PA comparison on the bind path.
    withReset(controlReset) {
      val previous = RegNext(req.bits)
      when (RegNext(reqProbe, false.B)) {
        assert(upRxReqEntry.valid && upRxReqEntry.bits.asUInt === previous.asUInt,
          "Speculative REQ did not become the next SKID head")
      }
      if (paramL2.speculativeSnpDirRead) {
        val previousSnp = RegNext(snp.bits)
        when (RegNext(snpProbe, false.B)) {
          assert(dnRxSnpEntry.valid && dnRxSnpEntry.bits.asUInt === previousSnp.asUInt,
            "Speculative SNP did not become the next SKID head")
        }
      }
    }
  }

  // Only the fresh, unmerged cluster winner may claim a row. Reuse and
  // co-allocation with EVT/EVB stay on the normal Directory proxy path.
  directory.io.earlyDirRead.foreach { early =>
    val ownerOH = VecInit(tshrAlloc.io.toTSHR.map { slot =>
      val a = slot.alloc
      (a.REQ || (paramL2.earlySnpDirRead.B && a.SNP)) && !a.EVT && !a.EVB
    }).asUInt
    val reqAddr = if (affinity) indexed(dir_req_addr, setBitsBySource.get.head) else dir_req_addr
    val snpAddr = if (affinity) indexed(dir_snp_addr, setBitsBySource.get(2)) else dir_snp_addr

    // Only the last cluster is guaranteed to have no later slot merges.
    // Fixed SNP priority also identifies the winner when SNP reads are disabled.
    require(tshrAlloc.config.cluster.last.toSet == Set(L2TSHRAllocTarget.SNP, L2TSHRAllocTarget.REQ) &&
      !tshrAlloc.config.clusterRRArb)
    early.valid := tshrAlloc.io.freshAlloc.last && (paramL2.earlySnpDirRead.B || !dnRxSnpEntry.valid)
    assert(early.valid === ownerOH.orR, "Early Directory allocation disagrees with the TSHR grants")

    early.bits.snp := dir_snp_head
    early.bits.paddr := Mux(dir_snp_head, snpAddr, reqAddr)
    early.bits.ownerOH := ownerOH
    for ((t, i) <- tshrs.zipWithIndex) {
      val slot = tshrAlloc.io.toTSHR(i)
      t.io.earlyDirReadAccepted.get := early.ready && ownerOH(i)
      when (early.ready && ownerOH(i)) {
        assert(!t.io.valid && !slot.reuse.asUInt.orR && PopCount(slot.alloc.asUInt) === 1.U)
        assert(slot.alloc.SNP === dir_snp_head)
        assert(Mux(dir_snp_head, dnRxSnpEntry.fire, upRxReqEntry.fire))
        assert(slot.paddr === Mux(dir_snp_head, dir_snp_addr, dir_req_addr))
        if (affinity) assert(early.bits.paddr(6) === t.io.allocationSetBit.get)
      }
    }
  }

  // ----------------------------------------------------------------

  // -- Data Storage connections
  val dataStorage = withReset(resetBranch("data_storage_reset")) {
    Module(new DataStorage)
  }

  dataStorage.io.allocationOrder := tshr_allocation_order

  // Qualify the Directory hit and DS slot once. Only the responding
  // TSHR can accept; a busy DS leaves its normal read request intact.
  dataStorage.io.earlyRead.foreach { early =>
    val hit = directory.io.earlyDSRead.get
    val eligible = VecInit(tshrs.map(_.io.earlyDSReadEligible.get)).asUInt
    // Only the S4 owner reports its permission requirement. An S hit
    // cannot start a ReadUnique while the downstream upgrade is pending.
    val needsUnique = tshrs.map(_.io.earlyDSReadNeedsUnique.get).reduce(_ || _)
    val permitted = hit.valid && (!needsUnique || directory.io.earlyDSReadUnique.get)
    early.bits := hit.bits
    early.valid := permitted && eligible.orR
    tshrs.foreach(_.io.earlyDSReadReady.get := permitted && early.ready)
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

// One key drives a local group of exact set comparisons. The same matches
// feed both membership and retention, so neither decision needs a new stage.
class L2RetryKeyGroup(lanes: Int, setBits: Int) extends RawModule {
  val io = IO(new Bundle {
    val key = Input(UInt(setBits.W))
    val set = Input(Vec(lanes, UInt(setBits.W)))
    val pending = Input(UInt(lanes.W))
    val members = Output(UInt(lanes.W))
    val keep = Output(Bool())
  })
  val matches = VecInit(io.set.map(_ === io.key)).asUInt
  io.members := matches
  io.keep := (matches & io.pending).orR
}

// The REQ vPipe already retains s_repl and the entire request while rd.ready is
// low. Park just its lane here, outside the engine's active dependency graph.
// A permit grants an attempt, never a way: S4 remains the only lock authority.
class L2ReplacementRetryQueue(n: Int, sets: Int, ways: Int) extends Module {
  private val setBits = log2Ceil(sets)
  private def mask(bits: Seq[Bool]): UInt = VecInit(bits).asUInt
  private def matches(set: UInt): UInt = mask(io.set.map(_ === set))

  val io = IO(new Bundle {
    val order = Input(L2TSHRAge.matrix(n))
    val set = Input(Vec(n, UInt(setBits.W)))
    val live = Input(UInt(n.W))
    val request = Input(UInt(n.W))
    val accepted = Input(UInt(n.W))
    val returned = Input(UInt(n.W))
    val retry = Input(UInt(n.W))
    val locked = Input(UInt(n.W))
    val release = Flipped(Valid(UInt(setBits.W)))
    val allow = Output(UInt(n.W))
  })

  // Keep the permit through tracker backpressure. Count an accepted attempt
  // through the response handshake; the lock and its owner count only once.
  val retry_wait = RegInit(0.U(n.W))
  val retry_permit = RegInit(0.U(n.W))
  val retry_flight = RegInit(0.U(n.W))
  val retry_pending = RegInit(0.U(n.W))
  val retry_wake = Wire(UInt(n.W))
  retry_flight := (retry_flight & ~io.returned) | io.accepted
  retry_permit := (retry_permit & ~io.accepted) | retry_wake

  // A stream of fresh arrivals must not repeatedly steal the last free way.
  // Every 32 clocks promote surviving retry owners. Protect the oldest such
  // owner through all its attempts, including a rejected tracker allocation.
  val retry_epoch = RegInit(0.U(5.W))
  val retry_sample = RegInit(0.U(n.W))
  val retry_overdue = RegInit(0.U(n.W))
  val retry_done = io.returned & ~io.retry
  retry_epoch := retry_epoch + 1.U
  retry_sample := Mux(retry_epoch.andR, retry_pending, retry_sample) & ~retry_done
  retry_overdue := (retry_overdue | Mux(retry_epoch.andR, retry_sample, 0.U)) & ~retry_done
  val retry_protect = RegInit(0.U(n.W))
  retry_protect := L2TSHRAge.oldest(retry_overdue, io.order)
  val retry_guard_valid = RegNext((retry_protect & retry_overdue).orR, false.B)
  val retry_guard_set = RegNext(Mux1H(retry_protect, io.set))
  val retry_guard = matches(retry_guard_set) & Fill(n, retry_guard_valid)

  // Learn up to four congested sets. Hold a key until its final retry
  // completes. A full filter falls back to ordinary retry enrollment;
  // no transaction depends on a key being present. Qualify before rd.fire.
  val retry_keys = 4
  val retry_key_valid = RegInit(0.U(retry_keys.W))
  val retry_key_set = Reg(Vec(retry_keys, UInt(setBits.W)))
  val retry_failed = RegNext(io.retry.orR, false.B)
  val retry_failed_set = RegNext(Mux1H(io.retry, io.set))
  val retry_known = (mask(retry_key_set.map(_ === retry_failed_set)) & retry_key_valid).orR
  val retry_insert = PriorityEncoderOH(~retry_key_valid) & Fill(retry_keys, retry_failed && !retry_known)
  val retry_groups = retry_key_set.map { key =>
    (0 until n by 8).map { low =>
      val end = math.min(low + 8, n)
      val group = Module(new L2RetryKeyGroup(end - low, setBits))
      group.io.key := key
      group.io.set := VecInit(io.set.slice(low, end))
      group.io.pending := retry_pending(end - 1, low)
      group.io
    }
  }
  val retry_members = retry_groups.map(groups => Cat(groups.reverse.map(_.members)))
  val retry_keep = mask(retry_groups.map(groups => mask(groups.map(_.keep)).orR))
  retry_key_valid := (retry_key_valid & retry_keep) | retry_insert
  for (i <- 0 until retry_keys) {
    when (retry_insert(i)) { retry_key_set(i) := retry_failed_set }
  }
  val retry_filter = (0 until retry_keys).map(i => retry_members(i) & Fill(n, retry_key_valid(i))).reduce(_ | _)

  // Sample the union on the original guard/filter edge. Permit and wait
  // stay on their own update paths so tracker backpressure costs no cycle.
  val retry_block = RegNext(retry_guard | retry_filter, 0.U(n.W))
  assert(PopCount(io.retry) <= 1.U)
  val retry_join = io.request & ~retry_pending & retry_block
  io.allow := retry_permit | ~(retry_wait | retry_block)
  retry_pending := (retry_pending & ~retry_done) | io.retry | retry_join
  retry_wait := (retry_wait & ~retry_wake) | io.retry | retry_join

  // W0: alternate release hints with a rotating level check. A lost hint,
  // an unlock before enrollment, or a stale S2 snapshot cannot strand a lane.
  val retry_rotate = RegInit(0.U(n.W))
  val retry_upper = retry_wait & retry_rotate
  // Resolve the two scan ranges in parallel. Select between their set
  // addresses only after the local priority encoders and read muxes.
  val retry_upper_valid = retry_upper.orR
  val retry_upper_first = L2Directory.hierarchicalFirstOne(retry_upper, n)
  val retry_wrap_first = L2Directory.hierarchicalFirstOne(retry_wait, n)
  val retry_scan_set = Mux(retry_upper_valid,
    Mux1H(retry_upper_first, io.set), Mux1H(retry_wrap_first, io.set))

  val retry_prefer_scan = RegInit(false.B)
  val retry_event = io.release.valid && !retry_prefer_scan
  retry_prefer_scan := retry_event
  // Lane i is after the winner iff the selected interval has a request
  // below i. Build both masks directly, in parallel with the set lookup.
  def retryPrefix(bits: UInt): UInt = mask((0 until n).map { i =>
    if (i == 0) false.B else bits(i - 1, 0).orR
  })
  when (!retry_event && retry_wait.orR) {
    retry_rotate := Mux(retry_upper_valid, retryPrefix(retry_upper), retryPrefix(retry_wait))
  }
  val retry_query = RegNext(Mux(retry_event, io.release.bits, retry_scan_set))
  val retry_query_valid = RegNext(retry_wait.orR, false.B)

  // W1: a lock's set is its owner's stable, slice-local array index. One
  // comparison per TSHR covers both the effective lock and a replay permit.
  val retry_match = matches(retry_query) & Fill(n, retry_query_valid)
  val retry_candidates = RegInit(0.U(n.W))
  retry_candidates := retry_match & retry_wait
  val retry_used = RegInit(0.U(n.W))
  retry_used := retry_match & (io.locked | retry_flight | retry_permit | io.accepted)

  // W2: the preceding wake was still waiting at the W1 sample edge. Charge
  // that permit here and exclude it from the current oldest selection.
  val retry_previous = RegInit(0.U(n.W))
  retry_previous := retry_wake
  val retry_overlap = (retry_candidates & retry_previous).orR
  val retry_count = PopCount(retry_used)
  val retry_capacity = Mux(retry_overlap, retry_count < (ways - 1).U, retry_count < ways.U)
  val retry_eligible = retry_candidates & retry_wait
  val retry_oldest = L2TSHRAge.oldest(retry_eligible, io.order)
  retry_wake := retry_oldest & Fill(n, retry_capacity)

  // Only one S4 result per cycle. The local protocol always accepts a held
  // result, and no REQ may retire or be recycled with an outstanding permit.
  assert(!(io.retry & ~io.returned).orR && !(io.returned & ~retry_flight).orR)
  assert(!(io.accepted & (~io.request | ~io.allow | retry_flight)).orR)
  assert(!((retry_pending | retry_flight) & ~io.live).orR)
  assert(!((retry_wait | retry_permit) & ~io.request).orR)
  assert(!(retry_wait & retry_permit).orR && !((retry_wait | retry_permit) & retry_flight).orR)
  assert(!((retry_wait | retry_permit) & ~retry_pending).orR)
  assert(!(retry_pending & ~(retry_wait | retry_permit | retry_flight)).orR)
  assert(PopCount(retry_wake) <= 1.U && !(retry_wake & ~retry_wait).orR)
}
