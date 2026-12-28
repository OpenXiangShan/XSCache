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
      case "control_reset" =>
        val control = Seq("evb_queue", "request_entry_pipelines", "dn_rx_input_pipeline", "up_rx_input_pipeline", "evb_retry", "evbBlockedLen")
        if (paramL2.enableHOHA) "tshr_allocation_order" +: control else control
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
  val tshr_allocation_order = Option.when(paramL2.enableHOHA) {
    val tshr_allocated = VecInit(tshrAlloc.io.toTSHR.map(_.alloc.asUInt.orR)).asUInt
    withReset(controlReset) { L2TSHRAge.allocationOrder(tshr_allocated) }
  }
  upstreamFabric.io.allocationOrder.foreach(_ := tshr_allocation_order.get)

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
    val tx = tshrs.map(_.io.DnTXREQ)
    if (paramL2.enableHOHA) {
      // Age continuous downstream requests independently of the slot lifetime.
      val want = VecInit(tx.map(_.valid)).asUInt
      val win = L2TSHRAge.oldestWaiting(want, arbOutput.ready)
      arbOutput.valid := want.orR
      arbOutput.bits := Mux1H(win, tx.map(_.bits))
      tx.zipWithIndex.foreach { case (req, i) => req.ready := win(i) && arbOutput.ready }
    } else {
      fastArb(tx, arbOutput, Some("TSHRsToDnTXREQ"))
    }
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
  directory.io.allocationOrder.foreach(_ := tshr_allocation_order.get)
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

  // Every fresh REQ needs a Directory lookup. Probe only the address;
  // allocation decides ownership and the REQ vPipe checks permissions.
  // The original policy probes only an empty SKID. HOHA also probes on
  // simultaneous dequeue/enqueue: when there is one entry, the dequeue
  // makes the arriving request the next head. Never probe a waiting tail.
  // Directory availability never feeds back into the enqueue handshake.
  directory.io.speculativeDirRead.foreach { probe =>
    val req = io.upstream.UpRXREQ
    val addr = req.bits.Addr
    probe.empty := !upRxReqEntry.valid
    // Exchange uses the same local set bit as the next cycle's early read.
    // The SKID and allocator keep the physical address.
    probe.paddr := (if (affinity) indexed(addr, localBit(addr)) else addr)
    val nextHead = if (paramL2.enableHOHA) probe.empty || upRxReqEntry.fire else probe.empty
    probe.valid := nextHead && req.fire

    withReset(controlReset) {
      val previous = RegNext(req.bits)
      when (RegNext(probe.valid, false.B)) {
        assert(upRxReqEntry.valid && upRxReqEntry.bits.asUInt === previous.asUInt,
          "Speculative Directory request did not become the next SKID head")
      }
    }
  }

  // Only a fresh REQ owns an early read. A same-cycle merge also asserts
  // alloc.REQ, but shares its slot with another allocation. Leave merged
  // requests and active-slot reuse to the normal Directory proxy.
  directory.io.earlyDirRead.foreach { early =>
    val ownerOH = VecInit(tshrAlloc.io.toTSHR.map { slot =>
      val a = slot.alloc
      a.REQ && !a.EVT && !a.EVB && !a.SNP
    }).asUInt
    early.valid := ownerOH.orR
    early.bits.paddr := (if (affinity) indexed(upRxReqEntry.bits.Addr, setBitsBySource.get.head)
                         else upRxReqEntry.bits.Addr)
    early.bits.ownerOH := ownerOH
    for ((t, i) <- tshrs.zipWithIndex) {
      t.io.earlyDirReadAccepted.get := early.ready && ownerOH(i)
      when (early.ready && ownerOH(i)) {
        assert(upRxReqEntry.fire && !t.io.valid)
        assert(tshrAlloc.io.toTSHR(i).paddr === upRxReqEntry.bits.Addr)
        if (affinity) assert(early.bits.paddr(6) === tshrs(i).io.allocationSetBit.get)
      }
    }
  }

  // ----------------------------------------------------------------

  // -- Data Storage connections
  val dataStorage = withReset(resetBranch("data_storage_reset")) {
    Module(new DataStorage)
  }

  dataStorage.io.allocationOrder.foreach(_ := tshr_allocation_order.get)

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
