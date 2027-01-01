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

  // -- Array banks -----------------------------------------------------
  // Keep a common owner pool and allocation order. Each bank sees only
  // its own requests, before arbitration, including raw read and lock masks.
  private val bankIds = 0 until arrayBanks
  private val engineConfig = L2DRRIPRSQConfig.fromL2(paramL2, paramCCHI.TagAlias_Width)
  private val directoryReset = resetBranch("directory_reset")
  private val directoryRoot = resetTree.subtreeRoot("directory_internal")
  private val replacementReset = resetBranch("replacement_reset")
  private val trackerResets = Seq.tabulate(engineConfig.trackerGroups) { group =>
    val first = group * engineConfig.trackersPerLeaf
    val end = math.min(first + engineConfig.trackersPerLeaf, engineConfig.tshrs)
    resetTree.branch(s"tracker_group_${group}_reset", resetBranchDepth,
      (first until end).map(i => s"replacement.tracker_$i"))
  }
  private val dsReset = resetBranch("data_storage_reset")
  val directories = bankIds.map(_ => withReset(directoryReset) { Module(new Directory) })
  val dataStores = bankIds.map(_ => withReset(dsReset) { Module(new DataStorage) })
  val replacements = bankIds.map { b =>
    val config = if (arrayBanks == 1) engineConfig else engineConfig.copy(banks = 1, partition = Some(b))
    val engine = withReset(replacementReset) { Module(new L2ReplacementEngine(config, groupedReset = true)) }
    engine.trackerReset.get.zip(trackerResets).foreach { case (leaf, branch) => leaf := branch }
    engine
  }
  val retryQueues = bankIds.map { _ =>
    withReset(controlReset) { Module(new L2ReplacementRetryQueue(nMSHR, paramL2.sets, paramL2.ways)) }
  }
  private val ownerBank = VecInit(tshrs.map(_.io.arrayBankId)).asUInt
  private def localOwners(b: Int): UInt = if (b == 0) ~ownerBank else ownerBank
  private def forOwner[T <: Data](i: Int, ports: Seq[T]): T =
    if (arrayBanks == 1) ports.head else Mux(ownerBank(i), ports(1), ports(0))

  // One policy per slice. Same-edge followers see the old PSEL. Saturate
  // bank 0 then bank 1; opposite votes do not cancel at both boundaries.
  if (arrayBanks == 2) {
    val policy = replacements.map(_.io.partition.get)
    val policy_psel = withReset(replacementReset) { RegInit(512.U(10.W)) }
    val next = policy.foldLeft(policy_psel) { (value, bank) =>
      bank.psel := policy_psel
      Mux(bank.increment && !value.andR, value + 1.U,
        Mux(bank.decrement && value.orR, value - 1.U, value))
    }
    policy_psel := next
    for (b <- bankIds) policy(b).peerBusy := policy(1 - b).busy
    assert(!(directories(0).io.retryLocked & directories(1).io.retryLocked).orR)
  }

  // Only the comparison configuration couples issue. Stall the head
  // through ready so its S3 candidate is refreshed after the stall.
  if (arrayBanks == 2 && paramL2.serializeVictimIssue) {
    val preferSecond = withReset(controlReset) { RegInit(false.B) }
    val ports = directories.map(_.io.replRead)
    val second = ports(1).valid && (!ports(0).valid || preferSecond)
    directories(0).io.victimPermit := !second
    directories(1).io.victimPermit := second
    when (ports(0).fire || ports(1).fire) { preferSecond := !second }
    assert(!(ports(0).fire && ports(1).fire))
  } else directories.foreach(_.io.victimPermit := true.B)

  // -- Speculative and allocation-time Directory reads -----------------
  // The previous probe's bank and address are held by its local S2 regs.
  // Share only the registered fact that the departing head had a probe.
  val probeIssued = VecInit(directories.map(_.io.probeIssued)).asUInt
  val probeToken = withReset(controlReset) { RegInit(0.U(arrayBanks.W)) }
  probeToken := probeIssued
  val headProbed = probeToken.orR
  val headAddress = if (affinity) indexed(upRxReqEntry.bits.Addr, setBitsBySource.get.head) else upRxReqEntry.bits.Addr
  val incoming = io.upstream.UpRXREQ
  val probeAddress = if (affinity) indexed(incoming.bits.Addr, localBit(incoming.bits.Addr)) else incoming.bits.Addr
  private def addressBank(addr: UInt): UInt = arrayBank(addr(offsetBits + setBits - 1, offsetBits))
  val freshOwnerOH = VecInit(tshrAlloc.io.toTSHR.map { slot =>
    val a = slot.alloc
    a.REQ && !a.EVT && !a.EVB && !a.SNP
  }).asUInt
  if (paramL2.enableSpeculativeDirRead) {
    val previous = RegNext(incoming.bits.asUInt)
    assert(PopCount(probeToken) <= 1.U)
    when (headProbed) {
      assert(upRxReqEntry.valid && upRxReqEntry.bits.asUInt === previous)
      assert(probeToken === UIntToOH(addressBank(headAddress), arrayBanks))
    }
  }

  // -- Bank-local issue, lock ownership and replay ----------------------
  for (b <- bankIds) {
    val dir = directories(b).io
    val ds = dataStores(b).io
    val engine = replacements(b).io
    val retry = retryQueues(b).io
    val local = localOwners(b)
    directories(b).resetRoot := directoryRoot
    dir.allocationOrder := tshr_allocation_order
    ds.allocationOrder := tshr_allocation_order
    dir.tshrIdle := tshrs.map(!_.io.valid)
    dir.speculativeDirRead.foreach { probe =>
      probe.empty := !upRxReqEntry.valid
      probe.paddr := probeAddress
      probe.valid := incoming.fire && (!upRxReqEntry.valid || upRxReqEntry.fire) && addressBank(probeAddress) === b.U
    }
    dir.headProbed := headProbed
    dir.earlyDirRead.foreach { early =>
      early.valid := freshOwnerOH.orR && addressBank(headAddress) === b.U
      early.bits.paddr := headAddress
      early.bits.ownerOH := freshOwnerOH
    }

    engine.directoryInitialized := dir.initialized
    engine.debug.readValid := false.B
    engine.debug.readSet := 0.U
    dir.replRead <> engine.replDirectoryRead
    engine.replDirectoryReadResp <> dir.replReadResp
    engine.replDirectoryS3 <> dir.replReadS3
    dir.replReadLateCandidate := engine.replDirectoryS3Candidate
    when (dir.replRead.valid) { assert(arrayBank(dir.replRead.bits.set) === b.U) }

    // A tracker rejection does not consume a permit. Only a failed
    // victim response enrolls a retry; each bank has its own W0/W1/W2.
    val requests = tshrs.map(_.io.replacement.req.rd)
    retry.order := tshr_allocation_order
    retry.live := VecInit(tshrs.map(_.io.valid)).asUInt & local
    retry.set := VecInit(requests.map(_.bits.paddr(offsetBits + setBits - 1, offsetBits)))
    retry.request := VecInit(requests.map(_.valid)).asUInt & local
    retry.accepted := VecInit(tshrs.indices.map(i => engine.replRd(i).fire && !engine.replRdRetry(i))).asUInt
    retry.returned := VecInit(engine.replResp.map(_.fire)).asUInt
    retry.retry := VecInit(engine.replResp.map(r => r.fire && r.bits.retry)).asUInt
    retry.locked := dir.retryLocked
    retry.release := dir.retryRelease
    assert(!((retry.locked | retry.returned | retry.accepted) & ~local).orR)

    for ((t, i) <- tshrs.zipWithIndex) {
      val src = t.io.toDir
      val dst = dir.toDir(i)
      dst := src
      dst.DirRd := local(i) && src.DirRd
      dst.DirWb := local(i) && src.DirWb
      dst.ReplLockCandidate := local(i) && src.ReplLockCandidate
      // Keep the same-cycle acceptance local. The TSHR also sees the
      // selected conflict for its own state, but is not in this feedback arc.
      dst.ReplLock := dst.ReplLockCandidate && !dir.fromDir(i).ReplLockConflict
      assert(dst.ReplLock === (local(i) && src.ReplLock))
      dst.REPL_LOCK_RELEASE := local(i) && src.REPL_LOCK_RELEASE
      when (dst.DirRd || dst.DirWb || dst.ReplLockCandidate) { assert(addressBank(dst.PADDR) === b.U) }
      when (dir.fromDir(i).DirRdResp) { assert(local(i)) }

      val cmd = ds.fromTSHR(i)
      cmd := t.io.toDS
      cmd.DSBufRd := local(i) && t.io.toDS.DSBufRd
      cmd.DSBufAheadRd := local(i) && t.io.toDS.DSBufAheadRd
      cmd.DSBufWb := local(i) && t.io.toDS.DSBufWb
      when (cmd.DSBufRd || cmd.DSBufAheadRd || cmd.DSBufWb) { assert(arrayBank(cmd.SET) === b.U) }
      val reply = ds.toTSHR(i)
      when (reply.DSBufRdResp || reply.DSBufAheadRdResp || reply.DSBufWbLaunch || reply.DSBufWbComp) {
        assert(local(i))
      }

      val port = t.io.replacement
      engine.replRd(i).valid := retry.request(i) && retry.allow(i)
      engine.replRd(i).bits := port.req.rd.bits
      engine.replResp(i).ready := local(i) && port.req.resp.ready
      engine.dirRd(i).valid := local(i) && port.repl_hit_update.valid
      engine.dirRd(i).bits := port.repl_hit_update.bits
      engine.dirRel(i).valid := local(i) && port.repl_release_update.valid
      engine.dirRel(i).bits := port.repl_release_update.bits
      when (engine.dirRd(i).valid) { assert(arrayBank(engine.dirRd(i).bits.set) === b.U) }
      when (engine.dirRel(i).valid) { assert(arrayBank(engine.dirRel(i).bits.set) === b.U) }
      when (engine.replResp(i).valid || engine.dirRelUpdateDone(i)) { assert(local(i)) }
    }

    // Same-cycle S4 -> DS. No merged row, permission, owner or ready
    // reduction across banks. A denied hit remains with its ordinary proxy.
    ds.earlyRead.foreach { early =>
      val hit = dir.earlyDSRead.get
      val owner = VecInit(dir.fromDir.map(_.DirRdResp)).asUInt
      val eligible = owner & VecInit(tshrs.map(_.io.earlyDSReadEligible.get)).asUInt
      val unique = owner & VecInit(tshrs.map(_.io.earlyDSReadNeedsUnique.get)).asUInt
      early.valid := hit.valid && eligible.orR && (!unique.orR || dir.earlyDSReadUnique.get)
      early.bits := hit.bits
      when (early.fire) {
        assert(eligible === UIntToOH(hit.bits.owner, nMSHR))
        assert(arrayBank(hit.bits.set) === b.U)
        assert(dir.toDir(hit.bits.owner).PADDR(offsetBits + setBits - 1, offsetBits) === hit.bits.set)
        assert(dir.fromDir(hit.bits.owner).META.way === hit.bits.way)
      }
    }
  }

  // -- Owner returns --------------------------------------------------
  // The release-settling mask in each TSHR depends on these completion
  // flags. Collect next owners BEFORE the existing response edge; merging
  // after it would connect both banks' status flops to both lock tables.
  // Rows, victim tags, way and DS payload still come from the local bank.
  private val dirReadOwners = withReset(controlReset) {
    RegNext(directories.map(_.io.readOwnerNext).reduce(_ | _), 0.U(nMSHR.W))
  }
  private val dsReadOwners = withReset(controlReset) {
    RegNext(dataStores.map(_.io.readOwnerNext).reduce(_ | _), 0.U(nMSHR.W))
  }
  private val victimOwners = withReset(controlReset) { RegInit(0.U(nMSHR.W)) }
  private val victimRetries = withReset(controlReset) { RegInit(0.U(nMSHR.W)) }
  private val victimHeld = victimOwners & ~VecInit(tshrs.map(_.io.replacement.req.resp.ready)).asUInt
  private val victimResults = directories.map(_.io.replReadResp)
  private val victimNew = victimResults.map(r => Mux(r.fire, UIntToOH(r.bits.tracker, nMSHR), 0.U(nMSHR.W)))
  private val retryNew = victimResults.zip(victimNew).map { case (r, ids) => Mux(r.bits.retry, ids, 0.U) }
  victimOwners := victimHeld | victimNew.reduce(_ | _)
  victimRetries := (victimHeld & victimRetries) | retryNew.reduce(_ | _)
  assert(!(victimHeld & victimNew.reduce(_ | _)).orR)

  for ((t, i) <- tshrs.zipWithIndex) {
    val dirReply = forOwner(i, directories.map(_.io.fromDir(i)))
    val dsReply = forOwner(i, dataStores.map(_.io.toTSHR(i)))
    t.io.fromDir := dirReply
    t.io.fromDS := dsReply
    if (arrayBanks == 2) {
      t.io.fromDir.DirRdResp := dirReadOwners(i)
      t.io.fromDS.DSBufRdResp := dsReadOwners(i)
      assert(dirReadOwners(i) === dirReply.DirRdResp && dsReadOwners(i) === dsReply.DSBufRdResp)
    }
    t.io.earlyDirReadAccepted.foreach { accepted =>
      accepted := freshOwnerOH(i) && directories.map(_.io.earlyDirRead.get.fire).reduce(_ || _)
      when (accepted) {
        assert(upRxReqEntry.fire && !t.io.valid)
        assert(tshrAlloc.io.toTSHR(i).paddr === upRxReqEntry.bits.Addr)
        if (affinity) assert(headAddress(6) === t.io.allocationSetBit.get)
      }
    }
    t.io.earlyDSReadReady.foreach { accepted =>
      accepted := dataStores.map { store =>
        val early = store.io.earlyRead.get
        early.fire && early.bits.owner === i.U
      }.reduce(_ || _)
    }

    val port = t.io.replacement
    val engines = replacements.map(_.io)
    port.req.rd.ready := forOwner(i, bankIds.map(b => engines(b).replRd(i).ready && retryQueues(b).io.allow(i)))
    port.req.retry := forOwner(i, engines.map(_.replRdRetry(i)))
    val resultValid = forOwner(i, engines.map(_.replResp(i).valid))
    port.req.resp.valid := resultValid
    val result = forOwner(i, engines.map(_.replResp(i).bits))
    port.req.resp.bits := result
    if (arrayBanks == 2) {
      port.req.resp.valid := victimOwners(i)
      port.req.resp.bits.retry := victimRetries(i)
      assert(victimOwners(i) === resultValid)
      when (resultValid) { assert(victimRetries(i) === result.retry) }
    }
    if (affinity) {
      // Restore the physical line before self-alias checks, snooping or EVB.
      port.req.resp.bits.paddr := indexed(result.paddr, (sliceIdx % 2 == 1).B)
    }
    port.repl_hit_update.ready := forOwner(i, engines.map(_.dirRd(i).ready))
    port.repl_release_update.ready := forOwner(i, engines.map(_.dirRel(i).ready))
    port.repl_release_update_done := forOwner(i, engines.map(_.dirRelUpdateDone(i)))
  }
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
