package oceanus.l2

import chisel3._
import chisel3.util._
import utility._
import utility.sram.SRAMTemplate
import xscache.coupledL2.utils.SplittedSRAM
import oceanus.l2._
import oceanus.compactchi._
import org.chipsalliance.cde.config.{Field, Parameters}
import xscache.oceanus.compactchi.HasCCHIParameters

case object L2DirectoryBlockRefillFaultModeKey extends Field[Int](0)

object L2DirectoryBlockRefillFaultMode {
  val NeverUnlock = 2
}

object L2Directory {

  def roundRobinOneHot(last: UInt, mask: UInt, n: Int): UInt = {
    require(n > 0)
    require(last.getWidth == math.max(1, log2Ceil(n)) && mask.getWidth == n)
    val w = math.max(1, log2Ceil(n))
    val start = Mux(last === (n - 1).U, 0.U(w.W), last + 1.U)
    val startOneHot = UIntToOH(start, n)
    val beforeStart = ((1.U((n + 1).W) << start) - 1.U)(n - 1, 0)
    val upper = Mux(last === (n - 1).U, 0.U(n.W), mask & ~beforeStart)
    val firstUpper = upper & (~upper + 1.U)
    val firstAny = mask & (~mask + 1.U)
    Mux(upper.orR, firstUpper, Mux(mask.orR, firstAny, startOneHot))
  }

  def hierarchicalRoundRobinOneHot(last: UInt, mask: UInt, n: Int): UInt = {
    require(n > 0)
    val w = math.max(1, log2Ceil(n))
    require(last.getWidth == w && mask.getWidth == n)
    val groupCount = (n + 7) / 8
    val groupW = math.max(1, log2Ceil(groupCount))
    val lastPadded = last.pad(3 + groupW)
    val lastGroup = if (groupCount == 1) 0.U(groupW.W) else lastPadded(3 + groupW - 1, 3)
    val lastLane = lastPadded(2, 0)
    val laneUpperMask = VecInit((0 until 8).map(i => i.U > lastLane)).asUInt
    val groupMasks = (0 until groupCount).map { g =>
      val groupWidth = math.min(8, n - g * 8)
      val group = mask(g * 8 + groupWidth - 1, g * 8)
      if (groupWidth == 8) group else Cat(0.U((8 - groupWidth).W), group)
    }
    val upperGroups = groupMasks.zipWithIndex.map { case (group, g) =>
      Mux(g.U > lastGroup, group,
        Mux(g.U === lastGroup, group & laneUpperMask, 0.U(8.W)))
    }

    def firstOne(groups: Seq[UInt]): UInt = {
      val groupValid = VecInit(groups.map(_.orR)).asUInt
      val groupOH = PriorityEncoderOH(groupValid)
      val laneOH = groups.map(group => PriorityEncoderOH(group))
      val selectedGroups = (0 until groupCount).map { g =>
        laneOH(g) & Fill(8, groupOH(g))
      }
      Cat(selectedGroups.reverse)(n - 1, 0)
    }

    val upperFirst = firstOne(upperGroups)
    val anyFirst = firstOne(groupMasks)
    val start = Mux(last === (n - 1).U, 0.U(w.W), last + 1.U)
    val startOneHot = UIntToOH(start, n)
    Mux(upperGroups.map(_.orR).reduce(_ || _), upperFirst,
      Mux(mask.orR, anyFirst, startOneHot))
  }

  def hierarchicalFirstOne(mask: UInt, n: Int): UInt = {
    require(n > 0 && mask.getWidth == n)
    val groupCount = (n + 7) / 8
    val groups = (0 until groupCount).map { g =>
      val groupWidth = math.min(8, n - g * 8)
      val group = mask(g * 8 + groupWidth - 1, g * 8)
      if (groupWidth == 8) group else Cat(0.U((8 - groupWidth).W), group)
    }
    val groupOH = PriorityEncoderOH(VecInit(groups.map(_.orR)).asUInt)
    val laneOH = groups.map(group => PriorityEncoderOH(group))
    val selectedGroups = (0 until groupCount).map { g =>
      laneOH(g) & Fill(8, groupOH(g))
    }
    Cat(selectedGroups.reverse)(n - 1, 0)
  }

  def thermometerRoundRobinOneHot(upperMask: UInt, mask: UInt, n: Int): UInt = {
    require(n > 0 && upperMask.getWidth == n && mask.getWidth == n)
    val upper = mask & upperMask
    val upperFirst = hierarchicalFirstOne(upper, n)
    val anyFirst = hierarchicalFirstOne(mask, n)
    Mux(upper.orR, upperFirst, Mux(mask.orR, anyFirst, 0.U(n.W)))
  }

  def thermometerUpperNext(winner: UInt): UInt = {
    val n = winner.getWidth
    val widenedWinner = Cat(0.U(1.W), winner)
    val nextUpper = (~(widenedWinner - 1.U)) << 1
    nextUpper(n - 1, 0)
  }

  def thermometerUpperNextGrouped(winner: UInt): UInt = {
    val n = winner.getWidth
    require(n > 0)
    val groupCount = (n + 7) / 8
    val groups = (0 until groupCount).map { g =>
      val groupWidth = math.min(8, n - g * 8)
      val group = winner(g * 8 + groupWidth - 1, g * 8)
      if (groupWidth == 8) group else Cat(0.U((8 - groupWidth).W), group)
    }
    val groupValid = groups.map(_.orR)
    val nextBits = groups.zipWithIndex.flatMap { case (group, g) =>
      val lowerGroups = if (g == 0) {
        false.B
      } else {
        VecInit((0 until g).map(groupValid)).asUInt.orR
      }
      (0 until 8).map { lane =>
        val index = g * 8 + lane
        if (index >= n) {
          false.B
        } else {
          val withinLower = if (lane == 0) false.B else group(lane - 1, 0).orR
          withinLower || lowerGroups
        }
      }
    }
    VecInit(nextBits).asUInt
  }

  // Refill lock table entry: one slot per TSHR (indexed by TSHR ID), holding the
  // victim (set,way) picked by that TSHR's in-flight refill until its fill
  // commit lands. A TSHR holds at most one outstanding lock.
  // hitHold marks a reservation transferred from that refill, or created by an
  // unsatisfied initial-hit ReadUnique, MakeUnique, or StashUnique, until its
  // final allocating DirWb commits.
  class RefillLockEntry(implicit val p: Parameters) extends Bundle with HasL2Params {
    val valid = Bool()
    val set = UInt(setBits.W)
    val way = UInt(wayBits.W)
    val wayOH = UInt(paramL2.ways.W)
    val hitHold = Bool()
  }

  object MetaState {

    def apply() = UInt(2.W)

    def UU: UInt = 3.U(2.W)
    def US: UInt = 2.U(2.W)
    def S: UInt = 1.U(2.W)
    def I: UInt = 0.U(2.W)

    def atLeastS(state: UInt): Bool = state >= MetaState.S
    def atLeastU(state: UInt): Bool = state >= MetaState.US

    def isClientU(state: UInt, client: Bool) = {
      Mux(state === UU, client, false.B)
    }

    def isClientS(state: UInt, client: Bool) = {
      Mux(state === US || state === S, client, false.B)
    }

    def toLocal(state: UInt): L2CacheLocalState = {
      val value = Wire(new L2CacheLocalState)
      value.bits := ParallelLookUp(state, Seq(
        (UU, L2CacheStates.U),
        (US, L2CacheStates.U),
        (S , L2CacheStates.S),
        (I , L2CacheStates.I)
      ))
      value
    }
  }

  // Meta: coherence state (NO tag — tag is internal to Directory)
  class Meta(implicit val p: Parameters) extends Bundle with HasL2Params with HasCCHIParameters {
    val state = MetaState()
    val dirty = Bool()
    val clients = Vec(1, Bool()) // TODO: parameterize with coherent l2 client count
    val alias = UInt(paramCCHI.TagAlias_Width.W)
    val prefetch = Bool()
  }

  class MetaReadResult(implicit override val p: Parameters) extends Meta with HasL2Params {
    val way = UInt(wayBits.W)
    val hit = Bool() // DirRd tag hit
  }

  class MetaWriteMask(implicit val p: Parameters) extends Bundle with HasL2Params {
    val state = Bool()
    val dirty = Bool()
    val clients = Vec(1, Bool()) // TODO: parameterize with coherent l2 client count
    val alias = Bool()
    val prefetch = Bool()

    def any = this.asUInt.orR

    def maskAndWrite(dst: Meta, src: Meta): Unit = {
      when (state) { dst.state := src.state }
      when (dirty) { dst.dirty := src.dirty }
      when (alias) { dst.alias := src.alias }
      when (prefetch) { dst.prefetch := src.prefetch }
      clients.zip(dst.clients.zip(src.clients)).foreach { case (mask, (dst, src)) => when (mask) { dst := src } }
    }

    def maskAndWrite(dst: Meta, dstFlag: MetaWriteMask, src: Meta): Unit = {
      maskAndWrite(dst, src)
      when (state) { dstFlag.state := true.B }
      when (dirty) { dstFlag.dirty := true.B }
      when (alias) { dstFlag.alias := true.B }
      when (prefetch) { dstFlag.prefetch := true.B }
      clients.zip(dstFlag.clients).foreach { case (mask, dst) => when (mask) { dst := true.B } }
    }

    def unmaskAndWrite(dst: Meta, src: Meta): Unit = {
      when (!state) { dst.state := src.state }
      when (!dirty) { dst.dirty := src.dirty }
      when (!alias) { dst.alias := src.alias }
      when (!prefetch) { dst.prefetch := src.prefetch }
      clients.zip(dst.clients.zip(src.clients)).foreach { case (mask, (dst, src)) => when (!mask) { dst := src } }
    }
  }

  object MetaWriteMask {
    def empty(implicit p: Parameters): MetaWriteMask = 0.U.asTypeOf(new MetaWriteMask)
  }

  class PathToDirectoryUOPs extends Bundle {
    val DirRd = Bool()
    val DirWb = Bool()
    val ReplLock = Bool() // Fire-and-forget hit-way reservation, outside normal arbitration
    val ReplLockCandidate = Bool()
  }

  class PathToDirectory(implicit val p: Parameters) extends PathToDirectoryUOPs with HasL2Params {
    val TSHRID = UInt(mshrIndexWidth.W)
    val PADDR = UInt(paramL2.physicalAddrWidth.W)
    val WAY = UInt(wayBits.W)
    val META = new L2Directory.Meta // only applicable for DirWb
    val META_WEN = new L2Directory.MetaWriteMask // only applicable for DirWb
    val TAG_WEN = Bool()
    // Set of the following cycle's registered hit candidate, if any.
    val REPL_LOCK_SET_EARLY = UInt(setBits.W)
    val REPL_LOCK_WAY = UInt(wayBits.W)
    val REPL_LOCK_HELD_OH = UInt(paramL2.ways.W)
    val REPL_LOCK_S4_OH = UInt(paramL2.ways.W) // Candidate-qualified S4 exclusion only
    val REPL_LOCK_RELEASE = Bool()
  }

  class PathFromDirectoryUOPs extends Bundle {
    val DirRdArbComp = Bool()
    val DirRdResp = Bool()
    val DirWbArbComp = Bool()
    val ReplLockConflict = Bool()
  }

  class PathFromDirectory(implicit val p: Parameters) extends PathFromDirectoryUOPs with HasL2Params {
    val TSHRID = UInt(mshrIndexWidth.W)
    val META = new L2Directory.MetaReadResult // only applicable for DirRd
  }

  // Directory entry assembled from the split tag and meta arrays
  class DirEntry(implicit val p: Parameters) extends Bundle with HasL2Params {
    val tag = UInt(tagWidth.W)
    val meta = new L2Directory.Meta
  }
}

// S1 arbitrates, S2 accesses the single-port arrays, S3 captures their
// outputs and the refined hint, S4 chooses and reserves the actual victim.
class Directory(implicit val p: Parameters) extends Module with HasL2Params with HasCCHIParameters {
  private val config = L2DRRIPRSQConfig.fromL2(paramL2, paramCCHI.TagAlias_Width)
  require(config.metaWidth == new L2Directory.Meta().getWidth)
  val idxW    = log2Ceil(nMSHR)
  private val enableDirStateProbe = p(L2SliceDirStateProbeEnableKey)
  private val blockRefillFaultMode = p(L2DirectoryBlockRefillFaultModeKey).U(2.W)

  // Timing-only payload pruning: corresponding valid/state controls retain reset
  // and qualify every use of these data registers after reset.
  private def payloadReg[T <: Data](gen: T): T = {
    if (paramL2.enableResetPayloadPruning) Reg(gen) else RegInit(0.U.asTypeOf(gen))
  }
  private def payloadNext[T <: Data](next: T): T = {
    if (paramL2.enableResetPayloadPruning) RegNext(next) else RegNext(next, 0.U.asTypeOf(next))
  }
  private def payloadEnable[T <: Data](next: T, enable: Bool): T = {
    if (paramL2.enableResetPayloadPruning) {
      RegEnable(next, enable)
    } else {
      RegEnable(next, 0.U.asTypeOf(next), enable)
    }
  }

  val io = IO(new Bundle {
    val allocationOrder = Input(L2TSHRAge.matrix(nMSHR))
    val toDir   = Input(Vec(nMSHR, new L2Directory.PathToDirectory))
    val fromDir = Output(Vec(nMSHR, new L2Directory.PathFromDirectory))
    val tshrIdle = Input(Vec(nMSHR, Bool()))
    val initialized = Output(Bool())
    val earlyDSRead = Option.when(paramL2.enableEarlyDSRead)(Valid(new L2DataStorage.EarlyRead))
    val earlyDSReadUnique = Option.when(paramL2.enableEarlyDSRead)(Output(Bool()))

    // A Directory probe is a speculative local tag/meta read, not a snoop
    // sent to L1. It starts on REQ or SNP SKID enqueue, before a TSHR owns it.
    val speculativeDirRead = Option.when(paramL2.enableSpeculativeDirRead)(Input(new Bundle {
      val prefer = Bool()
      val snp = Bool()
      val valid = Bool()
      val paddr = UInt(paramL2.physicalAddrWidth.W)
    }))
    // At allocation, a fresh, unmerged TSHR can claim the previous probe
    // in S2 or issue its own read in S1. Otherwise the normal proxy handles it.
    val earlyDirRead = Option.when(paramL2.enableEarlyDirRead)(Flipped(Decoupled(new Bundle {
      val snp = Bool()
      val paddr = UInt(paramL2.physicalAddrWidth.W)
      val ownerOH = UInt(nMSHR.W)
    })))
    val retryLocked = Output(UInt(nMSHR.W))
    val retryRelease = Valid(UInt(setBits.W))
    val replRead = Flipped(Decoupled(new L2DRRIPRSQReplDirectoryRead(config)))
    val replReadResp = Decoupled(new L2DRRIPRSQReplDirectoryReadResp(config))
    val replReadS3 = Output(Valid(UInt(idxW.W)))
    val replReadLateCandidate = Input(UInt(wayBits.W))
    val debugStateWrite = if (enableDirStateProbe) {
      Some(Output(new Bundle {
        val valid = Bool()
        val set = UInt(setBits.W)
        val way = UInt(wayBits.W)
        val state = L2Directory.MetaState()
        val dirty = Bool()
        val client0 = Bool()
      }))
    } else {
      None
    }
  })

  val resetRoot = IO(Input(Reset()))

  private val resetBranchDepth = if (paramL2.resetInputPipelineStages == 0) 0 else 1
  private val resetTree = new L2ResetTreeContext(
    resetRoot,
    paramL2.resetInputPipelineStages,
    asynchronous = !paramL2.bypassResetGen
  )
  private val lockTableReset = Seq.tabulate((nMSHR + 7) / 8) { group =>
    val first = group * 8
    val end = math.min(first + 8, paramL2.mshrSize)
    resetTree.branch(
      s"directory_locktable_group_${group}_reset",
      resetBranchDepth,
      (first until end).map(i => s"lockTable_$i")
    )
  }

  private def resetDomain(input: Reset): Reset = {
    if (paramL2.bypassResetGen) input.asBool else input.asAsyncReset
  }

  val sets = paramL2.sets
  val ways = paramL2.ways
  val tagArray = Module(new SplittedSRAM(
    gen = UInt(tagWidth.W), set = sets, way = ways, waySplit = 2,
    singlePort = true, readMCP2 = false,
    hasMbist = paramL2.hasMbist, hasSramCtl = paramL2.hasSramCtl,
    suffix = Some("l2_tag")
  ))
  val metaArray = Module(new SRAMTemplate(
    gen = new L2Directory.Meta, set = sets, way = ways,
    singlePort = true, useBitmask = true,
    hasMbist = paramL2.hasMbist, hasSramCtl = paramL2.hasSramCtl,
    suffix = Some("l2_meta")
  ))

  // The pending refill bypass makes the registered commit visible before the
  // physical table update, without overriding a newer same-slot hit lock.
  // Its one-hot identity is registered so current-cycle conflicts avoid a
  // binary TSHR decoder on the effective-lock fanout.
  val lockTableRows = (0 until nMSHR).map { row =>
    withReset(resetDomain(lockTableReset(row / 8))) {
      RegInit(0.U.asTypeOf(new L2Directory.RefillLockEntry)).suggestName(s"lockTable_$row")
    }
  }
  val lockTable = VecInit(lockTableRows)
  val refillPending_s4 = RegInit(false.B)
  // The pending valid bit resets independently. Every acquisition fills all
  // fields together; the bypass, set preview and conflict checks use them
  // only while valid. Keep stale payload off the asynchronous reset tree.
  val refillPendingOH_s4 = payloadReg(UInt(nMSHR.W))
  val refillPendingSet_s4 = payloadReg(UInt(setBits.W))
  val refillPendingWay_s4 = payloadReg(UInt(wayBits.W))
  val refillPendingWayOH_s4 = payloadReg(UInt(ways.W))
  val refillThisEntryVec = VecInit((0 until nMSHR).map { i =>
    refillPending_s4 && refillPendingOH_s4(i)
  })
  val effectiveLockTable = Wire(Vec(nMSHR, new L2Directory.RefillLockEntry))
  for (i <- 0 until nMSHR) {
    effectiveLockTable(i).valid := refillThisEntryVec(i) || lockTable(i).valid
    effectiveLockTable(i).hitHold := Mux(refillThisEntryVec(i), false.B, lockTable(i).hitHold)
    effectiveLockTable(i).set := Mux(refillThisEntryVec(i), refillPendingSet_s4, lockTable(i).set)
    effectiveLockTable(i).way := Mux(refillThisEntryVec(i), refillPendingWay_s4, lockTable(i).way)
    effectiveLockTable(i).wayOH := Mux(refillThisEntryVec(i), refillPendingWayOH_s4, lockTable(i).wayOH)
  }

  val initActive = RegInit(true.B)
  val initSet = RegInit(0.U(setBits.W))
  val initMeta = Wire(new L2Directory.Meta)
  initMeta.state := L2Directory.MetaState.I
  initMeta.dirty := false.B
  initMeta.alias := 0.U
  initMeta.clients.foreach(_ := false.B)
  initMeta.prefetch := false.B
  val initEntry = Wire(new L2Directory.DirEntry)
  initEntry.tag := 0.U
  initEntry.meta := initMeta
  val initMetaMask = Wire(new L2Directory.Meta)
  initMetaMask.state := Fill(2, true.B)
  initMetaMask.dirty := true.B
  initMetaMask.alias := Fill(paramCCHI.TagAlias_Width, true.B)
  initMetaMask.clients.foreach(_ := true.B)
  initMetaMask.prefetch := true.B
  val initWayMask = Fill(ways, true.B)
  when(initActive) {
    when(initSet === (sets - 1).U) {
      initActive := false.B
    }.otherwise {
      initSet := initSet + 1.U
    }
  }

  def requestSet(req: L2Directory.PathToDirectory): UInt =
    req.PADDR(offsetBits + setBits - 1, offsetBits)
  val dirWbVec  = VecInit(io.toDir.map(_.DirWb))
  val dirWbUnlockVec = VecInit(io.toDir.zipWithIndex.map { case (req, i) =>
    val lock = effectiveLockTable(i)
    req.DirWb && req.TAG_WEN && lock.valid &&
      lock.set === requestSet(req) && (lock.wayOH & UIntToOH(req.WAY(wayBits - 1, 0), ways)).orR
  })
  val dirRdVec  = VecInit(io.toDir.map(_.DirRd))

  val req = io.replRead
  io.initialized := !initActive && !reset.asBool
  val anyDirRd = dirRdVec.asUInt.orR && !initActive
  val anyDirWb = dirWbVec.asUInt.orR && !initActive
  val grantReplRd = req.fire
  val normalSlot = io.initialized && !grantReplRd

  // Reserve a normal slot after seven replacement bypasses. A stalled
  // head stays in its queue; ready depends only on registered state.
  val dir_repl_bypasses = RegInit(0.U(3.W))
  val dir_normal_turn = dir_repl_bypasses.andR
  req.ready := io.initialized && !dir_normal_turn
  when (grantReplRd && (anyDirRd || anyDirWb)) {
    dir_repl_bypasses := dir_repl_bypasses + 1.U
  }.otherwise {
    dir_repl_bypasses := 0.U
  }

  // Read first on a new conflict. Repay the bypassed write on the next
  // normal slot. A replacement read neither consumes nor clears this turn.
  val dir_wb_owed = RegInit(false.B)
  val grantDirWb = normalSlot && anyDirWb && (!anyDirRd || dir_wb_owed)
  val grantDirRd = normalSlot && anyDirRd && (!anyDirWb || !dir_wb_owed)
  when (grantDirRd || grantDirWb) {
    dir_wb_owed := grantDirRd && anyDirWb
  }
  assert(!(dir_wb_owed && anyDirWb && grantDirRd), "Directory: write bypassed twice")

  XSPerfAccumulate("dir_wb_bypass", grantDirRd && anyDirWb)
  XSPerfAccumulate("dir_wb_repaid", grantDirWb && dir_wb_owed)

  val idleSlot = normalSlot && !anyDirWb && !anyDirRd

  // S1: grantProbe borrows an idle command slot for the next SKID head.
  // S2: s2_probe marks that read as unowned; s2_probe_snp identifies the
  // source (REQ = 0, SNP = 1). L2TSHRCtrl guarantees next-head identity,
  // so probeMatches only checks the source. It does not indicate a tag hit.
  val s2_probe = if (paramL2.enableSpeculativeDirRead) RegInit(false.B) else false.B
  val s2_probe_snp = if (paramL2.speculativeSnpDirRead) payloadNext(io.speculativeDirRead.get.snp) else false.B
  val probeMatches = io.earlyDirRead.map { early =>
    s2_probe && (s2_probe_snp === early.bits.snp)
  }.getOrElse(false.B)
  // The S1 mux is independent of the PA match. A matching S2 leaves S1
  // free for either source. A preferred REQ probe can also displace a
  // fresh SNP early read; the SNP then uses its ordinary proxy.
  val selectProbe = io.speculativeDirRead.map(_.prefer || probeMatches).getOrElse(false.B)
  val grantProbe = io.speculativeDirRead.map(_.valid && idleSlot && selectProbe).getOrElse(false.B)
  if (paramL2.enableSpeculativeDirRead) s2_probe := grantProbe

  // Binding uses the previous command, leaving S1 free for another probe.
  // A different source can issue in S1 but cannot claim the S2 read.
  // Keep write arbitration off both the physical read enable and address.
  val issueAllowed = idleSlot && !selectProbe
  val issueEarlyDirRd = io.earlyDirRead.map(_.valid && issueAllowed).getOrElse(false.B)

  val rrDirWbUpper = RegInit(0.U(idxW.W))

  import L2Directory.hierarchicalRoundRobinOneHot

  def oneHotToIndex(oneHot: UInt, n: Int): UInt = {
    val w = log2Ceil(n)
    VecInit((0 until w).map { bit =>
      balancedOr((0 until n).filter(i => (i & (1 << bit)) != 0).map(i => oneHot(i)))
    }).asUInt
  }

  def balancedOneHotMux(select: UInt, inputs: Seq[UInt]): UInt = {
    require(inputs.nonEmpty)
    require(inputs.map(_.getWidth).distinct.length == 1)
    val width = inputs.head.getWidth
    VecInit((0 until width).map { bit =>
      balancedOr(inputs.indices.map(i => select(i) && inputs(i)(bit)))
    }).asUInt
  }

  val winDirWbOH = hierarchicalRoundRobinOneHot(rrDirWbUpper, dirWbVec.asUInt, nMSHR)
  val winDirRdOH = L2TSHRAge.oldest(dirRdVec.asUInt, io.allocationOrder)
  val winDirWb = oneHotToIndex(winDirWbOH, nMSHR)
  val winDirRd = oneHotToIndex(winDirRdOH, nMSHR)
  when(grantDirWb)  { rrDirWbUpper := winDirWb }

  val winReq = Mux1H(winDirWbOH, io.toDir)
  val reqSet = requestSet(winReq)
  val dirWbTag = winReq.PADDR.head(tagWidth)
  val isDirWb = grantDirWb
  // Select the address on slot availability alone. Allocation qualifies
  // valid, but neither its PA match nor its owner encoding drives the SRAM
  // address mux. The SRAM needs the set now and the owner only on return.
  def selectReadAddress(normal: UInt, field: UInt => UInt): UInt =
    io.earlyDirRead.map { early =>
      val head = field(early.bits.paddr)
      val addr = io.speculativeDirRead.map(p => Mux(selectProbe, field(p.paddr), head)).getOrElse(head)
      Mux(idleSlot, addr, normal)
    }.getOrElse(normal)

  val s2_valid = RegNext(grantReplRd || grantDirRd || issueEarlyDirRd || grantProbe, false.B)
  val s2_isRepl = RegNext(grantReplRd, false.B)
  val s2_tshr = payloadNext(Mux(grantReplRd, req.bits.tracker, winDirRd))
  val s2_set = payloadNext(selectReadAddress(Mux(grantReplRd, req.bits.set,
    balancedOneHotMux(winDirRdOH, io.toDir.map(requestSet))),
    addr => addr(offsetBits + setBits - 1, offsetBits)))
  val s2_tag = payloadNext(selectReadAddress(Mux(grantReplRd, req.bits.paddr.head(tagWidth),
    balancedOneHotMux(winDirRdOH, io.toDir.map(_.PADDR.head(tagWidth)))),
    addr => addr.head(tagWidth)))
  when (grantReplRd) {
    assert(req.bits.tracker < nMSHR.U && !io.tshrIdle(req.bits.tracker))
    assert(req.bits.set === req.bits.paddr(offsetBits + setBits - 1, offsetBits))
    assert(req.bits.candidate < ways.U)
  }
  val tagReadData_s2 = tagArray.io.r(s2_valid, s2_set).resp.data
  val metaReadData_s2 = metaArray.io.r(s2_valid, s2_set).resp.data
  val dirReadData_s2 = Wire(Vec(ways, new L2Directory.DirEntry))
  for (w <- 0 until ways) {
    dirReadData_s2(w).tag := tagReadData_s2(w)
    dirReadData_s2(w).meta := metaReadData_s2(w)
  }

  // S2: a fresh allocation can claim the probe while S1 grants a write
  // to another set. The read accesses SRAM now, the write next cycle.
  // Compare each writer in parallel with arbitration; only the winner
  // matters. Even a metadata-only write to the same set blocks binding.
  val bindWithWrite = if (paramL2.enableSpeculativeDirRead) {
    val sameSet = VecInit(io.toDir.map(w => requestSet(w) === s2_set)).asUInt
    // Keep relaxed write overlap REQ-only. SNP requires a fully idle slot.
    !s2_probe_snp && grantDirWb && !anyDirRd && !(winDirWbOH & sameSet).orR
  } else false.B
  // Resolve S2 ownership independently of S1 issue. The late allocation
  // valid qualifies each path separately; ready acknowledges either path.
  val bindAllowed = probeMatches && (idleSlot || bindWithWrite)
  io.earlyDirRead.foreach { early =>
    early.ready := issueAllowed || bindAllowed
    when (early.fire) {
      assert(PopCount(early.bits.ownerOH) === 1.U)
      assert((early.bits.ownerOH & io.tshrIdle.asUInt) === early.bits.ownerOH)
    }
  }
  val grantEarlyDirRd = io.earlyDirRead.map(_.fire).getOrElse(false.B)
  // Only bindProbe assigns the current allocation's ownerOH to the S2 read.
  // For example, if SNP wins allocation after a REQ probe, an early SNP
  // grant must not make the speculative REQ row valid in S3.
  val bindProbe = io.earlyDirRead.map(_.valid && bindAllowed).getOrElse(false.B)
  val anyGrant = grantReplRd || grantDirWb || grantDirRd || grantEarlyDirRd

  // Always perform the registered S2 access. Discard unowned rows before
  // they can enable the S4 capture, response or any policy/DS consumer.
  val s3_valid = RegNext(s2_valid && (!s2_probe || bindProbe), false.B)
  val s3_isRepl = RegNext(s2_isRepl, false.B)
  val earlyOwner = io.earlyDirRead.map { early =>
    val s2_ownerOH = payloadNext(early.bits.ownerOH)
    oneHotToIndex(s2_ownerOH, nMSHR)
  }
  val s3_tshr = payloadNext(earlyOwner.map { owner =>
    val s2_early = RegNext(issueEarlyDirRd, false.B)
    Mux(s2_early, owner, s2_tshr)
  }.getOrElse(s2_tshr))
  val s3_set = payloadNext(s2_set)
  val s3_tag = payloadNext(s2_tag)
  io.replReadS3.valid := s3_isRepl
  io.replReadS3.bits := s3_tshr

  val s4_valid = RegNext(s3_valid, false.B)
  val s4_isRepl = RegNext(s3_isRepl, false.B)
  val s4_isDirRd = s4_valid && !s4_isRepl
  // Allocation coincides with S2 for a probe. Reuse the same registered
  // one-hot owner and encoder one stage later; replacement always uses s3_tshr.
  val s4_tshr = payloadNext(io.speculativeDirRead.map { _ =>
    val s3_bound = RegNext(bindProbe, false.B)
    Mux(s3_bound, earlyOwner.get, s3_tshr)
  }.getOrElse(s3_tshr))
  val s4_set = payloadNext(s3_set)
  val s4_tag = payloadNext(s3_tag)

  // The engine freezes the hint one cycle before S1. A same-set replacement
  // in S2..S4 or publishing on that freeze edge can supersede it. A held
  // head can outlive this window, so always refresh it from the S3 row.
  val dir_repl_held = RegNext(req.valid && !req.ready, false.B)
  val previousCommit = RegNext(s4_isRepl, false.B)
  val lastSet = payloadNext(s4_set)
  val mayChange = dir_repl_held || (s2_isRepl && s2_set === req.bits.set) ||
                  (s3_isRepl && s3_set === req.bits.set) ||
                  (s4_isRepl && s4_set === req.bits.set) ||
                  (previousCommit && lastSet === req.bits.set)
  val refineS3 = RegNext(RegNext(mayChange, false.B), false.B)
  val initialS3 = payloadNext(payloadNext(req.bits.candidate))
  when (s3_isRepl && !refineS3) {
    assert(initialS3 === io.replReadLateCandidate, "Unaccounted candidate change before S3")
  }
  val replWay = payloadNext(Mux(refineS3, io.replReadLateCandidate, initialS3))

  // ══════════════════════════════════════════════════════════════════
  // DirWb: tag and bitmask partial meta writes at S1
  // ══════════════════════════════════════════════════════════════════
  val wbEntry = Wire(new L2Directory.DirEntry)
  wbEntry.tag  := dirWbTag
  wbEntry.meta := winReq.META

  val wbMetaMask = Wire(new L2Directory.Meta)
  wbMetaMask.state := Fill(2, winReq.META_WEN.state)
  wbMetaMask.dirty := winReq.META_WEN.dirty
  wbMetaMask.alias := Fill(paramCCHI.TagAlias_Width, winReq.META_WEN.alias)
  wbMetaMask.clients.zip(winReq.META_WEN.clients).foreach { case (m, w) => m := w }
  wbMetaMask.prefetch := winReq.META_WEN.prefetch

  val tagWriteValid = initActive || (isDirWb && winReq.TAG_WEN)
  val metaWriteValid = initActive || isDirWb
  val dirWriteEntry = Mux(initActive, initEntry, wbEntry)
  val dirWriteSet = Mux(initActive, initSet, reqSet)
  val dirWbWayMask = balancedOneHotMux(
    winDirWbOH,
    io.toDir.toSeq.map(req => UIntToOH(req.WAY(wayBits - 1, 0), ways))
  )
  val dirWriteWayMask = Mux(initActive, initWayMask, dirWbWayMask)
  val dirWriteMetaMask = Mux(initActive, initMetaMask.asUInt, wbMetaMask.asUInt)

  val tagWriteValidLaunch_s1 = RegNext(tagWriteValid, false.B)
  val metaWriteValidLaunch_s1 = RegNext(metaWriteValid, false.B)
  val tagWriteDataLaunch_s1 = payloadReg(UInt(tagWidth.W))
  tagWriteDataLaunch_s1 := Mux(initActive, initEntry.tag, dirWbTag)
  val metaWriteDataLaunch_s1 = RegInit(0.U.asTypeOf(new L2Directory.Meta))
  metaWriteDataLaunch_s1 := dirWriteEntry.meta
  val dirWriteSetLaunch_s1 = RegInit(0.U(setBits.W))
  dirWriteSetLaunch_s1 := dirWriteSet
  val dirWriteWayMaskLaunch_s1 = RegInit(0.U(ways.W))
  dirWriteWayMaskLaunch_s1 := dirWriteWayMask
  val dirWriteMetaMaskLaunch_s1 = RegInit(0.U(new L2Directory.Meta().getWidth.W))
  dirWriteMetaMaskLaunch_s1 := dirWriteMetaMask

  tagArray.io.w(
    valid   = tagWriteValidLaunch_s1,
    data    = tagWriteDataLaunch_s1,
    setIdx  = dirWriteSetLaunch_s1,
    waymask = dirWriteWayMaskLaunch_s1
  )
  metaArray.io.w(
    valid   = metaWriteValidLaunch_s1,
    data    = metaWriteDataLaunch_s1,
    setIdx  = dirWriteSetLaunch_s1,
    waymask = dirWriteWayMaskLaunch_s1,
    bitmask = dirWriteMetaMaskLaunch_s1
  )

  if (enableDirStateProbe) {
    io.debugStateWrite.get.valid := isDirWb
    io.debugStateWrite.get.set := reqSet
    io.debugStateWrite.get.way := winReq.WAY(wayBits - 1, 0)
    io.debugStateWrite.get.state := winReq.META.state
    io.debugStateWrite.get.dirty := winReq.META.dirty
    io.debugStateWrite.get.client0 := winReq.META.clients(0)
  }

  assert(!(s2_valid && (tagWriteValidLaunch_s1 || metaWriteValidLaunch_s1)))
  if (paramL2.enableSpeculativeDirRead) {
    when (grantProbe) {
      assert((!anyGrant || bindProbe) && io.initialized)
    }
    when (s2_probe) { assert(s2_valid && !s2_isRepl) }
    assert(grantEarlyDirRd === (issueEarlyDirRd || bindProbe))
    when (bindProbe && s2_probe_snp) { assert(idleSlot) }
    when (bindProbe && grantDirWb) {
      assert(!anyDirRd && s2_set =/= reqSet && !issueEarlyDirRd)
    }
    when (RegNext(bindProbe && grantDirWb, false.B)) {
      assert(s3_valid && metaWriteValidLaunch_s1 && s3_set =/= dirWriteSetLaunch_s1)
    }
    when (bindProbe) {
      val addr = io.earlyDirRead.get.bits.paddr
      assert(Cat(s2_tag, s2_set) === (addr >> offsetBits), "Bound a different Directory line")
    }
  }

  // The registered SRAM request is issued in S2 and its raw response arrives in
  // S3. Capture the complete tag/meta row before any hit or result consumer.
  val dirData_s4 = payloadEnable(dirReadData_s2, s3_valid)

  val tagMatch = VecInit(dirData_s4.map(_.tag === s4_tag))
  val validVec = VecInit(dirData_s4.map(_.meta.state =/= L2Directory.MetaState.I))
  val hitVec   = VecInit(tagMatch.zip(validVec).map { case (t, v) => t && v })
  val hit_s4   = hitVec.asUInt.orR
  val hitWay   = PriorityEncoder(hitVec)

  // Forward the single S4 address without dispatching it through all TSHRs.
  // A client may have newer data, so keep those hits on the normal path.
  io.earlyDSRead.foreach { early =>
    val localHit = hitVec.zip(dirData_s4).map { case (hit, entry) =>
      hit && !entry.meta.clients.asUInt.orR
    }.reduce(_ || _)
    // Check unique permission in parallel with the local hit, before
    // dispatching the selected metadata to the individual TSHRs.
    io.earlyDSReadUnique.get := hitVec.zip(dirData_s4).map { case (hit, entry) =>
      hit && L2Directory.MetaState.atLeastU(entry.meta.state)
    }.reduce(_ || _)
    early.valid := s4_isDirRd && localHit
    early.bits.owner := s4_tshr
    early.bits.set := s4_set
    early.bits.way := hitWay
  }
  val blockRefillMask_s2 = Wire(UInt(ways.W))
  blockRefillMask_s2 := VecInit((0 until ways).map { w =>
    VecInit(effectiveLockTable.map(e => e.valid && e.set === s2_set && e.wayOH(w))).asUInt.orR
  }).asUInt
  val freeWayMask_s2 = Wire(UInt(ways.W))
  freeWayMask_s2 := (~blockRefillMask_s2)(ways - 1, 0)
  val freeWayMask_s3 = RegInit(((BigInt(1) << ways) - 1).U(ways.W))
  when(s2_isRepl) {
    freeWayMask_s3 := freeWayMask_s2
  }
  val freeWayMask_s4 = RegInit(((BigInt(1) << ways) - 1).U(ways.W))
  when(s3_isRepl) {
    freeWayMask_s4 := freeWayMask_s3
  }

  val invalidVec = VecInit(dirData_s4.map(_.meta.state === L2Directory.MetaState.I))
  val hasInvalid = invalidVec.asUInt.orR
  val preferredOH = Mux(hasInvalid, L2Common.parallelFirstOne(invalidVec.asUInt)._1,
    UIntToOH(replWay, ways))

  // Compare the S3 address in parallel with lock-table changes. The stored
  // set can change only on refill transfer or a higher-priority hit handoff.
  // Valid and way still come from the live S4 table, including unlocks.
  val pendingMatchS3 = refillPendingSet_s4 === s3_set
  val currentSetMatchS4 = VecInit(lockTable.indices.map { i =>
    val req = io.toDir(i)
    val nextMatch = Mux(req.ReplLock, requestSet(req) === s3_set,
      Mux(refillThisEntryVec(i), pendingMatchS3, lockTable(i).set === s3_set))
    val matched = RegNext(nextMatch)
    when (s4_isRepl && lockTable(i).valid) {
      assert(matched === (lockTable(i).set === s4_set), "Stale S3 lock match")
    }
    lockTable(i).valid && !refillThisEntryVec(i) && matched
  })
  // A new pending refill carries exactly the preceding S4's set, and
  // unlike a stored lock it is valid for only one cycle.
  val pendingSetMatchS4 = RegNext(s3_set === s4_set)
  when (s4_isRepl && refillPending_s4) {
    assert(pendingSetMatchS4 === (refillPendingSet_s4 === s4_set))
  }
  val currentLockMask_s4 = VecInit((0 until ways).map { w =>
    val tableMatch = balancedOr(lockTable.indices.map { i =>
      currentSetMatchS4(i) && lockTable(i).wayOH(w)
    })
    val pendingMatch = refillPending_s4 && pendingSetMatchS4 && refillPendingWayOH_s4(w)
    tableMatch || pendingMatch
  }).asUInt

  def balancedOr(bits: Seq[Bool]): Bool = {
    if (bits.isEmpty) {
      false.B
    } else if (bits.length == 1) {
      bits.head
    } else {
      val mid = bits.length / 2
      balancedOr(bits.take(mid)) || balancedOr(bits.drop(mid))
    }
  }

  // Bypass the pending refill only for its physical table slot. Other entries
  // compare directly, avoiding an effective-entry mux before every comparison.
  val storedConflictVec = VecInit(io.toDir.zipWithIndex.map { case (req, i) =>
    val lockSet = requestSet(req)
    val lockWayOH = req.REPL_LOCK_HELD_OH
    when (req.ReplLockCandidate) {
      assert(lockWayOH === UIntToOH(req.REPL_LOCK_WAY, ways))
    }
    val tableConflict = balancedOr(
      lockTable.zipWithIndex.filter { case (_, j) => j != i }.map {
        case (entry, j) =>
          entry.valid && !refillThisEntryVec(j) &&
          entry.set === lockSet && (entry.wayOH & lockWayOH).orR
      })
    val pendingConflict = refillPending_s4 &&
      !refillPendingOH_s4(i) &&
      refillPendingSet_s4 === lockSet &&
      (refillPendingWayOH_s4 & lockWayOH).orR
    tableConflict || pendingConflict
  })

  val eligibleVec = VecInit(io.toDir.zipWithIndex.map { case (req, i) =>
    req.ReplLockCandidate && !storedConflictVec(i)
  })

  val sameCycleConflictVec = VecInit(io.toDir.zipWithIndex.map { case (req, i) =>
    val lockSet = requestSet(req)
    val lockWay = req.REPL_LOCK_WAY
    if (i == 0) {
      false.B
    } else {
      balancedOr((0 until i).map { j =>
        val earlier = io.toDir(j)
        eligibleVec(j) && requestSet(earlier) === lockSet &&
          earlier.REPL_LOCK_WAY === lockWay
      })
    }
  })

  // Earlier candidates for the same key can be compared independently of
  // the table search. If another slot owns the key, i already conflicts.
  // Otherwise only i itself can disqualify those earlier candidates.
  val replLockConflictVec = VecInit(io.toDir.zipWithIndex.map { case (req, i) =>
    val keySet = requestSet(req)
    val keyWay = req.REPL_LOCK_WAY
    val earlierMatch = balancedOr((0 until i).map { j =>
      val earlier = io.toDir(j)
      earlier.ReplLockCandidate && requestSet(earlier) === keySet && earlier.REPL_LOCK_WAY === keyWay
    })
    val self = effectiveLockTable(i)
    val selfOwns = self.valid && self.set === keySet && self.wayOH(keyWay)
    val conflict = storedConflictVec(i) || (earlierMatch && !selfOwns)
    when (req.ReplLockCandidate) {
      assert(conflict === (storedConflictVec(i) || sameCycleConflictVec(i)), "Hit-lock priority changed")
    }
    conflict
  })

  // A simultaneous ReplLock always wins its way against the engine victim read. Other existing
  // owners keep their earlier reservation and divert a later ReplLock to prefill.
  val rawLockSetMatchS4 = VecInit(io.toDir.map { req =>
    // Match the staged set and the independent way copy only when the
    // live deferred decision requests a reservation (even if diverted).
    when (req.ReplLockCandidate) {
      assert(req.REPL_LOCK_S4_OH === UIntToOH(req.REPL_LOCK_WAY, ways), "Stale S4 hit way")
    }
    val matches = RegNext(req.REPL_LOCK_SET_EARLY === s3_set)
    when (s4_isRepl && req.ReplLockCandidate) {
      assert(matches === (requestSet(req) === s4_set), "Stale simultaneous hit set")
    }
    req.ReplLockCandidate && matches
  })
  val replLockMask_s4 = VecInit((0 until ways).map { w =>
    VecInit(io.toDir.indices.map { i =>
      rawLockSetMatchS4(i) && io.toDir(i).REPL_LOCK_S4_OH(w)
    }).asUInt.orR
  }).asUInt

  // The S2 mask can be stale under a back-to-back refill. Always exclude ways
  // that are locked now, independent of the pipeline-captured free-way mask.
  val victimMask_s4 = freeWayMask_s4 & ~currentLockMask_s4 & ~replLockMask_s4

  // Resolve and forward a one-hot victim directly. Keep the original
  // invalid-first preference and fall back to the first eligible way.
  val preferredFree = preferredOH & victimMask_s4
  val fallbackOH = L2Common.parallelFirstOne(victimMask_s4)._1
  val victimOH = Mux(preferredFree.orR, preferredFree, fallbackOH)
  val victimWay = OHToUInt(victimOH)
  val replRetry = s4_isRepl && !victimMask_s4.orR

  val way_s4   = Mux(s4_isRepl, victimWay, Mux(hit_s4, hitWay, 0.U))
  // The normal hit response must not wait for any part of S4 victim
  // eligibility. Use the one-hot tag comparison directly on this path.
  val hitMeta = Mux1H(hitVec, dirData_s4.map(_.meta))
  val victimEntry = Mux1H(victimOH, dirData_s4)
  val checkedMeta = Mux(s4_isRepl, victimEntry.meta, hitMeta)
  val metaValid = (s4_isDirRd && hit_s4) || (s4_isRepl && !replRetry)

  // An Invalid entry must never carry client presence: (I, clients!=0) means a live client
  // copy orphaned from the directory (inclusion breach). Readers rely on state==I implying
  // no eviction work -- the REQ vPipe skips eviction on an invalid victim.
  when (s4_valid && metaValid) {
    assert(!(checkedMeta.state === L2Directory.MetaState.I && checkedMeta.clients.asUInt.orR),
      "Directory: read response entry is Invalid but carries client presence")
  }

  // One fixed S4 transfer per grant. Only the originating tracker's output
  // can stall; that backpressure must never propagate into the Directory.
  val out = io.replReadResp
  out.valid := s4_isRepl
  out.bits.tracker := s4_tshr
  out.bits.retry := replRetry
  out.bits.wayOH := victimOH
  out.bits.hasInvalid := hasInvalid
  out.bits.trainPsel := !hit_s4
  out.bits.tag := victimEntry.tag
  out.bits.meta := victimEntry.meta.asUInt
  val refillLockAcquire = s4_isRepl && !replRetry
  when (s4_isRepl) {
    assert(out.ready && s4_valid && !io.tshrIdle(s4_tshr))
    assert(!io.toDir(s4_tshr).ReplLock, "Concurrent incompatible acquisition by one owner")
    assert(Mux(replRetry, !out.bits.wayOH.orR, PopCount(out.bits.wayOH) === 1.U && victimMask_s4(victimWay)))
  }
  refillPending_s4 := refillLockAcquire
  when (refillLockAcquire) {
    assert(!effectiveLockTable(s4_tshr).valid,
      "Directory: TSHR took a second refill lock while one is still held")
    assert(!VecInit(effectiveLockTable.map(e => e.valid && e.set === s4_set && e.wayOH(way_s4))).asUInt.orR,
      "Directory: double refill lock on (set,way)")
    refillPendingOH_s4 := UIntToOH(s4_tshr, nMSHR)
    refillPendingSet_s4 := s4_set
    refillPendingWay_s4 := victimWay
    refillPendingWayOH_s4 := out.bits.wayOH
  }
  val lastResult = RegNext(out.bits)
  when (RegNext(out.fire, false.B)) {
    val lock = effectiveLockTable(lastResult.tracker)
    assert(refillPending_s4 === !lastResult.retry)
    when (!lastResult.retry) {
      assert(lock.valid && !lock.hitHold && lock.set === lastSet && lock.wayOH === lastResult.wayOH,
        "Success did not reserve the reported victim")
    }
  }

  val dirWbUnlock = grantDirWb && Mux1H(winDirWbOH, dirWbUnlockVec)
  // Release at the owner's fill-commit DirWb grant: ownership is structural
  // per TSHR and exact set/way. A non-owner or meta-only write never releases.
  val dirWbHitLockOwnerVec = VecInit(io.toDir.zipWithIndex.map { case (req, i) =>
    val lock = effectiveLockTable(i)
    lock.valid && lock.hitHold && lock.set === requestSet(req) &&
      (lock.wayOH & UIntToOH(req.REPL_LOCK_WAY, ways)).orR
  })
  val dirWbHitLockReleaseVec = VecInit(io.toDir.zipWithIndex.map { case (req, i) =>
    req.REPL_LOCK_RELEASE && dirWbHitLockOwnerVec(i)
  })
  val dirWbHitLockRelease = grantDirWb && Mux1H(winDirWbOH, dirWbHitLockReleaseVec)

  // Export ownership by lane, including the pending refill bypass. A release
  // is a scan hint only: the queue always resamples actual occupancy, even
  // on a same-slot handoff or a suppressed unlock during fault injection.
  io.retryLocked := VecInit(effectiveLockTable.map(_.valid)).asUInt
  // Capture the late per-lane release indications separately from the
  // winner and lock qualification. W0 combines snapshots from the same
  // edge; the real lock handoff below never depends on this notification.
  val retry_release_req = payloadNext(VecInit(io.toDir.map(_.REPL_LOCK_RELEASE)).asUInt)
  val retry_release_owner = payloadNext(winDirWbOH & dirWbHitLockOwnerVec.asUInt)
  val retry_release_grant = RegNext(grantDirWb, false.B)
  val retry_release_unlock = RegNext(dirWbUnlock, false.B)
  io.retryRelease.valid := retry_release_unlock ||
    (retry_release_grant && (retry_release_owner & retry_release_req).orR)
  io.retryRelease.bits := payloadNext(reqSet)
  for (i <- 0 until nMSHR) {
    when (effectiveLockTable(i).valid) {
      assert(effectiveLockTable(i).set === requestSet(io.toDir(i)), "Retry lock owner changed set")
    }
  }

  when (grantDirWb && winReq.REPL_LOCK_RELEASE) {
    assert(dirWbHitLockRelease, "Directory: ReplLock release without matching hit-hold ownership")
    assert(winReq.WAY === winReq.REPL_LOCK_WAY, "Directory: ReplLock release way mismatch")
    when (winReq.TAG_WEN) {
      assert(dirWbUnlock, "Directory: ReplLock release without final tag commit")
    }
  }

  io.toDir.zipWithIndex.foreach { case (req, i) =>
    val lockSet = requestSet(req)
    val lockWay = req.REPL_LOCK_WAY
    val selfCompatible = !effectiveLockTable(i).valid ||
                         !effectiveLockTable(i).hitHold &&
                         effectiveLockTable(i).set === lockSet &&
                         (effectiveLockTable(i).wayOH & UIntToOH(lockWay, ways)).orR

    when (req.ReplLock) {
      assert(!replLockConflictVec(i), "Directory: ReplLock conflict was not diverted to prefill")
      assert(selfCompatible, "Directory: ReplLock overwrote incompatible TSHR ownership")
      assert(req.ReplLockCandidate, "Hit reservation without a candidate")
    }
  }

  lockTableRows.zipWithIndex.foreach { case (lock, i) =>
    val refillThisEntry = refillThisEntryVec(i)
    val wbUnlockThisEntry = grantDirWb && winDirWbOH(i) &&
      dirWbUnlockVec(i) && !effectiveLockTable(i).hitHold
    val hitReleaseThisEntry = grantDirWb && winDirWbOH(i) &&
      dirWbHitLockReleaseVec(i)

    when(refillThisEntry) {
      lock.valid := true.B
      lock.set := refillPendingSet_s4
      lock.way := refillPendingWay_s4
      lock.wayOH := refillPendingWayOH_s4
      lock.hitHold := false.B
    }

    when ((wbUnlockThisEntry || hitReleaseThisEntry) &&
          blockRefillFaultMode =/= L2DirectoryBlockRefillFaultMode.NeverUnlock.U) {
      lock.valid := false.B
    }
    // A same-slot hit handoff wins over retirement of the older refill.
    when(io.toDir(i).ReplLock) {
      lock.valid := true.B
      lock.set := requestSet(io.toDir(i))
      lock.way := io.toDir(i).REPL_LOCK_WAY
      lock.wayOH := UIntToOH(io.toDir(i).REPL_LOCK_WAY, ways)
      lock.hitHold := true.B
    }
  }

  effectiveLockTable.zipWithIndex.foreach { case (e, i) =>
    assert(!(e.valid && io.tshrIdle(i)),
      s"Directory: blockRefill leaked after owner MSHR retired at TSHR $i")
  }

  for ((o, i) <- io.fromDir.zipWithIndex) {
    o.TSHRID := i.U
    o.META := 0.U.asTypeOf(new L2Directory.MetaReadResult)
    o.DirRdArbComp := grantDirRd && winDirRdOH(i)
    o.DirRdResp := s4_isDirRd && s4_tshr === i.U
    o.DirWbArbComp := grantDirWb && winDirWbOH(i)
    o.ReplLockConflict := replLockConflictVec(i)
    val port = io.toDir(i)
    assert(PopCount(Seq(port.DirRd, port.DirWb)) <= 1.U,
      s"Directory: TSHR $i asserts multiple op types")
    when (port.DirRd || port.DirWb) { assert(port.TSHRID === i.U) }
  }
  when (s4_isDirRd && hit_s4) {
    val o = io.fromDir(s4_tshr)
    o.META.state := hitMeta.state
    o.META.dirty := hitMeta.dirty
    o.META.clients := hitMeta.clients
    o.META.alias := hitMeta.alias
    o.META.prefetch := hitMeta.prefetch
    o.META.way := hitWay
    o.META.hit := true.B
  }
  assert(PopCount(Seq(grantReplRd, grantDirWb, grantDirRd, issueEarlyDirRd, grantProbe)) <= 1.U,
    "Directory: multiple physical commands in one cycle")
  when(initActive) {
    assert(!anyGrant,
      "Directory: functional traffic must not be arbitrated while directory init is in progress")
  }
  when(s4_valid && s4_isDirRd) {
    assert(PopCount(hitVec) <= 1.U,
      "Directory: multiple ways hit (tag uniqueness)")
  }

  // ══════════════════════════════════════════════════════════════════
  // Perf
  // ══════════════════════════════════════════════════════════════════
  XSPerfAccumulate("grant_dirRd",   grantDirRd || grantEarlyDirRd)
  if (paramL2.enableEarlyDirRead) XSPerfAccumulate("grant_earlyDirRd", grantEarlyDirRd)
  if (paramL2.enableSpeculativeDirRead) {
    XSPerfAccumulate("dir_probe", grantProbe)
    XSPerfAccumulate("dir_probe_bound", bindProbe)
    XSPerfAccumulate("dir_probe_bound_with_write", bindProbe && grantDirWb)
    XSPerfAccumulate("dir_probe_discarded", s2_probe && !bindProbe)
    if (paramL2.speculativeSnpDirRead) {
      XSPerfAccumulate("dir_snp_probe", s2_probe && s2_probe_snp)
      XSPerfAccumulate("dir_snp_probe_bound", bindProbe && s2_probe_snp)
    }
  }
  XSPerfAccumulate("grant_replRd",  grantReplRd)
  XSPerfAccumulate("grant_dirWb",   grantDirWb)
  XSPerfAccumulate("victim_retry", replRetry)
  XSPerfAccumulate("dirRd_wait", PopCount(dirRdVec) - grantDirRd)
  XSPerfAccumulate("dirWb_wait", PopCount(dirWbVec) - grantDirWb)
  for (w <- 0 until ways) {
    XSPerfAccumulate(s"victim_way_$w", refillLockAcquire && victimWay === w.U)
  }
  XSPerfAccumulate("blockRefill_locked", PopCount(effectiveLockTable.map(_.valid)))
  XSPerfAccumulate("dirRd_hit",     s4_valid && s4_isDirRd && hit_s4)
  XSPerfAccumulate("dirRd_miss",    s4_valid && s4_isDirRd && !hit_s4)
  XSPerfAccumulate("dir_init_active", initActive)
}
