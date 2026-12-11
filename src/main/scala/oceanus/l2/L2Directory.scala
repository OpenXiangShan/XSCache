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
case object L2DirectoryTwoEntryPipelineKey extends Field[Boolean](true)
case object L2DirectoryRelQueueDepthKey extends Field[Int](0)
case object L2DirectoryEarlyRelQueueReleaseKey extends Field[Boolean](false)
case object L2DirectoryDirRelThrottleLimitKey extends Field[Int](0)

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
  // commit lands. A TSHR holds at most one outstanding lock by construction
  // (repl_reset = rxreq_fire: the replace FSM resets only when a new request
  // enters the TSHR, after the previous refill committed).
  // hitHold marks a reservation transferred from that refill, or created by an
  // unsatisfied initial-hit ReadUnique, MakeUnique, or StashUnique, until its
  // final allocating DirWb commits.
  class RefillLockEntry(implicit val p: Parameters) extends Bundle with HasL2Params {
    val valid = Bool()
    val set = UInt(setBits.W)
    val way = UInt(wayBits.W)
    val wayOH = UInt(paramL2.ways.W)
    val camIndex = UInt(log2Ceil(paramL2.mshrSize).W)
    val camOH = UInt(paramL2.mshrSize.W)
    val hitHold = Bool()
    // Preserves older refill ownership across a same-slot hit-hold handoff.
    val refillOwned = Bool()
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

  class ReplReadResult(implicit override val p: Parameters) extends Bundle with HasL2Params {
    val paddr = UInt(paramL2.physicalAddrWidth.W) // victim PA; valid when meta.state =/= I
    val way = UInt(wayBits.W)
    val meta = new L2Directory.Meta
  }

  // A valid entry represents one active set and caches its complete replacement
  // row. RRIP entries hold two RRPV bits per way; full-SRAM mode also holds one
  // origin bit per way. Refill ownership is derived from the per-TSHR lock table.
  class ReplCAMEntry(val replBits: Int, val includeOrigin: Boolean)(implicit val p: Parameters)
      extends Bundle with HasL2Params {
    val valid = Bool()
    val set = UInt(setBits.W)
    val repl = UInt(replBits.W)
    val origin = if (includeOrigin) Some(UInt(paramL2.ways.W)) else None
  }

  class DebugReplCAMEntry(val replBits: Int, val includeOrigin: Boolean)(implicit val p: Parameters)
      extends Bundle with HasL2Params {
    val valid = Bool()
    val set = UInt(setBits.W)
    val repl = UInt(replBits.W)
    val origin = if (includeOrigin) Some(UInt(paramL2.ways.W)) else None
    val ownerCount = UInt(log2Ceil(paramL2.ways + 1).W)
  }

  class DirRelQueueEntry(val queueDepth: Int)(implicit val p: Parameters) extends Bundle with HasL2Params {
    val state = UInt(2.W)
    val age = UInt(log2Ceil(queueDepth + 1).W)
    val tshr = UInt(mshrIndexWidth.W)
    val set = UInt(setBits.W)
    val way = UInt(wayBits.W)
    val localValid = Bool()
    val prefetch = Bool()
    val camHit = Bool()
    val camIndex = UInt(log2Ceil(paramL2.mshrSize).W)
  }

  class PathToDirectoryUOPs extends Bundle {
    val DirRd = Bool()
    val DirWb = Bool()
    val ReplRd = Bool()
    val DirRel = Bool() // DRRIP release-type update, issued at EVT vPipe acceptance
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
    val RRIP_UPDATE = Bool()
    val RRIP_ACCESS_PREFETCH = Bool()
    val RRIP_REFILL_PREFETCH = Bool()
    val RRIP_LOCAL_VALID = Bool() // DirRel: use META.prefetch from the latest TSHR-local copy
    val REPL_LOCK_WAY = UInt(wayBits.W)
    val REPL_LOCK_RELEASE = Bool()
    val REPL_INVALID_ONLY = Bool() // Stash admission must not evict a valid line.
  }

  class PathFromDirectoryUOPs extends Bundle {
    val DirRdArbComp = Bool()
    val DirRdResp = Bool()
    val DirWbArbComp = Bool()
    val ReplRdArbComp = Bool()
    val ReplRdResp = Bool()
    val ReplRdRetryAck = Bool()
    val DirRelArbComp = Bool()
    val ReplLockConflict = Bool()
  }

  class PathFromDirectory(implicit val p: Parameters) extends PathFromDirectoryUOPs with HasL2Params {
    val TSHRID = UInt(mshrIndexWidth.W)
    val META = new L2Directory.MetaReadResult // only applicable for DirRd
    val REPL = new L2Directory.ReplReadResult // only applicable for ReplRd
  }

  // Directory entry assembled from the split tag and meta arrays
  class DirEntry(implicit val p: Parameters) extends Bundle with HasL2Params {
    val tag = UInt(tagWidth.W)
    val meta = new L2Directory.Meta
  }
}

// ══════════════════════════════════════════════════════════════════════
// Tree-PLRU for 4-way (3 bits/set)
// ══════════════════════════════════════════════════════════════════════

object PLRU4 {
  val nBits = 3
  def getReplaceWay(state: UInt): UInt = {
    val way = WireDefault(0.U(2.W))
    when(state(0) === 0.U) { way := Mux(state(1) === 0.U, 0.U, 1.U) }
      .otherwise           { way := Mux(state(2) === 0.U, 2.U, 3.U) }
    way
  }
  def getNextState(state: UInt, touchWay: UInt): UInt = {
    val next = Wire(Vec(nBits, Bool()))
    next := state.asTypeOf(Vec(nBits, Bool()))
    val inLeft = touchWay(1) === 0.U
    val first  = touchWay(0) === 0.U
    next(0) := Mux(inLeft, true.B, false.B)
    when(inLeft) { next(1) := Mux(first, true.B, false.B) }
      .otherwise { next(2) := Mux(first, true.B, false.B) }
    next.asUInt
  }
}

// ══════════════════════════════════════════════════════════════════════
// Directory (with integrated arbiter)
// ══════════════════════════════════════════════════════════════════════
//
// Each TSHR connects one-to-one: io.toDir(i) / io.fromDir(i).
// The normal group retains ReplRd > DirRd > DirWb with starvation protection
// and round-robin within a group. DirRel class priority is configurable:
// dirrel-high, round-robin, or dirrel-low; high/RR hold the R/W turn.
// Normal winners enter a 4-stage pipeline: S1 decode and request registration,
// S2 SRAM request, S3 response arrival/capture, and S4 hit/way/result/update using
// the registered response. RRIP SRAM mode caches active sets in a TSHR-sized CAM;
// zero-owner entries write back in exclusive Directory slots.
//
// ArbComp: DirRd/ReplRd/DirWb completion is asserted at the grant cycle.
// Responses are driven at S4 and routed one-to-one to fromDir(s4_tshr).
// DirRel normally completes at W; the optional queue early-release mode instead
// acknowledges proxy insertion while retaining the later actual W update.
//
// replStall protects the FF S4-write/S1-read window for both ReplRd and DirRd.
// SRAM mode uses CAM-entry initialization, direct-backing, and CAM-commit
// interlocks instead where possible.

class Directory(implicit val p: Parameters) extends Module with HasL2Params {
  val MAX_AGE = 15.U(4.W)
  val idxW    = log2Ceil(nMSHR)
  val useRRIP = Seq("drrip", "srrip", "brrip").contains(paramL2.replacement)
  val useDRRIP = paramL2.replacement == "drrip"
  val useRRIPRelease = enableRRIPReleaseUpdate
  val rrip = if (useRRIP) Some(oceanus.l2.ReplacementPolicy.fromString(paramL2.replacement, paramL2.ways)) else None
  // RRIP uses 2 bits/way; PLRU uses the low 3 of the existing register width.
  val replBits = if (useRRIP) rrip.get.nBits else 2 * paramL2.ways
  private val enableDirStateProbe = p(L2SliceDirStateProbeEnableKey)
  private val enableDirPlruProbe = p(L2SliceDirPlruProbeEnableKey)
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
    val toDir   = Input(Vec(nMSHR, new L2Directory.PathToDirectory))
    val fromDir = Output(Vec(nMSHR, new L2Directory.PathFromDirectory))
    val tshrIdle = Input(Vec(nMSHR, Bool()))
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
    val debugRrip = if (enableDirPlruProbe) {
      Some(Output(new Bundle {
        val valid = Bool()
        val set = UInt(setBits.W)
        val state = UInt(replBits.W)
        val s4Valid = Bool()
        val s4Tshr = UInt(mshrIndexWidth.W)
        val s4IsDirRd = Bool()
        val s4IsRepl = Bool()
        val wayS4 = UInt(wayBits.W)
        val s4Rrip = UInt(replBits.W)
        val currentSetRrip = UInt(replBits.W)
      }))
    } else {
      None
    }
    val debugReplCAM = if (enableDirPlruProbe) {
      Some(Output(Vec(nMSHR, new L2Directory.DebugReplCAMEntry(replBits, true))))
    } else {
      None
    }
    val debugRetry = if (enableDirPlruProbe) {
      Some(Output(new Bundle {
        val replStall = Bool()
        val s2Valid = Bool()
        val s2Tshr = UInt(log2Ceil(paramL2.mshrSize).W)
        val s2IsDirRd = Bool()
        val s2IsRepl = Bool()
        val s2Set = UInt(setBits.W)
        val s4Valid = Bool()
        val s4Tshr = UInt(log2Ceil(paramL2.mshrSize).W)
        val s4IsDirRd = Bool()
        val s4IsRepl = Bool()
        val s4Set = UInt(setBits.W)
        val hasInvalid = Bool()
        val invalidWay = UInt(wayBits.W)
        val hitWay = UInt(wayBits.W)
        val replWay = UInt(wayBits.W)
        val chosenWay = UInt(wayBits.W)
        val victimWay = UInt(wayBits.W)
        val blockRefillMaskS2 = UInt(paramL2.ways.W)
        val freeWayMaskS4 = UInt(paramL2.ways.W)
        val dirWbDone = Bool()
        val dirWbDoneSet = UInt(setBits.W)
        val dirWbDoneWay = UInt(wayBits.W)
        val blockRefillLocked = Vec(paramL2.sets, UInt(paramL2.ways.W))
        val ageWb = UInt(4.W)
        val ageRd = UInt(4.W)
        val rrReplRd = UInt(log2Ceil(paramL2.mshrSize).W)
        val rrDirWb = UInt(log2Ceil(paramL2.mshrSize).W)
        val rrDirRd = UInt(log2Ceil(paramL2.mshrSize).W)
        val replRegs = Vec(paramL2.sets, UInt(replBits.W))
        val originRegs = Vec(paramL2.sets, UInt(paramL2.ways.W))
        val psel = UInt(10.W)
        val dirRelScheduling = new Bundle {
          val grant = Bool()
          val active = Bool()
          val commit = Bool()
          val wait_cycles = Bool()
          val retry = Bool()
          val block_normal = Bool()
          val block_pipeline = Bool()
          val block_conflict = Bool()
          val block_cam_commit = Bool()
          val block_backing = Bool()
          val normal_block = Bool()
          val dir_rd_block = Bool()
          val dir_wb_block = Bool()
          val repl_rd_block = Bool()
          val normal_block_winning = Bool()
          val dir_rd_block_winning = Bool()
          val dir_wb_block_winning = Bool()
          val repl_rd_block_winning = Bool()
          val normal_block_inflight = Bool()
          val dir_rd_block_inflight = Bool()
          val dir_wb_block_inflight = Bool()
          val repl_rd_block_inflight = Bool()
          val initialized = Bool()
          val commit_set = UInt(setBits.W)
          val commit_way = UInt(wayBits.W)
          val commit_tshr = UInt(mshrIndexWidth.W)
          val commit_local_valid = Bool()
          val commit_prefetch = Bool()
          val commit_base = UInt(replBits.W)
          val commit_origin_base = UInt(paramL2.ways.W)
          val commit_next_state = UInt(replBits.W)
          val commit_next_origin = UInt(paramL2.ways.W)
          val commit_cam_hit = Bool()
          val repl_write_valid = Bool()
          val repl_write_row = UInt(replBits.W)
          val repl_write_set = UInt(setBits.W)
          val repl_write_mask = UInt(paramL2.ways.W)
          val origin_write_valid = Bool()
          val origin_write_row = UInt(paramL2.ways.W)
          val origin_write_set = UInt(setBits.W)
          val origin_write_mask = UInt(paramL2.ways.W)
          val tag_write_valid = Bool()
          val meta_write_valid = Bool()
          val meta_write_mask = UInt(new L2Directory.MetaWriteMask().getWidth.W)
          val origin_launch = Bool()
          val origin_response = Bool()
          val origin_issued = Bool()
          val origin_hold_valid = Bool()
          val grant_tshr = UInt(mshrIndexWidth.W)
          val grant_set = UInt(setBits.W)
          val grant_second = Bool()
          val queue_valid = UInt(2.W)
          val queue_origin_issued = UInt(2.W)
          val queue_origin_hold_valid = UInt(2.W)
          val second_retry = Bool()
          val origin_second_launch = Bool()
          val origin_second_response = Bool()
          val normal_grant = Bool()
          val normal_grant_tshr = UInt(mshrIndexWidth.W)
          val normal_grant_repl = Bool()
          val normal_grant_dir_rd = Bool()
          val normal_grant_dir_wb = Bool()
          val meta_write_prefetch = Bool()
          val head_retry = Bool()
          val relq_enqueue = Bool()
          val relq_enqueue_tshr = UInt(mshrIndexWidth.W)
          val relq_full = Bool()
          val relq_full_stall = Bool()
          val relq_enqueue_limited = Bool()
          val relq_w_block = Bool()
          val relq_occupancy = UInt(4.W)
          val relq_states = UInt(16.W)
          val relq_ages = UInt(32.W)
          val relq_early_mode = Bool()
          val relq_early_ack = Bool()
          val relq_duplicate_stall = Bool()
          val relq_normal_set_block = Bool()
        }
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
  private val replCAMResetGroupCount = (nMSHR + 7) / 8
  private val replCAMReset = Seq.tabulate(replCAMResetGroupCount) { group =>
    val first = group * 8
    val end = math.min(first + 8, paramL2.mshrSize)
    resetTree.branch(
      s"directory_replcam_group_${group}_reset",
      resetBranchDepth,
      (first until end).flatMap(i => Seq(s"replCAM_$i", s"replCAMOwnerMaskVec_$i"))
    )
  }
  private val replPipeReset = resetTree.branch(
    "directory_replpipe_ab_reset",
    resetBranchDepth,
    Seq("replPipeAValid", "replPipeAOH", "replPipeBValid", "replPipeBOH",
      "replPipeBSet", "replPipeBCAMHit", "replPipeBCAMIndex")
  )
  private val lockTableReset = Seq.tabulate(replCAMResetGroupCount) { group =>
    val first = group * 8
    val end = math.min(first + 8, paramL2.mshrSize)
    resetTree.branch(
      s"directory_locktable_group_${group}_reset",
      resetBranchDepth,
      (first until end).map(i => s"lockTable_$i")
    )
  }
  private val refillPendingCAMOHReset = resetTree.branch(
    "directory_refill_pending_camoh_reset",
    resetBranchDepth,
    Seq("refillPendingCAMOH_s4")
  )

  private def resetDomain(input: Reset): Reset = {
    if (paramL2.bypassResetGen) input.asBool else input.asAsyncReset
  }

  val sets = paramL2.sets
  val ways = paramL2.ways
  require(paramL2.replacement == "plru" || useRRIP,
    s"Directory: unknown replacement policy '${paramL2.replacement}'")
  require(isPow2(ways) && ways >= 2,
    s"Directory: ways must be a power of two >= 2, got $ways")
  require(useRRIP || ways == 4,
    "Directory: PLRU policy is hardwired for 4 ways (use an RRIP policy for other way counts)")
  require(!useDRRIP || setBits >= 2,
    "Directory: DRRIP set dueling requires at least 4 sets")

  // ── Split tag/meta SRAMs + replacement state ────────────────────────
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
  val useRRIPSram = useRRIP && paramL2.drripUseSRAM
  val useOriginSram = useRRIPSram && paramL2.originUseSRAM
  val twoEntryDirRel = p(L2DirectoryTwoEntryPipelineKey) && useOriginSram && !paramL2.dirRelSingleCycle
  val dirRelQueueDepth = p(L2DirectoryRelQueueDepthKey)
  require(Seq(0, 4, 8).contains(dirRelQueueDepth),
    s"Directory: DirRel queue depth must be 0, 4, or 8, got $dirRelQueueDepth")
  require(dirRelQueueDepth == 0 || (useRRIPRelease && useOriginSram && !paramL2.dirRelSingleCycle),
    "Directory: DirRel queue requires full-SRAM two-cycle release update mode")
  val useDirRelQueue = dirRelQueueDepth > 0
  val earlyDirRelQueueRelease = p(L2DirectoryEarlyRelQueueReleaseKey) && useDirRelQueue
  val replFF = if (!useRRIPSram) {
    Some(RegInit(VecInit(Seq.fill(sets)(0.U(replBits.W)))))
  } else {
    None
  }
  val originFF = if (!useOriginSram) {
    Some(RegInit(VecInit(Seq.fill(sets)(0.U(ways.W)))))
  } else {
    None
  }
  val replSRAM = if (useRRIPSram) {
    Some(Module(new SRAMTemplate(
      gen = UInt(2.W), set = sets, way = ways, singlePort = true,
      shouldReset = true,
      hasMbist = paramL2.hasMbist, hasSramCtl = paramL2.hasSramCtl,
      suffix = Some("l2_repl")
    )))
  } else {
    None
  }
  val originSRAM = if (useOriginSram) {
    Some(Module(new SRAMTemplate(
      gen = Bool(), set = sets, way = ways, singlePort = true,
      shouldReset = true,
      hasMbist = paramL2.hasMbist, hasSramCtl = paramL2.hasSramCtl,
      suffix = Some("l2_orgb")
    )))
  } else {
    None
  }

  // CoupledL2 clears both replacement arrays after reset. These set-counted
  // sweeps run in lockstep with initActive below, which uses the same depth and
  // masks every request class until tag/meta and replacement initialization end.

  // RRIP storage has three backends:
  // - !useRRIPSram: replFF and originFF hold all rows; no CAM is instantiated.
  // - useRRIPSram && !useOriginSram: replSRAM holds RRPV rows and the CAM caches
  //   active RRPV rows, while originFF is accessed directly. CAM entries have no
  //   origin field in this mixed backend. originUseSRAM is ignored without RRIP
  //   SRAM, so the full-FF backend is independent of that parameter.
  // - useRRIPSram && useOriginSram: replSRAM and originSRAM back CAM entries
  //   containing both complete rows.
  // PLRU uses replFF and bypasses the CAM, replacement SRAM, and origin updates.
  //
  // CAM entry lifetime (the control sites below give the hazard details):
  // 1. A ReplRd CAM miss allocates a valid set entry in S1 and reads the backing
  //    rows. The entry cannot write back before its allocating S4 has resolved.
  // 2. Same-set hits reuse the entry. An older S4 update forwards directly into
  //    S3 and S2; a same-set ReplRd instead waits while the allocation's refill
  //    lock is not yet visible. There is no extra stall for forwarding.
  // 3. Successful S4 operations modify the CAM row when resident, or use masked
  //    backing writes otherwise. An allocating ReplRd retry invalidates its entry.
  // 4. A successful refill-lock acquisition sets per-TSHR refill ownership.
  //    DirRd hit updates and DirRel never acquire ownership.
  // 5. A matching fill-commit DirWb retires refill ownership and releases its
  //    lock at grant. A non-final owner leaves the entry valid and shared.
  // 6. A final owner is grantable only when its complete commit is safe. That
  //    grant writes RRPV plus origin when present, retires the last owner, and
  //    invalidates the entry at one edge, with no post-grant drain.
  // 7. An unrelated zero-owner entry may also write back and invalidate in an
  //    eligible DirWb window. CAM-full is an assertion on new-set allocation,
  //    not a backpressure mechanism; capacity must be bounded by the TSHRs.
  val replCAMRows = if (useRRIPSram) {
    Some((0 until nMSHR).map { row =>
      withReset(resetDomain(replCAMReset(row / 8))) {
        RegInit(0.U.asTypeOf(new L2Directory.ReplCAMEntry(replBits, useOriginSram)))
          .suggestName(s"replCAM_$row")
      }
    })
  } else {
    None
  }
  val replCAM = replCAMRows.map(rows => VecInit(rows))
  val replCAMValidBits = if (useRRIPSram) VecInit(replCAM.get.map(_.valid)).asUInt else 0.U(nMSHR.W)
  def replCAMMatch(set: UInt): UInt = {
    if (useRRIPSram) {
      VecInit((0 until nMSHR).map(i => replCAM.get(i).valid && replCAM.get(i).set === set)).asUInt
    } else {
      0.U(nMSHR.W)
    }
  }
  val replCAMFull = if (useRRIPSram) replCAMValidBits.andR else false.B
  val replCAMFreeIndex = if (useRRIPSram) {
    PriorityEncoder((~replCAMValidBits)(nMSHR - 1, 0))
  } else {
    0.U(idxW.W)
  }
  val replCAMCommitFire = WireDefault(false.B)
  val directBackingWen = WireDefault(false.B)
  val directBackingCapture = WireDefault(false.B)
  val readWriteHazard = WireDefault(false.B)
  val writePending_s4 = RegInit(false.B)
  val writePendingSet_s4 = RegInit(0.U(setBits.W))
  val writePendingData_s4 = RegInit(0.U(replBits.W))
  val writePendingOrigin_s4 = RegInit(0.U(ways.W))
  val writePendingMask_s4 = RegInit(0.U(ways.W))
  val readLaunchValid_s1 = RegInit(false.B)
  val readLaunchIsRepl_s1 = RegInit(false.B)
  val readLaunchIsDirRd_s1 = RegInit(false.B)
  val readLaunchSet_s1 = payloadReg(UInt(setBits.W))
  val readLaunchReplCAMHit_s1 = Wire(Bool())
  val readLaunchReplCAMUse_s1 = Wire(Bool())
  val readLaunchReplCAMAlloc_s1 = Wire(Bool())
  val readLaunchReplCAMIndex_s1 = Wire(UInt(idxW.W))
  val readLaunchReplCAMHitLane_s1 = RegInit(false.B)
  val readLaunchDirCAMHitLane_s1 = RegInit(false.B)
  val readLaunchReplCAMUseLane_s1 = RegInit(false.B)
  val readLaunchDirCAMUseLane_s1 = RegInit(false.B)
  val readLaunchReplCAMAllocLane_s1 = RegInit(false.B)
  val readLaunchReplCAMIndexLane_s1 = payloadReg(UInt(idxW.W))
  val readLaunchDirCAMIndexLane_s1 = payloadReg(UInt(idxW.W))
  val readLaunchReplCAMReplLane_s1 = payloadReg(UInt(replBits.W))
  val readLaunchDirCAMReplLane_s1 = payloadReg(UInt(replBits.W))
  val readLaunchReplCAMOriginLane_s1 = payloadReg(UInt(ways.W))
  val readLaunchDirCAMOriginLane_s1 = payloadReg(UInt(ways.W))
  val readLaunchReplNeedReplSRAM_s1 = RegInit(false.B)
  val readLaunchDirNeedReplSRAM_s1 = RegInit(false.B)
  val originReadValidLaunch_s1 = RegInit(false.B)
  val originReadResponseValid_s1 = RegInit(false.B)
  val writeLaunchPending = WireDefault(false.B)
  val s2_valid = WireDefault(false.B)
  val s2_replCAMAlloc = WireDefault(false.B)
  val s2_set = Wire(UInt(setBits.W))
  val s3_valid = WireDefault(false.B)
  val s3_replCAMAlloc = WireDefault(false.B)
  val s3_set = Wire(UInt(setBits.W))
  val s4_valid = WireDefault(false.B)
  val s4_replCAMAlloc = WireDefault(false.B)
  val s4_set = Wire(UInt(setBits.W))

  val initActive = RegInit(true.B)
  val relActive = RegInit(false.B)
  val relSet = Reg(UInt(setBits.W))
  val relWay = Reg(UInt(wayBits.W))
  val relTshr = Reg(UInt(mshrIndexWidth.W))
  val relLocalValid = Reg(Bool())
  val relPrefetch = Reg(Bool())
  val relReplCAMHit = Reg(Bool())
  val relCAMIndex = Reg(UInt(idxW.W))
  val relOriginReadIssued = if (useOriginSram) Some(RegInit(false.B)) else None
  val relOriginHold = if (useOriginSram) Some(Reg(UInt(ways.W))) else None
  val relOriginHoldValid = if (useOriginSram) Some(RegInit(false.B)) else None
  val rel2Valid = if (twoEntryDirRel) Some(RegInit(false.B)) else None
  val rel2Set = if (twoEntryDirRel) Some(Reg(UInt(setBits.W))) else None
  val rel2Way = if (twoEntryDirRel) Some(Reg(UInt(wayBits.W))) else None
  val rel2Tshr = if (twoEntryDirRel) Some(Reg(UInt(mshrIndexWidth.W))) else None
  val rel2LocalValid = if (twoEntryDirRel) Some(Reg(Bool())) else None
  val rel2Prefetch = if (twoEntryDirRel) Some(Reg(Bool())) else None
  val rel2ReplCAMHit = if (twoEntryDirRel) Some(Reg(Bool())) else None
  val rel2CAMIndex = if (twoEntryDirRel) Some(Reg(UInt(idxW.W))) else None
  val rel2OriginReadIssued = if (twoEntryDirRel) Some(RegInit(false.B)) else None
  val rel2OriginHold = if (twoEntryDirRel) Some(Reg(UInt(ways.W))) else None
  val rel2OriginHoldValid = if (twoEntryDirRel) Some(RegInit(false.B)) else None
  val rel2Active = if (twoEntryDirRel) rel2Valid.get else false.B
  val relAnyActive = relActive || rel2Active

  val relQEmpty = 0.U(2.W)
  val relQWaitingState = 1.U(2.W)
  val relQHeadState = 2.U(2.W)
  val relQSecondState = 3.U(2.W)
  val relQ = if (useDirRelQueue) {
    Some(RegInit(VecInit(Seq.fill(dirRelQueueDepth)(0.U.asTypeOf(
      new L2Directory.DirRelQueueEntry(dirRelQueueDepth))))))
  } else {
    None
  }
  val relQAllocated = if (useDirRelQueue) {
    VecInit(relQ.get.map(_.state =/= relQEmpty)).asUInt
  } else {
    0.U(1.W)
  }
  val relQFree = if (useDirRelQueue) {
    VecInit(relQ.get.map(_.state === relQEmpty)).asUInt
  } else {
    0.U(1.W)
  }
  val relQWaiting = if (useDirRelQueue) {
    VecInit(relQ.get.map(_.state === relQWaitingState)).asUInt
  } else {
    0.U(1.W)
  }
  val relQSelectOH = if (useDirRelQueue) {
    val oldestAge = Mux(relActive, 1.U, 0.U)
    VecInit(relQ.get.map(entry => entry.state === relQWaitingState && entry.age === oldestAge)).asUInt
  } else {
    0.U(1.W)
  }
  val relQSelected = if (useDirRelQueue) Some(Mux1H(relQSelectOH, relQ.get.toSeq)) else None
  val relQDuplicateVec = if (useDirRelQueue) {
    VecInit(io.toDir.map { req =>
      balancedOr(relQ.get.map(entry => entry.state =/= relQEmpty && entry.tshr === req.TSHRID))
    })
  } else {
    VecInit(Seq.fill(nMSHR)(false.B))
  }
  val relQEnqueueCandidates = if (useDirRelQueue) {
    VecInit(io.toDir.indices.map { i =>
      io.toDir(i).DirRel && !initActive && !relQDuplicateVec(i)
    }).asUInt
  } else {
    0.U(1.W)
  }
  val relQEnqueueOH = if (useDirRelQueue) PriorityEncoderOH(relQEnqueueCandidates) else 0.U(1.W)
  val relQEnqueueReq = if (useDirRelQueue) Some(Mux1H(relQEnqueueOH, io.toDir.toSeq)) else None
  val relQEnqueueIndex = if (useDirRelQueue) PriorityEncoder(relQFree) else 0.U(1.W)
  val relQEnqueueRequested = if (useDirRelQueue) relQEnqueueCandidates.orR && relQFree.orR else false.B
  val relQEnqueueFire = WireDefault(false.B)
  val relQFull = if (useDirRelQueue) !relQFree.orR else false.B
  val relQFullStall = if (useDirRelQueue) relQEnqueueCandidates.orR && !relQFree.orR else false.B
  val relQEnqueueLimited = if (useDirRelQueue) {
    PopCount(relQEnqueueCandidates) > 1.U && relQFree.orR
  } else {
    false.B
  }
  val relQDuplicateStall = if (earlyDirRelQueueRelease) {
    balancedOr(io.toDir.indices.map(i => io.toDir(i).DirRel && relQDuplicateVec(i)))
  } else {
    false.B
  }
  val relQEarlyNormalBlockVec = if (earlyDirRelQueueRelease) {
    VecInit(io.toDir.map { request =>
      val set = requestSet(request)
      val queuedMatch = balancedOr(relQ.get.map(entry =>
        entry.state =/= relQEmpty && entry.tshr === request.TSHRID && entry.set === set))
      val enqueueMatch = relQEnqueueRequested && relQEnqueueReq.get.TSHRID === request.TSHRID &&
        requestSet(relQEnqueueReq.get) === set
      queuedMatch || enqueueMatch
    })
  } else {
    VecInit(Seq.fill(nMSHR)(false.B))
  }
  val relQOccupancy = if (useDirRelQueue) PopCount(relQAllocated) else 0.U(4.W)
  val relQStatesDebug = if (useDirRelQueue) {
    Cat(relQ.get.map(_.state).reverse)
  } else {
    0.U(16.W)
  }
  val relQAgesDebug = if (useDirRelQueue) {
    Cat(relQ.get.map(_.age.pad(4)).reverse)
  } else {
    0.U(32.W)
  }

  // Refill lock table: one slot per TSHR, indexed directly by TSHR ID. CAM
  // ownership retires at the DirWb grant; pendClear only delays the lock clear.
  // refillOwned survives a hit-hold handoff until that older refill commits.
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
  val refillPendingTshr_s4 = RegInit(0.U(idxW.W))
  val refillPendingOH_s4 = RegInit(0.U(nMSHR.W))
  val refillPendingSet_s4 = RegInit(0.U(setBits.W))
  val refillPendingWay_s4 = RegInit(0.U(wayBits.W))
  val refillPendingWayOH_s4 = RegInit(0.U(ways.W))
  val refillPendingCAMIndex_s4 = RegInit(0.U(idxW.W))
  val refillPendingCAMOH_s4 = withReset(resetDomain(refillPendingCAMOHReset)) { RegInit(0.U(nMSHR.W)) }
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
    effectiveLockTable(i).camIndex := Mux(refillThisEntryVec(i), refillPendingCAMIndex_s4, lockTable(i).camIndex)
    effectiveLockTable(i).camOH := Mux(refillThisEntryVec(i), refillPendingCAMOH_s4, lockTable(i).camOH)
    effectiveLockTable(i).refillOwned := lockTable(i).refillOwned
  }
  val pendClearValid = RegInit(false.B)
  val pendClearIdx = RegInit(0.U(idxW.W))
  val dirWbCommitBlocked = WireDefault(false.B)
  val pendClearApply = WireDefault(false.B)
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
  initMetaMask.alias := Fill(2, true.B)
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
  if (useRRIPSram) {
    when (!initActive) {
      assert(replSRAM.get.io.resetDone,
        "Directory: RRIP backing clear did not finish before request admission")
      if (useOriginSram) {
        assert(originSRAM.get.io.resetDone,
          "Directory: origin backing clear did not finish before request admission")
      }
    }
  }

  // ══════════════════════════════════════════════════════════════════
  // Internal arbiter
  // ══════════════════════════════════════════════════════════════════
  def requestSet(req: L2Directory.PathToDirectory): UInt =
    req.PADDR(offsetBits + setBits - 1, offsetBits)
  def replCAMReadBlocked(req: L2Directory.PathToDirectory): Bool = {
    val set = requestSet(req)
    (readLaunchValid_s1 && readLaunchReplCAMAlloc_s1 && readLaunchSet_s1 === set) ||
    (s2_valid && s2_replCAMAlloc && s2_set === set) ||
    (s3_valid && s3_replCAMAlloc && s3_set === set) ||
    (s4_valid && s4_replCAMAlloc && s4_set === set)
  }
  // ReplRd must see the older refill lock before choosing a victim. A CAM-resident
  // DirRd instead uses S4-to-S3/S2 forwarding and needs no allocation-specific stall.
  val replRdVec = VecInit(io.toDir.indices.map(i => io.toDir(i).ReplRd && !io.tshrIdle(i)))
  val replPipeNextOlderBlockVec = VecInit(io.toDir.map { request =>
    val set = requestSet(request)
    (readLaunchValid_s1 && readLaunchReplCAMAlloc_s1 && readLaunchSet_s1 === set) ||
    (s2_valid && s2_replCAMAlloc && s2_set === set) ||
    (s3_valid && s3_replCAMAlloc && s3_set === set)
  })
  val replPipeAValid = withReset(resetDomain(replPipeReset)) { RegInit(false.B) }
  val replPipeAOH = withReset(resetDomain(replPipeReset)) { RegInit(0.U(nMSHR.W)) }
  val replPipeBValid = withReset(resetDomain(replPipeReset)) { RegInit(false.B) }
  val replPipeBOH = withReset(resetDomain(replPipeReset)) { RegInit(0.U(nMSHR.W)) }
  val replPipeBSet = withReset(resetDomain(replPipeReset)) { RegInit(0.U(setBits.W)) }
  val replPipeBCAMHit = withReset(resetDomain(replPipeReset)) { RegInit(false.B) }
  val replPipeBCAMIndex = withReset(resetDomain(replPipeReset)) { RegInit(0.U(idxW.W)) }
  val dirWbVec  = VecInit(io.toDir.map(_.DirWb))
  val dirWbUnlockVec = VecInit(io.toDir.zipWithIndex.map { case (req, i) =>
    val lock = effectiveLockTable(i)
    req.DirWb && req.TAG_WEN && lock.valid &&
      lock.set === requestSet(req) && (lock.wayOH & UIntToOH(req.WAY(wayBits - 1, 0), ways)).orR
  })
  val requestReplCAMMatchVec = VecInit(io.toDir.map(req => replCAMMatch(requestSet(req))))
  val dirWbReplCAMIndexVec = VecInit(requestReplCAMMatchVec.map(matches => oneHotToIndex(matches, nMSHR)))
  if (useRRIPSram) {
    for (matches <- requestReplCAMMatchVec) {
      assert(PopCount(matches) <= 1.U, "RRIP CAM set match is not unique")
    }
  }
  // Candidate decode precedes the winner so final-commit readiness can gate the
  // DirWb grant without a combinational path from the grant back to itself.
  // Registered one-hot CAM handles avoid a binary dynamic-row read or a
  // 32-way equality decoder in final-owner and commit-safety control.
  val dirWbOwnerRowOHVec = if (useRRIPSram) {
    VecInit(io.toDir.indices.map { i =>
      val lock = effectiveLockTable(i)
      VecInit((0 until nMSHR).map { rowIndex =>
        lock.camOH(rowIndex) && replCAM.get(rowIndex).valid &&
          replCAM.get(rowIndex).set === requestSet(io.toDir(i))
      }).asUInt
    })
  } else {
    VecInit(Seq.fill(nMSHR)(0.U(nMSHR.W)))
  }
  // Registered per-row owner masks replace the full lock/CAM owner matrix.
  // expectedOwnerMaskVec is retained only for simulation cross-checking.
  val replCAMOwnerMaskRows = (0 until nMSHR).map { row =>
    withReset(resetDomain(replCAMReset(row / 8))) {
      RegInit(0.U(ways.W)).suggestName(s"replCAMOwnerMaskVec_$row")
    }
  }
  val replCAMOwnerMaskVec = VecInit(replCAMOwnerMaskRows)
  def writeReplCAMRow(index: UInt)(body: L2Directory.ReplCAMEntry => Unit): Unit = {
    if (useRRIPSram) {
      for (row <- 0 until nMSHR) {
        when(index === row.U) {
          body(replCAMRows.get(row))
        }
      }
    }
  }
  def clearReplCAMOwnerMask(index: UInt): Unit = {
    for (row <- 0 until nMSHR) {
      when(index === row.U) {
        replCAMOwnerMaskRows(row) := 0.U
      }
    }
  }
  val expectedOwnerMaskVec = if (useRRIPSram) {
    VecInit(replCAM.get.indices.map { rowIndex =>
      val rowOwnerMatches = VecInit(effectiveLockTable.map { lock =>
        lock.refillOwned && lock.camOH(rowIndex)
      })
      VecInit((0 until ways).map { way =>
        balancedOr(effectiveLockTable.indices.map { lockIndex =>
          rowOwnerMatches(lockIndex) && effectiveLockTable(lockIndex).wayOH(way)
        })
      }).asUInt
    })
  } else {
    VecInit(Seq.fill(nMSHR)(0.U(ways.W)))
  }
  val dirWbFinalVec = if (useRRIPSram) {
    val replCAMOwnerOneBits = VecInit(replCAMOwnerMaskVec.map { mask =>
      mask =/= 0.U && (mask & (mask - 1.U)) === 0.U
    }).asUInt
    VecInit(io.toDir.indices.map { i =>
      dirWbUnlockVec(i) && (dirWbOwnerRowOHVec(i) & replCAMOwnerOneBits).orR
    })
  } else {
    VecInit(Seq.fill(nMSHR)(false.B))
  }
  val dirRdVec  = VecInit(io.toDir.map(_.DirRd))

  val rawAnyReplRd = replRdVec.asUInt.orR
  val rawAnyDirWb  = dirWbVec.asUInt.orR
  val rawAnyDirRd  = dirRdVec.asUInt.orR
  val anyReplRd = Wire(Bool())
  val anyDirWb  = rawAnyDirWb && !initActive
  val anyDirRd  = rawAnyDirRd && !initActive
  val anyLevel2 = anyDirWb || anyDirRd
  val anyNormal = anyReplRd || anyLevel2
  val relVec = VecInit(io.toDir.map(_.DirRel))
  val anyRel = relVec.asUInt.orR && !initActive && useRRIPRelease.B
  val dirRelClassPending = if (earlyDirRelQueueRelease) anyRel || relQAllocated.orR else anyRel
  val dirRelThrottleLimit = p(L2DirectoryDirRelThrottleLimitKey)
  require(dirRelThrottleLimit >= 0)
  val dirRelThrottleCount = if (dirRelThrottleLimit > 0) {
    Some(RegInit(0.U(log2Ceil(dirRelThrottleLimit + 1).W)))
  } else {
    None
  }
  val dirRelThrottleActive = if (dirRelThrottleLimit > 0 && paramL2.dirRelArbitration == "dirrel-high") {
    dirRelThrottleCount.get >= dirRelThrottleLimit.U && anyNormal
  } else {
    false.B
  }
  val lastGrantWasRel = if (paramL2.dirRelArbitration == "rr") {
    Some(RegInit(false.B))
  } else {
    None
  }
  val dirRelClassWins = paramL2.dirRelArbitration match {
    case "dirrel-high" => dirRelClassPending && !dirRelThrottleActive
    case "rr"          => dirRelClassPending && (!anyNormal || !lastGrantWasRel.get)
    case _             => false.B
  }
  val dirRelClassBlock = if (paramL2.dirRelArbitration == "dirrel-low") {
    false.B
  } else {
    relAnyActive || dirRelClassWins
  }
  val dirRelWinningBlock = dirRelClassBlock && !relAnyActive && dirRelClassWins
  val dirRelInflightBlock = dirRelClassBlock && relAnyActive

  // Replacement-read and pipeline hazards are driven after S2/S3/S4 exist.
  val replStall = Wire(Bool())
  val pipelineBusy = WireDefault(false.B)
  val normalOriginInFlight = WireDefault(false.B)
  val relAdmissionRetire = WireDefault(false.B)
  val relQEarlyWbBlock = Wire(Bool())

  // Starvation counters remain the progress fallback. A commit-safe DirWb has
  // priority over DirRd, while a blocked writer allows reads to escape.
  val ageWb = RegInit(0.U(4.W))
  val ageRd = RegInit(0.U(4.W))
  val wbStarved  = anyDirWb && (ageWb === MAX_AGE)
  val rdStarved  = anyDirRd && (ageRd === MAX_AGE)
  val anyStarved = wbStarved || rdStarved

  val level2WinIsWb = anyLevel2 && Mux(anyStarved,
    Mux(wbStarved && rdStarved, ageWb >= ageRd, wbStarved),
    anyDirWb && !dirWbCommitBlocked && !relQEarlyWbBlock)

  // ReplRd preempts Level-2 unless starved or blocked by a replacement/CAM hazard.
  // CAM commit eligibility never stalls normal Directory operations.
  val replRdWins = anyReplRd && !anyStarved && !replStall && !readWriteHazard

  val rrReplRdUpper = RegInit(0.U(idxW.W))
  val rrDirWbUpper = RegInit(0.U(idxW.W))
  val rrDirRdUpper = RegInit(0.U(idxW.W))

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

  val rawWinReplRdOH = Wire(UInt(nMSHR.W))
  val winReplRdOH = replPipeBOH
  val winDirWbOH = hierarchicalRoundRobinOneHot(rrDirWbUpper, dirWbVec.asUInt, nMSHR)
  val winDirRdOH = hierarchicalRoundRobinOneHot(rrDirRdUpper, dirRdVec.asUInt, nMSHR)
  val winReplRd = oneHotToIndex(winReplRdOH, nMSHR)
  val winDirWb = oneHotToIndex(winDirWbOH, nMSHR)
  val winDirRd = oneHotToIndex(winDirRdOH, nMSHR)
  val replPipeBLiveRepl = balancedOr(io.toDir.indices.map { i =>
    replPipeBOH(i) && replRdVec(i)
  })
  val replPipeBSetLive = balancedOneHotMux(
    replPipeBOH,
    io.toDir.toSeq.map(requestSet)
  ) === replPipeBSet
  val replPipeBLive = replPipeBValid && replPipeBLiveRepl
  val replPipeBLaunchConflict = replPipeBLive && readLaunchValid_s1 &&
    readLaunchReplCAMAlloc_s1 && readLaunchSet_s1 === replPipeBSet
  val replPipeBEligible = replPipeBLive && !replPipeBLaunchConflict
  val replPipeBInvalidate = replPipeBValid && (!replPipeBLive || replPipeBLaunchConflict)
  anyReplRd := replPipeBEligible && !initActive
  val dirWbSelectedFinal = balancedOr(io.toDir.indices.map { i =>
    winDirWbOH(i) && dirWbFinalVec(i)
  })

  // Grantable describes the normal-group result without the DirRel class gate.
  // It includes final-commit and replacement/backing hazards so reverse-stall
  // counters identify only real grants suppressed by winning/in-flight DirRel.
  // A request admitted during a registered write cycle reaches the array in the
  // following cycle. Normal traffic can be pipelined without a blanket
  // writeLaunchPending admission bubble; current-cycle backing hazards still apply.
  val relQEarlyReplBlock = balancedOr(io.toDir.indices.map(i => winReplRdOH(i) && relQEarlyNormalBlockVec(i)))
  relQEarlyWbBlock := balancedOr(io.toDir.indices.map(i => winDirWbOH(i) && relQEarlyNormalBlockVec(i)))
  val relQEarlyRdBlock = balancedOr(io.toDir.indices.map(i => winDirRdOH(i) && relQEarlyNormalBlockVec(i)))
  val relQEarlyNormalBlock = (anyReplRd && relQEarlyReplBlock) ||
    (anyDirWb && relQEarlyWbBlock) || (anyDirRd && relQEarlyRdBlock)
  val normalReplRdGrantable = replRdWins && anyReplRd
  val normalDirWbGrantable = !dirWbCommitBlocked && !replRdWins && anyLevel2 && level2WinIsWb && anyDirWb &&
    !relQEarlyWbBlock
  // Full-FF DirRd must also observe every older S4 full-row update. SRAM
  // backends retain their existing CAM/direct interlocks instead of this stall.
  val normalDirRdGrantable = !replRdWins && anyLevel2 && !level2WinIsWb && anyDirRd &&
    (useRRIPSram.B || !replStall) && !readWriteHazard && !relQEarlyRdBlock
  val grantReplRd = !dirRelClassBlock && normalReplRdGrantable
  val grantDirWb  = !dirRelClassBlock && normalDirWbGrantable
  val grantDirRd  = !dirRelClassBlock && normalDirRdGrantable

  val dirRdBlockDirRelWinning = dirRelWinningBlock && normalDirRdGrantable
  val dirWbBlockDirRelWinning = dirRelWinningBlock && normalDirWbGrantable
  val replRdBlockDirRelWinning = dirRelWinningBlock && normalReplRdGrantable
  val dirRdBlockDirRelInflight = dirRelInflightBlock && normalDirRdGrantable
  val dirWbBlockDirRelInflight = dirRelInflightBlock && normalDirWbGrantable
  val replRdBlockDirRelInflight = dirRelInflightBlock && normalReplRdGrantable
  val normalBlockDirRelWinning = dirRdBlockDirRelWinning || dirWbBlockDirRelWinning || replRdBlockDirRelWinning
  val normalBlockDirRelInflight = dirRdBlockDirRelInflight || dirWbBlockDirRelInflight || replRdBlockDirRelInflight
  val dirRdBlockDirRel = dirRdBlockDirRelWinning || dirRdBlockDirRelInflight
  val dirWbBlockDirRel = dirWbBlockDirRelWinning || dirWbBlockDirRelInflight
  val replRdBlockDirRel = replRdBlockDirRelWinning || replRdBlockDirRelInflight
  val normalBlockDirRel = dirRdBlockDirRel || dirWbBlockDirRel || replRdBlockDirRel

  val anyNormalReadGrantable = normalReplRdGrantable || normalDirRdGrantable
  val anyNormalGrantable = anyNormalReadGrantable || normalDirWbGrantable
  val winIdx   = Mux(grantReplRd, winReplRd, Mux(grantDirWb, winDirWb, winDirRd))
  val winOH = Mux(grantReplRd, winReplRdOH, Mux(grantDirWb, winDirWbOH, winDirRdOH))
  // Read snapshots do not consume a DirWb winner. Keeping that commit/grant
  // cone out of the snapshot selection preserves every valid read's identity.
  val readSnapshotWinOH = Mux(replRdWins, winReplRdOH, winDirRdOH)
  val anyGrant = !dirRelClassBlock && anyNormalGrantable
  val winReq   = io.toDir(winIdx)

  val replPipeALive = replPipeAValid && balancedOr(io.toDir.indices.map { i =>
    replPipeAOH(i) && replRdVec(i)
  })
  val replPipeANextBlock = balancedOr(io.toDir.indices.map { i =>
    replPipeAOH(i) && replPipeNextOlderBlockVec(i)
  })
  val replPipeAEarlyBlock = balancedOr(io.toDir.indices.map { i =>
    replPipeAOH(i) && relQEarlyNormalBlockVec(i)
  })
  val replPipeASet = balancedOneHotMux(replPipeAOH, io.toDir.toSeq.map(requestSet))
  val requestReplCAMHitVec = VecInit(io.toDir.map { req =>
    replCAMMatch(requestSet(req)).orR
  })
  val replPipeACAMHit = balancedOr(io.toDir.indices.map { i =>
    replPipeAOH(i) && requestReplCAMHitVec(i)
  })
  val replPipeACAMIndex = balancedOneHotMux(replPipeAOH, dirWbReplCAMIndexVec.toSeq)
  val replPipeBSlotFree = !replPipeBValid || replPipeBInvalidate || grantReplRd
  val replPipeBAccept = replPipeAValid && replPipeALive && !replPipeANextBlock &&
    !replPipeAEarlyBlock && replPipeBSlotFree && !replPipeBInvalidate
  val replPipeASlotFree = !replPipeAValid || !replPipeALive || replPipeBAccept || replPipeBInvalidate
  val replPipeExclude = VecInit(io.toDir.indices.map { i =>
    (replPipeBEligible && replPipeBOH(i)) || (replPipeBAccept && replPipeAOH(i))
  }).asUInt
  val replPipeRawMask = replRdVec.asUInt & ~replPipeExclude
  rawWinReplRdOH := hierarchicalRoundRobinOneHot(rrReplRdUpper, replPipeRawMask, nMSHR)
  val replPipeACapture = replPipeASlotFree && replPipeRawMask.orR

  when(replPipeBSlotFree) {
    replPipeBValid := replPipeBAccept
    when(replPipeBAccept) {
      replPipeBOH := replPipeAOH
      replPipeBSet := replPipeASet
      replPipeBCAMHit := replPipeACAMHit
      replPipeBCAMIndex := replPipeACAMIndex
    }
  }
  when(replPipeASlotFree) {
    replPipeAValid := replPipeACapture
    when(replPipeACapture) {
      replPipeAOH := rawWinReplRdOH
    }
  }

  when(grantReplRd) {
    assert(replPipeBSetLive, "Directory: prepared ReplRd PADDR set changed before grant")
    assert(!replCAMReadBlocked(winReq), "Directory: pipelined ReplRd crossed an allocation hazard")
    assert(!relQEarlyReplBlock, "Directory: pipelined ReplRd crossed the DirRel early-order guard")
  }
  when(grantReplRd) { rrReplRdUpper := winReplRd }
  when(grantDirWb)  { rrDirWbUpper := winDirWb }
  when(grantDirRd)  { rrDirRdUpper := winDirRd }

  def incrCapped(x: UInt, cond: Bool): UInt = Mux(cond && (x < MAX_AGE), x + 1.U, x)
  ageWb := Mux(grantDirWb, 0.U, incrCapped(ageWb, anyDirWb))
  ageRd := Mux(grantDirRd, 0.U, incrCapped(ageRd, anyDirRd))

  // enableRRIPReleaseUpdate gates the DirRel request path for DRRIP/SRRIP when
  // the raw feature switch is enabled; BRRIP/PLRU omit the path in every module.
  // dirRelArbitration applies between that class and the normal operation class:
  // dirrel-low keeps normal-first arbitration, dirrel-high gives DirRel strict
  // priority, and rr alternates the class turn when both classes are pending.
  // The normal group's internal ReplRd > DirRd/DirWb policy is unchanged.
  //
  // Every DirRel grant requires an idle normal pipeline. Full-SRAM two-cycle
  // mode may instead accept a second R while DirRel-owned origin traffic is in
  // flight. In dirrel-low, a final-owner DirWb remains ungranted during relActive
  // so its commit cannot intersect the accepted R/W turn. With
  // dirRelSingleCycle=false, R captures the accepted request and relActive
  // reserves the following W turn. R reads origin only when a full-SRAM set is
  // not CAM-resident; mixed mode reads originFF directly. Only the oldest entry
  // commits RRPV, origin, and the metadata prefetch clear after
  // same-set/CAM/port hazards have cleared. W-only mode acknowledges here;
  // early queue mode has already acknowledged insertion. No Tag/Meta read is
  // allowed in either phase.
  //
  // Single-cycle mode is available only with RRIP SRAM and origin FF. It commits
  // and acknowledges from the current request at dirRelGrant without relActive,
  // but retains the idle-pipeline, RRIP/meta-port, and write-hazard guards. It
  // removes the separate R/W occupancy, not arbitration protection.
  // DirRel never allocates a CAM entry or acquires refill ownership in either mode.
  val dirRelGrant = WireDefault(false.B)
  val dirRelWinOH = WireDefault(0.U(nMSHR.W))
  val dirRelPath = if (useRRIPRelease) {
    if (useDirRelQueue) {
      val queueReq = WireDefault(0.U.asTypeOf(new L2Directory.PathToDirectory))
      queueReq.TSHRID := relQSelected.get.tshr
      queueReq.PADDR := Cat(relQSelected.get.set, 0.U(offsetBits.W))
      queueReq.WAY := relQSelected.get.way
      queueReq.RRIP_LOCAL_VALID := relQSelected.get.localValid
      queueReq.META.prefetch := relQSelected.get.prefetch
      queueReq.DirRel := true.B
      Some((relQWaiting.orR, queueReq))
    } else {
      val rrRel  = RegInit(0.U(idxW.W))
      val winRelOH = hierarchicalRoundRobinOneHot(rrRel, relVec.asUInt, nMSHR)
      val winRel = oneHotToIndex(winRelOH, nMSHR)
      dirRelWinOH := winRelOH
      when(dirRelGrant) { rrRel := winRel }
      Some((anyRel, io.toDir(winRel)))
    }
  } else {
    None
  }
  val relAdmissionBusy = readLaunchValid_s1 || normalOriginInFlight || writePending_s4 ||
    writeLaunchPending || s2_valid || s3_valid || s4_valid
  val relSecondAdmission = twoEntryDirRel.B && relActive && !rel2Active && !relAdmissionRetire
  val relAdmissionBlocked = if (twoEntryDirRel) {
    Mux(relActive, relAdmissionBusy, pipelineBusy)
  } else {
    pipelineBusy
  }
  val dirRelCandidateTshr = dirRelPath.map(_._2.TSHRID).getOrElse(0.U(mshrIndexWidth.W))
  val dirRelAlreadyQueued = if (useDirRelQueue) {
    false.B
  } else {
    (relActive && dirRelCandidateTshr === relTshr) ||
      (rel2Active && dirRelCandidateTshr === rel2Tshr.getOrElse(0.U(mshrIndexWidth.W)))
  }
  val activeNormalGrantBlock = if (paramL2.dirRelArbitration == "dirrel-low") anyGrant else false.B
  val dirRelRequestReady = dirRelPath.map(_._1).getOrElse(false.B) && useRRIPRelease.B &&
    !dirRelAlreadyQueued && !writeLaunchPending && !dirRelThrottleActive
  val (dirRelGrantSecond, dirRelGrantFirst) = if (twoEntryDirRel) {
    val first = WireDefault(false.B).suggestName("dirRelGrantFirst")
    val second = WireDefault(false.B).suggestName("dirRelGrantSecond")
    first := dirRelRequestReady && !relActive && !anyGrant && !pipelineBusy
    second := dirRelRequestReady && relActive && !rel2Active && !relAdmissionRetire &&
      !activeNormalGrantBlock && !relAdmissionBusy
    dirRelGrant := first || second
    (second, first)
  } else {
    dirRelGrant := dirRelRequestReady && (!relActive || relSecondAdmission) && !anyGrant &&
      !relAdmissionBlocked
    (dirRelGrant && relActive, dirRelGrant && !relActive)
  }
  if (dirRelThrottleLimit > 0) {
    when (!dirRelClassPending || anyGrant) {
      dirRelThrottleCount.get := 0.U
    }.elsewhen (dirRelGrant && dirRelThrottleCount.get < dirRelThrottleLimit.U) {
      dirRelThrottleCount.get := dirRelThrottleCount.get + 1.U
    }
  }
  if (paramL2.dirRelArbitration == "rr") {
    when(dirRelGrant) { lastGrantWasRel.get := true.B }
    when(anyGrant) { lastGrantWasRel.get := false.B }
  }
  val dirRelReq = dirRelPath.map(_._2).getOrElse(0.U.asTypeOf(new L2Directory.PathToDirectory))

  // ══════════════════════════════════════════════════════════════════
  // S1: decode the arbitration winner
  // ══════════════════════════════════════════════════════════════════
  val isReplRd = grantReplRd
  val isDirRd  = grantDirRd
  val isDirWb  = grantDirWb
  val isRead   = !dirRelClassBlock && anyNormalReadGrantable

  val reqSet = balancedOneHotMux(
    winOH,
    io.toDir.toSeq.map(req => requestSet(req))
  )
  val readReqSet = balancedOneHotMux(
    readSnapshotWinOH,
    io.toDir.toSeq.map(req => requestSet(req))
  )
  val readReqTshr = balancedOneHotMux(
    readSnapshotWinOH,
    io.toDir.toSeq.map(_.TSHRID)
  )
  val readReqTag = balancedOneHotMux(
    readSnapshotWinOH,
    io.toDir.toSeq.map(req => req.PADDR(paramL2.physicalAddrWidth - 1, offsetBits + setBits))
  )
  val dirWbTag = balancedOneHotMux(
    winDirWbOH,
    io.toDir.toSeq.map(req => req.PADDR(paramL2.physicalAddrWidth - 1, offsetBits + setBits))
  )

  // Only a ReplRd CAM miss allocates an entry. S1 establishes valid/set; the
  // allocating request still takes the backing read at S2
  // because its registered s2_replCAMHit is false. Younger same-set DirRds may
  // encounter the valid entry before that allocation reaches S4, so the older
  // allocating S4 forwards its completed row into younger S3 and S2 stages. Same-set
  // ReplRd requests instead remain blocked until the allocation's lock outcome
  // is visible. CAM-full and duplicate-set allocation are assertions, not stalls.
  // ReplRd uses the registered B row handle and set. DirRd retains its
  // per-requester combinational CAM match, with one-hot row payload selection.
  val requestReplCAMReplVec = VecInit(io.toDir.indices.map { i =>
    if (useRRIPSram) {
      balancedOneHotMux(requestReplCAMMatchVec(i), VecInit(replCAM.get.map(_.repl)).toSeq)
    } else {
      0.U(replBits.W)
    }
  })
  val requestReplCAMOriginVec = VecInit(io.toDir.indices.map { i =>
    if (useRRIPSram && useOriginSram) {
      balancedOneHotMux(requestReplCAMMatchVec(i), VecInit(replCAM.get.map(_.origin.get)).toSeq)
    } else {
      0.U(ways.W)
    }
  })
  val s1ReplRdCAMHit = if (useRRIPSram) {
    replPipeBCAMHit && replCAM.get(replPipeBCAMIndex).valid &&
      replCAM.get(replPipeBCAMIndex).set === replPipeBSet
  } else {
    false.B
  }
  val s1DirRdCAMHit = balancedOr(io.toDir.indices.map { i =>
    winDirRdOH(i) && requestReplCAMHitVec(i)
  })
  val s1ReplRdCAMIndex = replPipeBCAMIndex
  val s1DirRdCAMIndex = balancedOneHotMux(winDirRdOH, dirWbReplCAMIndexVec.toSeq)
  val s1ReplCAMHit = Mux(replRdWins, s1ReplRdCAMHit, s1DirRdCAMHit)
  val s1ReplCAMAlloc = isReplRd && useRRIPSram.B && !s1ReplRdCAMHit
  if (useRRIPSram) {
    when (s1ReplCAMAlloc) {
      assert(!replCAMFull, "RRIP CAM full on a new ReplRd set allocation")
      assert(!replCAMMatch(replPipeBSet).orR, "duplicate RRIP CAM set allocation")
      writeReplCAMRow(replCAMFreeIndex) { row =>
        row.valid := true.B
        row.set := replPipeBSet
      }
      clearReplCAMOwnerMask(replCAMFreeIndex)
    }
  }

  val dirRelSet = if (useDirRelQueue) {
    relQSelected.get.set
  } else {
    balancedOneHotMux(
      dirRelWinOH,
      io.toDir.toSeq.map(req => requestSet(req))
    )
  }
  val dirRelCAMIndex = if (useDirRelQueue) {
    relQSelected.get.camIndex
  } else {
    balancedOneHotMux(dirRelWinOH, dirWbReplCAMIndexVec.toSeq)
  }
  val dirRelReplCAMHit = if (useDirRelQueue) {
    relQSelected.get.camHit
  } else {
    balancedOr(io.toDir.indices.map { i =>
      dirRelWinOH(i) && requestReplCAMHitVec(i)
    })
  }
  val normalOriginRead = isRead && (useOriginSram.B || !s1ReplCAMHit)
  val registeredRelOrigin = useOriginSram && !paramL2.dirRelSingleCycle
  val relOriginBackingCommit = WireDefault(false.B)
  val rel2SameSetConflict = twoEntryDirRel.B && rel2Active && relActive && rel2Set.getOrElse(0.U(setBits.W)) === relSet
  val relHeadNeedsOrigin = relActive && !relReplCAMHit && !relOriginReadIssued.getOrElse(false.B)
  val relSecondNeedsOrigin = twoEntryDirRel.B && rel2Active && !rel2ReplCAMHit.getOrElse(false.B) &&
    !rel2OriginReadIssued.getOrElse(false.B) && !rel2SameSetConflict
  val relOriginDemand = if (registeredRelOrigin) {
    relHeadNeedsOrigin || (relSecondNeedsOrigin && !relOriginBackingCommit)
  } else {
    dirRelGrant && !dirRelReplCAMHit && useOriginSram.B
  }
  val relNeedsOrigin = relOriginDemand && !normalOriginRead
  val relOriginSecond = registeredRelOrigin.B && !relHeadNeedsOrigin && relSecondNeedsOrigin

  readLaunchValid_s1 := isRead
  readLaunchIsRepl_s1 := isReplRd
  readLaunchIsDirRd_s1 := isDirRd
  readLaunchSet_s1 := readReqSet
  readLaunchReplCAMHit_s1 := Mux(readLaunchIsRepl_s1,
    readLaunchReplCAMHitLane_s1, readLaunchDirCAMHitLane_s1)
  readLaunchReplCAMUse_s1 := Mux(readLaunchIsRepl_s1,
    readLaunchReplCAMUseLane_s1, readLaunchDirCAMUseLane_s1)
  readLaunchReplCAMAlloc_s1 := readLaunchIsRepl_s1 && readLaunchReplCAMAllocLane_s1
  readLaunchReplCAMIndex_s1 := Mux(readLaunchIsRepl_s1,
    readLaunchReplCAMIndexLane_s1, readLaunchDirCAMIndexLane_s1)

  val tagReadData_s2 = tagArray.io.r(readLaunchValid_s1, readLaunchSet_s1).resp.data
  val metaReadData_s2 = metaArray.io.r(readLaunchValid_s1, readLaunchSet_s1).resp.data
  val dirReadData_s2 = Wire(Vec(ways, new L2Directory.DirEntry))
  for (w <- 0 until ways) {
    dirReadData_s2(w).tag := tagReadData_s2(w)
    dirReadData_s2(w).meta := metaReadData_s2(w)
  }

  val s1ReplRdCAMRepl = if (useRRIPSram) replCAM.get(replPipeBCAMIndex).repl else 0.U(replBits.W)
  val s1DirRdCAMRepl = balancedOneHotMux(winDirRdOH, requestReplCAMReplVec.toSeq)
  val s1ReplRdCAMOrigin = if (useRRIPSram && useOriginSram) {
    replCAM.get(replPipeBCAMIndex).origin.get
  } else {
    0.U(ways.W)
  }
  val s1DirRdCAMOrigin = balancedOneHotMux(winDirRdOH, requestReplCAMOriginVec.toSeq)
  val s1ReplCAMRepl = Mux(replRdWins, s1ReplRdCAMRepl, s1DirRdCAMRepl)
  val s1ReplCAMOrigin = Mux(replRdWins, s1ReplRdCAMOrigin, s1DirRdCAMOrigin)
  val replState_s1 = Mux(s1ReplCAMHit, s1ReplCAMRepl,
    replFF.map(_(reqSet)).getOrElse(0.U(replBits.W)))
  val originState_s1 = Mux(s1ReplCAMHit && useOriginSram.B, s1ReplCAMOrigin,
    originFF.map(_(reqSet)).getOrElse(0.U(ways.W)))

  readLaunchReplCAMHitLane_s1 := s1ReplRdCAMHit
  readLaunchDirCAMHitLane_s1 := s1DirRdCAMHit
  readLaunchReplCAMUseLane_s1 := s1ReplRdCAMHit ||
    (rawAnyReplRd && useRRIPSram.B && !s1ReplRdCAMHit)
  readLaunchDirCAMUseLane_s1 := s1DirRdCAMHit
  readLaunchReplCAMAllocLane_s1 := rawAnyReplRd && useRRIPSram.B && !s1ReplRdCAMHit
  readLaunchReplCAMIndexLane_s1 := Mux(s1ReplRdCAMHit, s1ReplRdCAMIndex, replCAMFreeIndex)
  readLaunchDirCAMIndexLane_s1 := Mux(s1DirRdCAMHit, s1DirRdCAMIndex, replCAMFreeIndex)
  readLaunchReplCAMReplLane_s1 := Mux(s1ReplRdCAMHit, s1ReplRdCAMRepl, 0.U(replBits.W))
  readLaunchDirCAMReplLane_s1 := Mux(s1DirRdCAMHit, s1DirRdCAMRepl, 0.U(replBits.W))
  readLaunchReplCAMOriginLane_s1 := Mux(s1ReplRdCAMHit && useOriginSram.B,
    s1ReplRdCAMOrigin, 0.U(ways.W))
  readLaunchDirCAMOriginLane_s1 := Mux(s1DirRdCAMHit && useOriginSram.B,
    s1DirRdCAMOrigin, 0.U(ways.W))
  readLaunchReplNeedReplSRAM_s1 := rawAnyReplRd && !s1ReplRdCAMHit
  readLaunchDirNeedReplSRAM_s1 := rawAnyDirRd && !s1DirRdCAMHit

  val replReadDemand_s1 = readLaunchValid_s1 && Mux(readLaunchIsRepl_s1,
    readLaunchReplNeedReplSRAM_s1, readLaunchDirNeedReplSRAM_s1)
  val replReadValidLaunch_s1 = RegInit(false.B)
  replReadValidLaunch_s1 := replReadDemand_s1
  val replSramRead_s2 = replSRAM.map(_.io.r(replReadValidLaunch_s1, readLaunchSet_s1).resp.data.asUInt)
  // R4-D launches a full-SRAM DirRel read from its registered R state. A normal
  // read retains origin-port priority; relNeedsOrigin is suppressed on that
  // conflict and retried from the registered state on a later cycle.
  val relOriginSet = if (registeredRelOrigin) {
    Mux(relOriginSecond, rel2Set.getOrElse(0.U(setBits.W)), relSet)
  } else {
    dirRelSet
  }
  val originReadSet = Mux(relNeedsOrigin, relOriginSet, readReqSet)
  val originReadSetLaunch_s1 = payloadReg(UInt(setBits.W))
  originReadSetLaunch_s1 := originReadSet
  originReadValidLaunch_s1 := normalOriginRead || relOriginDemand
  originReadResponseValid_s1 := originReadValidLaunch_s1
  val originReadRelLaunch_s1 = RegInit(false.B)
  originReadRelLaunch_s1 := relNeedsOrigin
  val originReadRelResponseValid_s1 = RegInit(false.B)
  originReadRelResponseValid_s1 := originReadRelLaunch_s1
  val originReadRelSecondLaunch_s1 = RegInit(false.B)
  originReadRelSecondLaunch_s1 := relNeedsOrigin && relOriginSecond
  val originReadRelSecondResponse_s1 = RegInit(false.B)
  originReadRelSecondResponse_s1 := originReadRelSecondLaunch_s1
  normalOriginInFlight := (originReadValidLaunch_s1 && !originReadRelLaunch_s1) ||
    (originReadResponseValid_s1 && !originReadRelResponseValid_s1)
  val originSramRead_s2 = originSRAM.map(_.io.r(
    originReadValidLaunch_s1, originReadSetLaunch_s1).resp.data.asUInt)

  // ── S1 → S2 ───────────────────────────────────────────────────────
  // The registered launch issues the SRAM request in S2. CAM snapshots retain
  // their registered fallback until the corresponding SRAM response reaches S3.
  s2_valid := RegNext(isRead, false.B)
  val s2_isRepl = RegNext(isReplRd, false.B)
  val s2_invalidOnly = RegNext(winReq.REPL_INVALID_ONLY, false.B)
  val s2_isDirRd = RegNext(isDirRd, false.B)
  val s2_tshr = payloadNext(readReqTshr)
  s2_set := payloadNext(reqSet)
  val s2_tag = payloadNext(readReqTag)
  val s2_repl_reg = if (useRRIPSram) {
    Mux(readLaunchIsRepl_s1, readLaunchReplCAMReplLane_s1, readLaunchDirCAMReplLane_s1)
  } else {
    payloadNext(replState_s1)
  }
  val s2_origin_reg = if (useOriginSram) {
    Mux(readLaunchIsRepl_s1, readLaunchReplCAMOriginLane_s1, readLaunchDirCAMOriginLane_s1)
  } else {
    payloadNext(originState_s1)
  }
  val s2_replCAMHit = readLaunchReplCAMHit_s1
  val s2_replCAMUse = readLaunchReplCAMUse_s1
  s2_replCAMAlloc := readLaunchReplCAMAlloc_s1
  val s2_replCAMIndex = readLaunchReplCAMIndex_s1
  val s2_forwardRepl = Wire(UInt(replBits.W))
  val s2_forwardOrigin = Wire(UInt(ways.W))
  val s2_repl = Mux(s2_replCAMHit, s2_forwardRepl, s2_repl_reg)
  val s2_origin = Mux(s2_replCAMHit, s2_forwardOrigin, s2_origin_reg)
  val s2_replCAMStale = Wire(Bool())
  val s2_rrip_update = RegNext(winReq.RRIP_UPDATE, false.B)
  val s2_rrip_access_prefetch = RegNext(winReq.RRIP_ACCESS_PREFETCH, false.B)
  val s2_rrip_refill_prefetch = RegNext(winReq.RRIP_REFILL_PREFETCH, false.B)

  // ── S2 → S3: the raw SRAM response arrives ─────────────────────────
  s3_valid := RegNext(s2_valid, false.B)
  val s3_isRepl = RegNext(s2_isRepl, false.B)
  val s3_invalidOnly = RegNext(s2_invalidOnly, false.B)
  val s3_isDirRd = RegNext(s2_isDirRd, false.B)
  val s3_tshr = payloadNext(s2_tshr)
  s3_set := payloadNext(s2_set)
  val s3_tag = payloadNext(s2_tag)
  val s3_replCAMHit = RegNext(s2_replCAMHit, false.B)
  val s3_repl_reg = payloadNext(s2_repl)
  val s3_origin_reg = payloadNext(s2_origin)
  val s3_forwardRepl = Wire(UInt(replBits.W))
  val s3_forwardOrigin = Wire(UInt(ways.W))
  val s3_repl = Mux(s3_replCAMHit, s3_forwardRepl,
    if (useRRIPSram) replSramRead_s2.get else s3_repl_reg)
  val s3_origin = Mux(s3_replCAMHit, s3_forwardOrigin,
    if (useOriginSram) originSramRead_s2.get else s3_origin_reg)
  val s3_replCAMStale = RegNext(s2_replCAMStale, false.B)
  val s3_replCAMUse = RegNext(s2_replCAMUse, false.B) && !s3_replCAMStale
  s3_replCAMAlloc := RegNext(s2_replCAMAlloc, false.B)
  val s3_replCAMIndex = payloadNext(s2_replCAMIndex)
  val s3_rrip_update = RegNext(s2_rrip_update, false.B)
  val s3_rrip_access_prefetch = RegNext(s2_rrip_access_prefetch, false.B)
  val s3_rrip_refill_prefetch = RegNext(s2_rrip_refill_prefetch, false.B)
  val s3_replCAMStaleNow = Wire(Bool())

  // ── S3 → S4: register response data before hit/result logic ─────────
  s4_valid := RegNext(s3_valid, false.B)
  val s4_isRepl = RegNext(s3_isRepl, false.B)
  val s4_invalidOnly = RegNext(s3_invalidOnly, false.B)
  val s4_isDirRd = RegNext(s3_isDirRd, false.B)
  val s4_tshr = payloadNext(s3_tshr)
  s4_set := payloadNext(s3_set)
  val s4_tag = payloadNext(s3_tag)
  val s4_replCAMHit = RegNext(s3_replCAMHit, false.B)
  val s4_repl = payloadNext(s3_repl)
  val s4_origin = payloadNext(s3_origin)
  val s4_replCAMStale = RegNext(s3_replCAMStale || s3_replCAMStaleNow, false.B)
  val s4_replCAMUse = RegNext(s3_replCAMUse, false.B) && !s4_replCAMStale
  s4_replCAMAlloc := RegNext(s3_replCAMAlloc, false.B)
  val s4_replCAMIndex = payloadNext(s3_replCAMIndex)
  val s4_rrip_update = RegNext(s3_rrip_update, false.B)
  val s4_rrip_access_prefetch = RegNext(s3_rrip_access_prefetch, false.B)
  val s4_rrip_refill_prefetch = RegNext(s3_rrip_refill_prefetch, false.B)
  directBackingWen := writePending_s4
  // Only an actual backing write blocks a younger read. The pending cycle then
  // protects the registered write launch and its read-after-write ordering.
  readWriteHazard := writePending_s4 || directBackingCapture
  pipelineBusy := readLaunchValid_s1 || originReadValidLaunch_s1 || originReadResponseValid_s1 ||
    writePending_s4 || writeLaunchPending || s2_valid || s3_valid || s4_valid

  when (dirRelGrantFirst) {
    if (!paramL2.dirRelSingleCycle) {
      relActive := true.B
    }
    relSet := dirRelSet
    relWay := dirRelReq.WAY(wayBits - 1, 0)
    relTshr := dirRelReq.TSHRID
    relLocalValid := dirRelReq.RRIP_LOCAL_VALID
    relPrefetch := dirRelReq.META.prefetch
    relReplCAMHit := dirRelReplCAMHit
    relCAMIndex := dirRelCAMIndex
  }
  if (twoEntryDirRel) {
    when (dirRelGrantSecond) {
      rel2Valid.get := true.B
      rel2Set.get := dirRelSet
      rel2Way.get := dirRelReq.WAY(wayBits - 1, 0)
      rel2Tshr.get := dirRelReq.TSHRID
      rel2LocalValid.get := dirRelReq.RRIP_LOCAL_VALID
      rel2Prefetch.get := dirRelReq.META.prefetch
      rel2ReplCAMHit.get := dirRelReplCAMHit
      rel2CAMIndex.get := dirRelCAMIndex
      rel2OriginReadIssued.get := false.B
      rel2OriginHoldValid.get := false.B
    }
  }
  val relCurrentRow = if (useRRIPSram) {
    replCAM.get(relCAMIndex)
  } else {
    0.U.asTypeOf(new L2Directory.ReplCAMEntry(replBits, useOriginSram))
  }
  val relReplCAMHitNow = relCurrentRow.valid && relCurrentRow.set === relSet
  val relSetConflict = (activeNormalGrantBlock && reqSet === relSet) ||
    (readLaunchValid_s1 && readLaunchSet_s1 === relSet) ||
    (originReadValidLaunch_s1 && !originReadRelLaunch_s1 && originReadSetLaunch_s1 === relSet) ||
    (s2_valid && s2_set === relSet) || (s3_valid && s3_set === relSet) ||
    (s4_valid && s4_set === relSet)
  val relReplCAMCommitConflict = relReplCAMHit && !relReplCAMHitNow
  val relConflict = relSetConflict || relReplCAMCommitConflict
  val rel2SetValue = rel2Set.getOrElse(0.U(setBits.W))
  val rel2NormalConflict = twoEntryDirRel.B && rel2Active && (
    (activeNormalGrantBlock && reqSet === rel2SetValue) ||
    (readLaunchValid_s1 && readLaunchSet_s1 === rel2SetValue) ||
    (originReadValidLaunch_s1 && !originReadRelLaunch_s1 && originReadSetLaunch_s1 === rel2SetValue) ||
    (s2_valid && s2_set === rel2SetValue) || (s3_valid && s3_set === rel2SetValue) ||
    (s4_valid && s4_set === rel2SetValue))
  val rel2CurrentRow = if (useRRIPSram) {
    replCAM.get(rel2CAMIndex.getOrElse(0.U(idxW.W)))
  } else {
    0.U.asTypeOf(new L2Directory.ReplCAMEntry(replBits, useOriginSram))
  }
  val rel2CAMConflict = twoEntryDirRel.B && rel2Active && rel2ReplCAMHit.getOrElse(false.B) &&
    !(rel2CurrentRow.valid && rel2CurrentRow.set === rel2SetValue)
  val rel2Conflict = rel2SameSetConflict || rel2NormalConflict || rel2CAMConflict
  val rel2PromotionConflict = rel2SameSetConflict || rel2CAMConflict
  val rel2Promote = rel2Active && !rel2PromotionConflict

  // Low-priority mode lets normal traffic win and retries stale R attempts.
  // High/RR holds normal grants through W; this guard still prevents stale
  // same-set or CAM-lifecycle writes.
  when (relActive && relConflict) {
    relActive := false.B
    if (twoEntryDirRel) {
      rel2Valid.get := false.B
      rel2OriginReadIssued.get := false.B
      rel2OriginHoldValid.get := false.B
    }
  }
  if (twoEntryDirRel) {
    when (rel2Active && rel2Conflict) {
      rel2Valid.get := false.B
      rel2OriginReadIssued.get := false.B
      rel2OriginHoldValid.get := false.B
    }
  }
  val relOriginDataReady = !useOriginSram.B || relReplCAMHit || relOriginHoldValid.getOrElse(false.B)
  val relWFire = relActive && relOriginDataReady && !relConflict && !activeNormalGrantBlock && !pipelineBusy &&
    !replCAMCommitFire && !directBackingWen
  relAdmissionRetire := relActive && (relConflict || relWFire)
  // Two-cycle mode commits at relWFire from the payload captured at R, including
  // the acceptance-time local-valid and prefetch bits. Single-cycle mode instead
  // consumes the current dirRelReq/dirRelSet wires at the grant edge. The shared
  // relCommit* selection keeps the actual RRPV/origin/meta update identical.
  val dirRelCommitFire = if (paramL2.dirRelSingleCycle) dirRelGrant else relWFire
  val relCommitSet = if (paramL2.dirRelSingleCycle) dirRelSet else relSet
  val relCommitWay = if (paramL2.dirRelSingleCycle) dirRelReq.WAY(wayBits - 1, 0) else relWay
  val relCommitTshr = if (paramL2.dirRelSingleCycle) dirRelReq.TSHRID else relTshr
  val relCommitLocalValid = if (paramL2.dirRelSingleCycle) dirRelReq.RRIP_LOCAL_VALID else relLocalValid
  val relCommitPrefetch = if (paramL2.dirRelSingleCycle) dirRelReq.META.prefetch else relPrefetch

  // Each full-SRAM response updates only the entry named by its registered tag.
  if (useOriginSram) {
    val relOriginResponse = if (registeredRelOrigin) {
      originReadRelResponseValid_s1 && !originReadRelSecondResponse_s1 && relOriginReadIssued.get
    } else {
      originReadResponseValid_s1
    }
    when (relNeedsOrigin) {
      if (twoEntryDirRel) {
        when (relOriginSecond) {
          rel2OriginReadIssued.get := true.B
        }.otherwise {
          relOriginReadIssued.get := true.B
        }
      } else {
        relOriginReadIssued.get := true.B
      }
    }
    when (relActive && !relReplCAMHit && !relOriginHoldValid.get && !relConflict && relOriginResponse) {
      relOriginHold.get := originSramRead_s2.get
      relOriginHoldValid.get := true.B
    }
    if (twoEntryDirRel) {
      when (rel2Active && !rel2ReplCAMHit.get && !rel2OriginHoldValid.get && !rel2Conflict &&
          originReadRelResponseValid_s1 && originReadRelSecondResponse_s1 && rel2OriginReadIssued.get) {
        rel2OriginHold.get := originSramRead_s2.get
        rel2OriginHoldValid.get := true.B
      }
    }
    when (dirRelGrantFirst || (relActive && relConflict) || dirRelCommitFire) {
      relOriginReadIssued.get := false.B
      relOriginHoldValid.get := false.B
    }
    when (dirRelCommitFire && !paramL2.dirRelSingleCycle.B) {
      assert(relReplCAMHit || relOriginHoldValid.get,
        "Directory: DirRel W committed before its origin response was captured")
    }
  }

  // Class-level scheduling events, not per-request latency measurements. The
  // normal-block event requires an actual normal grant to be the only remaining
  // R/W-slot blocker; other wait reasons are non-exclusive hazard observations.
  val dirRelRWait = anyRel && !relActive && !dirRelGrant
  val dirRelWWait = if (paramL2.dirRelSingleCycle) false.B else relActive && !relWFire
  val dirRelWait = dirRelRWait || dirRelWWait
  val dirRelRetry = if (paramL2.dirRelSingleCycle) {
    false.B
  } else {
    (relActive && relConflict) || (rel2Active && rel2Conflict)
  }
  val dirRelRNormalBlock = dirRelRWait && anyGrant && !pipelineBusy
  val dirRelWNormalBlock = dirRelWWait && anyGrant && !relConflict && !pipelineBusy &&
    !replCAMCommitFire && !directBackingWen
  val dirRelBlockNormal = dirRelRNormalBlock || dirRelWNormalBlock
  val dirRelBlockPipeline = dirRelWait && pipelineBusy
  val dirRelBlockConflict = dirRelWWait && relConflict
  val dirRelBlockCAMCommit = dirRelWWait && replCAMCommitFire
  val dirRelBlockBacking = dirRelWWait && directBackingWen

  // ══════════════════════════════════════════════════════════════════
  // DirWb: tag and bitmask partial meta writes at S1
  // ══════════════════════════════════════════════════════════════════
  val wbEntry = Wire(new L2Directory.DirEntry)
  wbEntry.tag  := dirWbTag
  wbEntry.meta := winReq.META

  val wbMetaMask = Wire(new L2Directory.Meta)
  wbMetaMask.state := Fill(2, winReq.META_WEN.state)
  wbMetaMask.dirty := winReq.META_WEN.dirty
  wbMetaMask.alias := Fill(2, winReq.META_WEN.alias)
  wbMetaMask.clients.zip(winReq.META_WEN.clients).foreach { case (m, w) => m := w }
  wbMetaMask.prefetch := winReq.META_WEN.prefetch

  val relMetaClear = Wire(new L2Directory.DirEntry)
  relMetaClear := 0.U.asTypeOf(new L2Directory.DirEntry)
  val relMetaMask = Wire(new L2Directory.Meta)
  relMetaMask := 0.U.asTypeOf(new L2Directory.Meta)
  relMetaMask.prefetch := true.B

  val tagWriteValid = initActive || (isDirWb && winReq.TAG_WEN)
  val metaWriteValid = initActive || isDirWb || dirRelCommitFire
  val dirWriteEntry = Mux(initActive, initEntry, Mux(dirRelCommitFire, relMetaClear, wbEntry))
  val dirWriteSet = Mux(initActive, initSet, Mux(dirRelCommitFire, relCommitSet, reqSet))
  val dirWbWayMask = balancedOneHotMux(
    winDirWbOH,
    io.toDir.toSeq.map(req => UIntToOH(req.WAY(wayBits - 1, 0), ways))
  )
  val dirWriteWayMask = Mux(initActive, initWayMask,
    Mux(dirRelCommitFire, UIntToOH(relCommitWay, ways), dirWbWayMask))
  val dirWriteMetaMask = Mux(initActive, initMetaMask.asUInt,
    Mux(dirRelCommitFire, relMetaMask.asUInt, wbMetaMask.asUInt))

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

  // DirWb completion remains at the grant cycle. Its complete write bundle is
  // registered for the following edge. Normal admissions pipeline behind that
  // write, while writeLaunchPending retains the CAM/DirRel visibility hazards.

  // ══════════════════════════════════════════════════════════════════
  // S4: hit detect, way select, PLRU update from the registered response
  // ══════════════════════════════════════════════════════════════════
  // The registered SRAM request is issued in S2 and its raw response arrives in
  // S3. Capture the complete tag/meta row before any hit or result consumer.
  val dirData_s4 = payloadEnable(dirReadData_s2, s3_valid)

  val tagMatch = VecInit(dirData_s4.map(_.tag === s4_tag))
  val validVec = VecInit(dirData_s4.map(_.meta.state =/= L2Directory.MetaState.I))
  val hitVec   = VecInit(tagMatch.zip(validVec).map { case (t, v) => t && v })
  val hit_s4   = hitVec.asUInt.orR
  val hitWay   = PriorityEncoder(hitVec)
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

  // FF retains the original global RAW guard. The SRAM backend needs it only
  // for direct backing operations; CAM-resident updates can proceed by set.
  if (useRRIPSram) {
    replStall := (readLaunchValid_s1 && !readLaunchReplCAMUse_s1) ||
      (s2_valid && !s2_replCAMUse) || (s3_valid && !s3_replCAMUse) ||
      (s4_valid && !s4_replCAMUse)
  } else {
    replStall :=
      (readLaunchValid_s1 && readLaunchIsRepl_s1) ||
      (readLaunchValid_s1 && readLaunchIsDirRd_s1) ||
      (s2_valid && s2_isRepl) ||
      (s3_valid && s3_isRepl) ||
      (s4_valid && s4_isRepl) ||
      (s2_valid && s2_isDirRd) ||
      (s4_valid && s4_isDirRd && hit_s4)
  }

  val invalidVec = VecInit(dirData_s4.map(_.meta.state === L2Directory.MetaState.I))
  val hasInvalid = invalidVec.asUInt.orR
  val invalidWay = PriorityEncoder(invalidVec)
  val replWay    = if (useRRIP) rrip.get.get_replace_way(s4_repl)
                   else         PLRU4.getReplaceWay(s4_repl(PLRU4.nBits - 1, 0))
  val chosenWay  = Mux(hasInvalid, invalidWay, replWay)

  val currentSetMatchS4 = VecInit(lockTable.indices.map { i =>
    lockTable(i).valid && !refillThisEntryVec(i) && lockTable(i).set === s4_set
  })
  val currentLockMask_s4 = VecInit((0 until ways).map { w =>
    val tableMatch = balancedOr(lockTable.indices.map { i =>
      currentSetMatchS4(i) && lockTable(i).wayOH(w)
    })
    val pendingMatch = refillPending_s4 &&
      refillPendingSet_s4 === s4_set &&
      refillPendingWayOH_s4(w)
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
    val lockWay = req.REPL_LOCK_WAY
    val tableConflict = balancedOr(
      lockTable.zipWithIndex.filter { case (_, j) => j != i }.map {
        case (entry, j) =>
          entry.valid && !refillThisEntryVec(j) &&
          entry.set === lockSet && (entry.wayOH & UIntToOH(lockWay, ways)).orR
      })
    val pendingConflict = refillPending_s4 &&
      !refillPendingOH_s4(i) &&
      refillPendingSet_s4 === lockSet &&
      refillPendingWayOH_s4(lockWay)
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

  val replLockConflictVec = VecInit(storedConflictVec.zip(sameCycleConflictVec).map {
    case (stored, sameCycle) => stored || sameCycle
  })

  // A simultaneous ReplLock always wins its way against ReplRd. Other existing
  // owners keep their earlier reservation and divert a later ReplLock to prefill.
  val rawLockSetMatchS4 = VecInit(io.toDir.map { req =>
    req.ReplLockCandidate && requestSet(req) === s4_set
  })
  val replLockMask_s4 = VecInit((0 until ways).map { w =>
    VecInit(io.toDir.indices.map { i =>
      rawLockSetMatchS4(i) && io.toDir(i).REPL_LOCK_WAY === w.U
    }).asUInt.orR
  }).asUInt

  // The S2 mask can be stale under a back-to-back refill. Always exclude ways
  // that are locked now, independent of the pipeline-captured free-way mask.
  val victimMask_s4 = freeWayMask_s4 & ~currentLockMask_s4 & ~replLockMask_s4 &
    Mux(s4_invalidOnly, invalidVec.asUInt, Fill(ways, true.B))

  val victimWay  = Mux(victimMask_s4(chosenWay), chosenWay, PriorityEncoder(victimMask_s4))
  val replRetry  = s4_valid && s4_isRepl && (!victimMask_s4.orR || s4_replCAMStale)
  s2_replCAMStale := s2_replCAMHit && replRetry && s4_replCAMAlloc && s4_replCAMIndex === s2_replCAMIndex
  s3_replCAMStaleNow := s3_replCAMHit && replRetry && s4_replCAMAlloc && s4_replCAMIndex === s3_replCAMIndex

  val way_s4   = Mux(s4_isRepl, victimWay, Mux(hit_s4, hitWay, 0.U))
  val entry_s4 = dirData_s4(way_s4)
  val metaValid = (s4_isDirRd && hit_s4) || (s4_isRepl && !replRetry)

  // An Invalid entry must never carry client presence: (I, clients!=0) means a live client
  // copy orphaned from the directory (inclusion breach). Readers rely on state==I implying
  // no eviction work -- the REQ vPipe's evict_victim_invalid skip consumes this on ReplRd.
  when (s4_valid && metaValid) {
    assert(!(entry_s4.meta.state === L2Directory.MetaState.I && entry_s4.meta.clients.asUInt.orR),
      "Directory: read response entry is Invalid but carries client presence")
  }

  val updateRefill = s4_valid && s4_isRepl && !replRetry
  val replWen = (s4_valid && s4_isDirRd && hit_s4 && s4_rrip_update) || updateRefill
  val rrip_way_oh = UIntToOH(way_s4, ways)
  val rrip_selected_prefetch = Mux(s4_isRepl, s4_rrip_refill_prefetch, s4_rrip_access_prefetch)
  val rrip_req_type = Cat(s4_origin(way_s4), false.B, rrip_selected_prefetch, s4_isRepl)
  val psel = if (useDRRIP) Some(RegInit(512.U(10.W))) else None
  def rrip_match_a(set: UInt): Bool = {
    val halfSetBits = setBits >> 1
    set(setBits - 1, halfSetBits) === set(setBits - halfSetBits - 1, 0)
  }
  def rrip_match_b(set: UInt): Bool = {
    val halfSetBits = setBits >> 1
    set(setBits - 1, halfSetBits) === (~set(setBits - halfSetBits - 1, 0))
  }
  def rrip_policy_for_set(set: UInt): Bool = {
    if (useDRRIP) {
      Mux(rrip_match_a(set), false.B, Mux(rrip_match_b(set), true.B, psel.get(9)))
    } else {
      false.B
    }
  }
  if (useDRRIP) {
    when(updateRefill && rrip_match_a(s4_set) && !hit_s4 && (psel.get =/= 1023.U)) {
      psel.get := psel.get + 1.U
    }.elsewhen(updateRefill && rrip_match_b(s4_set) && !hit_s4 && (psel.get =/= 0.U)) {
      psel.get := psel.get - 1.U
    }
  }
  val rrip_policy = rrip_policy_for_set(s4_set)
  def releaseNextState(base: UInt, set: UInt, way: UInt, origin: Bool, prefetch: Bool): UInt = {
    if (useRRIPRelease) {
      val reqType = Cat(origin, true.B, prefetch, false.B)
      val wayOH = UIntToOH(way, ways)
      if (useDRRIP) {
        rrip.get.get_next_state(base, wayOH, true.B, false.B, rrip_policy_for_set(set), reqType)
      } else {
        rrip.get.get_next_state(base, wayOH, true.B, false.B, reqType)
      }
    } else {
      0.U(replBits.W)
    }
  }
  val replWriteValid = WireDefault(false.B)
  val replWriteRow = WireDefault(0.U(replBits.W))
  val replWriteSet = WireDefault(0.U(setBits.W))
  val replWriteMask = WireDefault(0.U(ways.W))
  def writeReplBacking(valid: Bool, row: UInt, set: UInt, waymask: UInt): Unit = {
    if (useRRIPSram) {
      replWriteValid := valid
      replWriteRow := row
      replWriteSet := set
      replWriteMask := waymask
    }
  }
  val originWriteValid = WireDefault(false.B)
  val originWriteRow = WireDefault(0.U(ways.W))
  val originWriteSet = WireDefault(0.U(setBits.W))
  val originWriteMask = WireDefault(0.U(ways.W))
  def writeOriginBacking(valid: Bool, row: UInt, set: UInt, waymask: UInt): Unit = {
    if (useOriginSram) {
      originWriteValid := valid
      originWriteRow := row
      originWriteSet := set
      originWriteMask := waymask
    } else {
      when (valid) {
        originFF.get(set) := row
      }
    }
  }

  val replWriteValidLaunch_s1 = RegInit(false.B)
  replWriteValidLaunch_s1 := replWriteValid
  val replWriteRowLaunch_s1 = RegInit(0.U(replBits.W))
  replWriteRowLaunch_s1 := replWriteRow
  val replWriteSetLaunch_s1 = RegInit(0.U(setBits.W))
  replWriteSetLaunch_s1 := replWriteSet
  val replWriteMaskLaunch_s1 = RegInit(0.U(ways.W))
  replWriteMaskLaunch_s1 := replWriteMask
  val originWriteValidLaunch_s1 = RegInit(false.B)
  originWriteValidLaunch_s1 := originWriteValid
  val originWriteRowLaunch_s1 = RegInit(0.U(ways.W))
  originWriteRowLaunch_s1 := originWriteRow
  val originWriteSetLaunch_s1 = RegInit(0.U(setBits.W))
  originWriteSetLaunch_s1 := originWriteSet
  val originWriteMaskLaunch_s1 = RegInit(0.U(ways.W))
  originWriteMaskLaunch_s1 := originWriteMask
  if (useRRIPSram) {
    val lanes = VecInit((0 until ways).map(w => replWriteRowLaunch_s1(2 * w + 1, 2 * w)))
    replSRAM.get.io.w(replWriteValidLaunch_s1, lanes, replWriteSetLaunch_s1, replWriteMaskLaunch_s1)
  }
  if (useOriginSram) {
    val lanes = VecInit((0 until ways).map(w => originWriteRowLaunch_s1(w)))
    originSRAM.get.io.w(originWriteValidLaunch_s1, lanes, originWriteSetLaunch_s1, originWriteMaskLaunch_s1)
  }
  writeLaunchPending := tagWriteValidLaunch_s1 || metaWriteValidLaunch_s1 ||
    replWriteValidLaunch_s1 || originWriteValidLaunch_s1

  assert(!(readLaunchValid_s1 && (tagWriteValidLaunch_s1 || metaWriteValidLaunch_s1)),
    "Directory: single-port tag/meta read/write launch overlap")
  if (useRRIPSram) {
    assert(!(replReadValidLaunch_s1 && replWriteValidLaunch_s1),
      "Directory: single-port replacement read/write launch overlap")
  }
  if (useOriginSram) {
    assert(!(originReadValidLaunch_s1 && originWriteValidLaunch_s1),
      "Directory: single-port origin read/write launch overlap")
  }

  val replNextState = Wire(UInt(replBits.W))
  if (useDRRIP) {
    replNextState := rrip.get.get_next_state(s4_repl, rrip_way_oh, s4_isDirRd, hasInvalid, rrip_policy, rrip_req_type)
  } else if (useRRIP) {
    replNextState := rrip.get.get_next_state(s4_repl, rrip_way_oh, s4_isDirRd, hasInvalid, rrip_req_type)
  } else {
    replNextState := PLRU4.getNextState(s4_repl(PLRU4.nBits - 1, 0), way_s4).pad(replBits)
  }
  val nextOrigin = if (useRRIP) {
    Mux(s4_isDirRd, s4_origin | rrip_way_oh, s4_origin & ~rrip_way_oh)
  } else {
    s4_origin
  }
  // Normal replacement decisions are made at S4; DirRel has its separate
  // commit path below. A CAM-resident update writes the next row into the entry.
  // A nonresident update captures its complete backing bundle for the pending
  // commit stage: ReplRd replaces the full row, while a DirRd hit changes only
  // its selected way. In mixed mode a CAM-resident originFF update remains
  // immediate, while a nonresident update uses the same pending stage as RRPV.
  // A retrying allocating ReplRd invalidates its new entry; a younger stale
  // ReplRd retries, while a DirRd update can fall back to a pending masked write.
  //
  // Same-set S3 and S2 CAM hits consume an older S4 next-state rather than a
  // stale registered snapshot. Both forwarding paths are combinational and add
  // no stall. Entries still allocating in launch/S2/S3/S4 are excluded from
  // zero-owner writeback because their first row is not resolved.
  s3_forwardRepl := Mux(replWen && s4_replCAMUse && s4_set === s3_set &&
    s4_replCAMIndex === s3_replCAMIndex, replNextState, s3_repl_reg)
  s3_forwardOrigin := Mux(replWen && s4_replCAMUse && s4_set === s3_set &&
    s4_replCAMIndex === s3_replCAMIndex, nextOrigin, s3_origin_reg)
  s2_forwardRepl := Mux(replWen && s4_replCAMUse && s4_set === s2_set &&
    s4_replCAMIndex === s2_replCAMIndex, replNextState, s2_repl_reg)
  s2_forwardOrigin := Mux(replWen && s4_replCAMUse && s4_set === s2_set &&
    s4_replCAMIndex === s2_replCAMIndex, nextOrigin, s2_origin_reg)
  directBackingCapture := replWen && useRRIPSram.B && !s4_replCAMUse
  writePending_s4 := directBackingCapture
  if (useRRIPSram) {
    val directWriteMask = Mux(s4_isRepl, Fill(ways, true.B), rrip_way_oh)
    when (directBackingCapture) {
      writePendingSet_s4 := s4_set
      writePendingData_s4 := replNextState
      writePendingOrigin_s4 := nextOrigin
      writePendingMask_s4 := directWriteMask
    }
    writeReplBacking(writePending_s4, writePendingData_s4, writePendingSet_s4, writePendingMask_s4)
    writeOriginBacking(writePending_s4, writePendingOrigin_s4, writePendingSet_s4, writePendingMask_s4)
    when (replWen) {
      when (s4_replCAMUse) {
        writeReplCAMRow(s4_replCAMIndex) { row =>
          row.repl := replNextState
          if (useOriginSram) {
            row.origin.get := nextOrigin
          }
        }
        if (!useOriginSram) {
          writeOriginBacking(true.B, nextOrigin, s4_set, directWriteMask)
        }
      }
    }
    when (s4_valid && s4_isRepl && replRetry && s4_replCAMAlloc) {
      writeReplCAMRow(s4_replCAMIndex) { _.valid := false.B }
      clearReplCAMOwnerMask(s4_replCAMIndex)
    }
  } else {
    when (replWen) {
      replFF.get(s4_set) := replNextState
      if (useRRIP) {
        originFF.get(s4_set) := nextOrigin
      }
    }
  }

  // Every successful CAM-resident allocating ReplRd retains per-TSHR ownership;
  // replCAMOwnerMaskVec tracks the resident row's owned ways. A request
  // hit does not make the allocation lock-free: conflict-hit and prefill flows
  // can select a different way while older metadata is still present. DirRd and
  // DirRel are non-owners. A matching DirWb retires ownership at grant. A final
  // owner also writes the complete RRPV row and, only in full-SRAM mode, origin
  // row and invalidates the entry at that same edge. NeverUnlock suppresses
  // owner retirement as before. Mixed mode needs no origin writeback because
  // originFF is already current. pendClearApply retains the existing clear timing.
  val refillLockAcquire = s4_valid && s4_isRepl && !replRetry
  val replLockVec = VecInit(io.toDir.map(_.ReplLock))
  refillPending_s4 := refillLockAcquire && !replLockVec(s4_tshr)
  when (refillLockAcquire) {
    refillPendingTshr_s4 := s4_tshr(idxW - 1, 0)
    refillPendingOH_s4 := UIntToOH(s4_tshr, nMSHR)
    refillPendingSet_s4 := s4_set
    refillPendingWay_s4 := way_s4
    refillPendingWayOH_s4 := UIntToOH(way_s4, ways)
    refillPendingCAMIndex_s4 := s4_replCAMIndex
    refillPendingCAMOH_s4 := UIntToOH(s4_replCAMIndex, nMSHR)
  }
  val dirWbUnlock = grantDirWb && Mux1H(winDirWbOH, dirWbUnlockVec)
  val dirWbOwnerRetire = dirWbUnlock &&
    blockRefillFaultMode =/= L2DirectoryBlockRefillFaultMode.NeverUnlock.U
  val dirWbFinal = grantDirWb &&
    blockRefillFaultMode =/= L2DirectoryBlockRefillFaultMode.NeverUnlock.U &&
    dirWbSelectedFinal
  val dirWbOwnerRowOH = VecInit((0 until nMSHR).map { rowIndex =>
    balancedOr(io.toDir.indices.map { i =>
      winDirWbOH(i) && dirWbUnlockVec(i) && dirWbOwnerRowOHVec(i)(rowIndex)
    })
  }).asUInt
  pendClearApply := pendClearValid &&
    blockRefillFaultMode =/= L2DirectoryBlockRefillFaultMode.NeverUnlock.U
  if (useRRIPSram) {
    for (i <- 0 until nMSHR) {
      val increment = refillLockAcquire && s4_replCAMUse && s4_replCAMIndex === i.U
      val decrement = dirWbOwnerRetire && dirWbOwnerRowOH(i)
      val acquireMask = Mux(increment, UIntToOH(way_s4, ways), 0.U(ways.W))
      val retireMask = Mux(decrement, effectiveLockTable(winDirWb).wayOH, 0.U(ways.W))
      val sameWayHandoff = decrement && (retireMask & acquireMask).orR
      replCAMOwnerMaskRows(i) := (replCAMOwnerMaskRows(i) & ~retireMask) | acquireMask
      assert(!(increment && (replCAMOwnerMaskVec(i) & acquireMask).orR && !sameWayHandoff),
        "Directory: refill owner way acquired twice")
      assert(!decrement || (replCAMOwnerMaskVec(i) & retireMask).orR,
        "Directory: refill owner mask underflow")
      assert(replCAMOwnerMaskVec(i) === expectedOwnerMaskVec(i),
        "Directory: registered owner mask differs from lock-derived ownership")
    }
  }

  if (useRRIPSram) {
    val replCAMSetAllocBusyBits = VecInit(replCAM.get.indices.map { rowIndex =>
      readLaunchValid_s1 && readLaunchReplCAMAlloc_s1 && readLaunchSet_s1 === replCAM.get(rowIndex).set
    }).asUInt
    def allocInFlight(index: UInt): Bool =
      replCAMSetAllocBusyBits(index.pad(idxW)) ||
      (s2_valid && s2_replCAMAlloc && s2_replCAMIndex === index) ||
      (s3_valid && s3_replCAMAlloc && s3_replCAMIndex === index) ||
      (s4_valid && s4_replCAMAlloc && s4_replCAMIndex === index)
    def commitSafe(index: UInt, set: UInt): Bool =
      !directBackingWen && !writeLaunchPending && !replReadDemand_s1 && !allocInFlight(index) &&
        !(readLaunchValid_s1 && readLaunchSet_s1 === set) &&
        !(originReadValidLaunch_s1 && originReadSetLaunch_s1 === set) &&
        !(originReadResponseValid_s1 && originReadSetLaunch_s1 === set) &&
        !(s2_valid && s2_set === set) && !(s3_valid && s3_set === set) &&
        !(s4_valid && s4_set === set) && !relAnyActive

    val replCAMCommitSafeBits = VecInit((0 until nMSHR).map { camIndex =>
      commitSafe(camIndex.U, replCAM.get(camIndex).set)
    }).asUInt

    // Evaluate every current hazard per CAM row and share it between final
    // blocking and optional commit. The direct row handles avoid dynamic reads.
    val dirWbCommitBlockedVec = VecInit(io.toDir.indices.map { i =>
      dirWbFinalVec(i) && !(dirWbOwnerRowOHVec(i) & replCAMCommitSafeBits).orR
    })
    val dirWbRebindBlocked = balancedOr(io.toDir.indices.map { i =>
      winDirWbOH(i) && dirWbUnlockVec(i) && (dirWbOwnerRowOHVec(i) & replCAMSetAllocBusyBits).orR
    })
    dirWbCommitBlocked := dirWbRebindBlocked ||
      (blockRefillFaultMode =/= L2DirectoryBlockRefillFaultMode.NeverUnlock.U &&
      balancedOr(io.toDir.indices.map { i =>
        winDirWbOH(i) && dirWbCommitBlockedVec(i)
      }))

    val zeroOwnerCandidates = VecInit((0 until nMSHR).map { i =>
      replCAM.get(i).valid && !allocInFlight(i.U) && replCAMOwnerMaskVec(i) === 0.U
    }).asUInt
    // Optional zero-owner writeback is a background activity. Required final-owner
    // commits retain their DirWb slot; optional work never suppresses normal traffic.
    val optionalCommit = !anyNormal && !dirRelClassPending && !pipelineBusy && zeroOwnerCandidates.orR
    val optionalCommitIndexOH = PriorityEncoderOH(zeroOwnerCandidates)
    val optionalCommitSafe = (optionalCommitIndexOH & replCAMCommitSafeBits).orR

    val finalCommitIndexOH = dirWbOwnerRowOH
    val finalCommitSet = effectiveLockTable(winDirWb).set
    val finalCommitRepl = balancedOneHotMux(
      dirWbOwnerRowOH,
      VecInit(replCAM.get.map(_.repl)).toSeq
    )
    val finalCommitOrigin = if (useOriginSram) {
      balancedOneHotMux(
        dirWbOwnerRowOH,
        VecInit(replCAM.get.map(_.origin.get)).toSeq
      )
    } else {
      0.U(ways.W)
    }
    val optionalCommitSet = balancedOneHotMux(
      optionalCommitIndexOH,
      VecInit(replCAM.get.map(_.set)).toSeq
    )
    val optionalCommitRepl = balancedOneHotMux(
      optionalCommitIndexOH,
      VecInit(replCAM.get.map(_.repl)).toSeq
    )
    val optionalCommitOrigin = if (useOriginSram) {
      balancedOneHotMux(
        optionalCommitIndexOH,
        VecInit(replCAM.get.map(_.origin.get)).toSeq
      )
    } else {
      0.U(ways.W)
    }
    val commitIndexOH = Mux(dirWbFinal, finalCommitIndexOH, optionalCommitIndexOH)
    val commitSet = Mux(dirWbFinal, finalCommitSet, optionalCommitSet)
    val commitRepl = Mux(dirWbFinal, finalCommitRepl, optionalCommitRepl)
    val commitOrigin = Mux(dirWbFinal, finalCommitOrigin, optionalCommitOrigin)

    // A required final-owner commit takes priority over an unrelated zero-owner
    // candidate. Optional writeback uses only idle Directory slots and is skipped
    // whenever its backing or pipeline hazards are not clear.
    replCAMCommitFire := dirWbFinal || (optionalCommit && optionalCommitSafe)
    when (dirWbFinal) {
      assert(replCAMCommitFire, "final-owner DirWb grant without its CAM commit")
    }
    assert(!(dirRelCommitFire && replCAMCommitFire),
      "DirRel commit overlapped a DirWb CAM commit")
    when (replCAMCommitFire) {
      writeReplBacking(true.B, commitRepl, commitSet, Fill(ways, true.B))
      if (useOriginSram) {
        writeOriginBacking(true.B, commitOrigin, commitSet, Fill(ways, true.B))
      }
      for (camIndex <- 0 until nMSHR) {
        when (commitIndexOH(camIndex)) {
          replCAMRows.get(camIndex).valid := false.B
          replCAMOwnerMaskRows(camIndex) := 0.U
        }
      }
    }
  }

  // DirRel rechecks CAM residency at commit instead of relying only on the R
  // snapshot. In the SRAM backend, a hit updates the shared row without
  // acquiring ownership. A CAM miss performs selected-way backing writes and
  // never allocates an entry; relBase is zero and no RRPV SRAM read is performed.
  // Full-SRAM mode uses the origin row read at R on a miss, while mixed mode
  // accesses originFF directly. Full-FF mode updates replFF/originFF directly.
  // DirRel never reads Tag/Meta, regardless of the backend or CAM residency.
  val relCommitCAMIndex = if (paramL2.dirRelSingleCycle) dirRelCAMIndex else relCAMIndex
  val relCommitRow = if (useRRIPSram) {
    replCAM.get(relCommitCAMIndex)
  } else {
    0.U.asTypeOf(new L2Directory.ReplCAMEntry(replBits, useOriginSram))
  }
  val relCommitReplCAMHitNow = relCommitRow.valid && relCommitRow.set === relCommitSet
  val relCommitReplCAMIndexNow = relCommitCAMIndex
  relOriginBackingCommit := dirRelCommitFire && useOriginSram.B && !relCommitReplCAMHitNow
  when (dirRelCommitFire && !relCommitReplCAMHitNow) {
    assert(!replCAMMatch(relCommitSet).orR,
      "Directory: DirRel commit lost a matching CAM row")
  }
  val relOriginBacking = if (useOriginSram) {
    Mux(relOriginHoldValid.get, relOriginHold.get, originSramRead_s2.get)
  } else {
    originFF.get(relCommitSet)
  }
  val relReplCAMOrigin = if (useOriginSram) replCAM.get(relCommitReplCAMIndexNow).origin.get else 0.U(ways.W)
  val relOrigin = if (useRRIPSram) {
    Mux(relCommitReplCAMHitNow && useOriginSram.B, relReplCAMOrigin(relCommitWay), relOriginBacking(relCommitWay))
  } else {
    originFF.get(relCommitSet)(relCommitWay)
  }
  val relBase = if (useRRIPSram) {
    Mux(relCommitReplCAMHitNow, replCAM.get(relCommitReplCAMIndexNow).repl, 0.U(replBits.W))
  } else {
    replFF.get(relCommitSet)
  }
  val relOriginBase = if (useRRIPSram) {
    Mux(relCommitReplCAMHitNow && useOriginSram.B, relReplCAMOrigin, relOriginBacking)
  } else {
    originFF.get(relCommitSet)
  }
  // Local-invalid releases explicitly assume meta.prefetch=0. DirRel never
  // reads Tag or meta arrays to recover provenance; valid-local uses the
  // acceptance-time TSHR-local value captured by the proxy.
  val relPrefetchValue = Mux(relCommitLocalValid, relCommitPrefetch, false.B)
  val relNextState = releaseNextState(relBase, relCommitSet, relCommitWay, relOrigin, relPrefetchValue)
  val relNextOrigin = relOriginBase | UIntToOH(relCommitWay, ways)
  when (dirRelCommitFire) {
    if (useRRIPSram) {
      when (relCommitReplCAMHitNow) {
        writeReplCAMRow(relCommitReplCAMIndexNow) { _.repl := relNextState }
      }.otherwise {
        writeReplBacking(true.B, relNextState, relCommitSet, UIntToOH(relCommitWay, ways))
      }
      if (useOriginSram) {
        when (relCommitReplCAMHitNow) {
          writeReplCAMRow(relCommitReplCAMIndexNow) { _.origin.get := relNextOrigin }
        }.otherwise {
          writeOriginBacking(true.B, relNextOrigin, relCommitSet, UIntToOH(relCommitWay, ways))
        }
      } else {
        originFF.get(relCommitSet) := relNextOrigin
      }
    } else {
      replFF.get(relCommitSet) := relNextState
      if (useRRIP) {
        originFF.get(relCommitSet) := relNextOrigin
      }
    }
    if (twoEntryDirRel) {
      relActive := rel2Promote
      when (rel2Promote) {
        relSet := rel2Set.get
        relWay := rel2Way.get
        relTshr := rel2Tshr.get
        relCAMIndex := rel2CAMIndex.get
        relLocalValid := rel2LocalValid.get
        relPrefetch := rel2Prefetch.get
        relReplCAMHit := rel2ReplCAMHit.get
        relOriginReadIssued.get := rel2OriginReadIssued.get
        relOriginHold.get := rel2OriginHold.get
        relOriginHoldValid.get := rel2OriginHoldValid.get
      }
      rel2Valid.get := false.B
    } else {
      relActive := false.B
    }
  }
  if (twoEntryDirRel) {
    assert(!(rel2Active && !relActive), "Directory: younger DirRel entry has no older head")
  }

  if (useDirRelQueue) {
    relQEnqueueFire := relQEnqueueRequested && !dirRelCommitFire
    when (relQEnqueueFire) {
      val request = relQEnqueueReq.get
      val entry = relQ.get(relQEnqueueIndex)
      entry.state := relQWaitingState
      entry.age := PopCount(relQAllocated)
      entry.tshr := request.TSHRID
      entry.set := requestSet(request)
      entry.way := request.WAY(wayBits - 1, 0)
      entry.localValid := request.RRIP_LOCAL_VALID
      entry.prefetch := request.META.prefetch
      entry.camHit := replCAMMatch(requestSet(request)).orR
      entry.camIndex := oneHotToIndex(replCAMMatch(requestSet(request)), nMSHR)
    }
    for (i <- 0 until dirRelQueueDepth) {
      when (relQSelectOH(i) && dirRelGrantFirst) {
        relQ.get(i).state := relQHeadState
      }
      when (relQSelectOH(i) && dirRelGrantSecond) {
        relQ.get(i).state := relQSecondState
      }
    }
    when (relActive && relConflict) {
      for (i <- 0 until dirRelQueueDepth) {
        when (relQ.get(i).state === relQHeadState || relQ.get(i).state === relQSecondState) {
          relQ.get(i).state := relQWaitingState
          when ((relQ.get(i).state === relQHeadState && relReplCAMCommitConflict) ||
            (relQ.get(i).state === relQSecondState && rel2CAMConflict)) {
            relQ.get(i).camHit := false.B
          }
        }
      }
    }
    if (twoEntryDirRel) {
      when (rel2Active && rel2Conflict) {
        for (i <- 0 until dirRelQueueDepth) {
          when (relQ.get(i).state === relQSecondState) {
            relQ.get(i).state := relQWaitingState
            when (rel2CAMConflict) {
              relQ.get(i).camHit := false.B
            }
          }
        }
      }
    }
    when (dirRelCommitFire) {
      for (i <- 0 until dirRelQueueDepth) {
        val entry = relQ.get(i)
        when (entry.state === relQHeadState) {
          entry.state := relQEmpty
          entry.age := 0.U
        }.elsewhen (entry.state =/= relQEmpty) {
          entry.age := entry.age - 1.U
          when (entry.state === relQSecondState) {
            entry.state := Mux(rel2Active && rel2Conflict, relQWaitingState, relQHeadState)
          }
        }
      }
    }

    assert(PopCount(relQSelectOH) <= 1.U, "Directory: DirRel queue selection is not one-hot")
    when (dirRelGrant) {
      assert(PopCount(relQSelectOH) === 1.U, "Directory: DirRel queue grant without a selected entry")
    }
    when (dirRelGrantFirst) {
      assert(relQSelected.get.age === 0.U, "Directory: first DirRel admission did not select age zero")
    }
    when (dirRelGrantSecond) {
      assert(relQSelected.get.age === 1.U, "Directory: second DirRel admission did not select age one")
    }
    when (relQEnqueueFire) {
      assert(PopCount(relQEnqueueOH) === 1.U, "Directory: DirRel queue enqueue is not one-hot")
      assert(relQFree(relQEnqueueIndex), "Directory: DirRel queue allocated an occupied entry")
      when (dirRelGrant) {
        assert(!(relQSelectOH & UIntToOH(relQEnqueueIndex, dirRelQueueDepth)).orR,
          "Directory: DirRel queue granted the entry enqueued in the same cycle")
      }
    }
    when (dirRelCommitFire) {
      assert(!relQEnqueueFire, "Directory: DirRel queue enqueue overlapped actual W")
      assert(balancedOr(relQ.get.map(entry =>
        entry.state === relQHeadState && entry.tshr === relTshr &&
          entry.set === relSet && entry.way === relWay)),
        "Directory: DirRel W payload did not come from a pre-allocated head entry")
    }
    assert(PopCount(relQ.get.map(_.state === relQHeadState)) === relActive,
      "Directory: DirRel queue head state disagrees with active head")
    assert(PopCount(relQ.get.map(_.state === relQSecondState)) === rel2Active,
      "Directory: DirRel queue second state disagrees with active second")
    for (i <- 0 until dirRelQueueDepth) {
      if (!twoEntryDirRel) {
        assert(relQ.get(i).state =/= relQSecondState,
          "Directory: P1 DirRel queue contains a second entry")
      }
      for (j <- i + 1 until dirRelQueueDepth) {
        when (relQ.get(i).state =/= relQEmpty && relQ.get(j).state =/= relQEmpty) {
          assert(relQ.get(i).age =/= relQ.get(j).age,
            "Directory: DirRel queue contains duplicate arrival ages")
          assert(relQ.get(i).tshr =/= relQ.get(j).tshr,
            "Directory: DirRel queue contains duplicate TSHR IDs")
        }
      }
    }
  }

  if (useRRIPSram) {
    // Matching DirRel commits and unlocking DirWb operations are already blocked
    // while these registered handles update.
    when (readLaunchValid_s1 && readLaunchReplCAMAlloc_s1) {
      when (relActive && relSet === readLaunchSet_s1) {
        relCAMIndex := readLaunchReplCAMIndex_s1
      }
      when (refillPending_s4 && refillPendingSet_s4 === readLaunchSet_s1) {
        refillPendingCAMIndex_s4 := readLaunchReplCAMIndex_s1
        refillPendingCAMOH_s4 := UIntToOH(readLaunchReplCAMIndex_s1, nMSHR)
      }
      if (twoEntryDirRel) {
        when (rel2Active && rel2SetValue === readLaunchSet_s1) {
          rel2CAMIndex.get := readLaunchReplCAMIndex_s1
        }
      }
      if (useDirRelQueue) {
        for (entry <- relQ.get) {
          when (entry.state =/= relQEmpty && entry.set === readLaunchSet_s1) {
            entry.camIndex := readLaunchReplCAMIndex_s1
          }
        }
      }
      for (lock <- lockTableRows) {
        when (lock.valid && lock.set === readLaunchSet_s1) {
          lock.camIndex := readLaunchReplCAMIndex_s1
          lock.camOH := UIntToOH(readLaunchReplCAMIndex_s1, nMSHR)
        }
      }
    }
  }

  val dirRelFire = dirRelCommitFire && useRRIPRelease.B

  // Legacy delayed-clear structure. Ordinary refill and hit-hold releases now
  // clear directly at the DirWb commit, so pendClearValid remains deasserted.
  when(pendClearValid) {
    pendClearValid := false.B
  }

  when(refillLockAcquire) {
    // Keep this acquisition identical to retained CAM ownership: every
    // allocating replacement reserves its way before the fill commits, even
    // when the request hits an older valid entry. A TSHR may only (re)take its
    // slot once the previous lock is gone; the
    // slot being vacated at this same edge counts as available
    val selfClearing = pendClearApply && pendClearIdx === s4_tshr(idxW - 1, 0)
    assert(!effectiveLockTable(s4_tshr).valid || selfClearing,
      "Directory: TSHR took a second refill lock while one is still held")
    assert(!VecInit(effectiveLockTable.map(e => e.valid && e.set === s4_set && e.wayOH(way_s4))).asUInt.orR,
      "Directory: double refill lock on (set,way)")
  }

  // Release at the owner's fill-commit DirWb grant: ownership is structural
  // per TSHR and exact set/way. A non-owner or meta-only write never releases.
  // An older refill may still retire replCAM ownership after a same-slot
  // hit-hold handoff, but must not clear the new hold.
  val dirWbHitLockReleaseVec = VecInit(io.toDir.zipWithIndex.map { case (req, i) =>
    val lock = effectiveLockTable(i)
    req.REPL_LOCK_RELEASE && lock.valid && lock.hitHold &&
      lock.set === requestSet(req) && (lock.wayOH & UIntToOH(req.REPL_LOCK_WAY, ways)).orR
  })
  val dirWbHitLockRelease = grantDirWb && Mux1H(winDirWbOH, dirWbHitLockReleaseVec)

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
    val selfClearing = pendClearApply && pendClearIdx === i.U
    val selfCompatible = !effectiveLockTable(i).valid || selfClearing ||
                         !effectiveLockTable(i).hitHold &&
                         effectiveLockTable(i).set === lockSet &&
                         (effectiveLockTable(i).wayOH & UIntToOH(lockWay, ways)).orR

    when (req.ReplLock) {
      assert(!replLockConflictVec(i), "Directory: ReplLock conflict was not diverted to prefill")
      assert(selfCompatible, "Directory: ReplLock overwrote incompatible TSHR ownership")
      // Cancel both an older pending clear and a clear scheduled by this
      // cycle's old refill release, so handoff has no unlocked interval.
      when ((pendClearValid && pendClearIdx === i.U) ||
            ((dirWbUnlock || dirWbHitLockRelease) && winDirWb === i.U)) {
        pendClearValid := false.B
      }
    }
  }

  lockTableRows.zipWithIndex.foreach { case (lock, i) =>
    val legacyClear = pendClearValid && pendClearIdx === i.U &&
      (blockRefillFaultMode =/= L2DirectoryBlockRefillFaultMode.NeverUnlock.U)
    val refillThisEntry = refillThisEntryVec(i)
    val refillAcquireThisEntry = refillLockAcquire && s4_tshr(idxW - 1, 0) === i.U
    val wbUnlockThisEntry = grantDirWb && winDirWbOH(i) &&
      dirWbUnlockVec(i) && !effectiveLockTable(i).hitHold
    val hitReleaseThisEntry = grantDirWb && winDirWbOH(i) &&
      dirWbHitLockReleaseVec(i)

    when(legacyClear) {
      lock.valid := false.B
    }

    when(refillThisEntry) {
      lock.valid := true.B
      lock.set := refillPendingSet_s4
      lock.way := refillPendingWay_s4
      lock.wayOH := refillPendingWayOH_s4
      lock.camIndex := refillPendingCAMIndex_s4
      lock.camOH := refillPendingCAMOH_s4
      lock.hitHold := false.B
    }

    when(wbUnlockThisEntry || hitReleaseThisEntry) {
      lock.valid := false.B
    }

    when(dirWbOwnerRetire && winDirWbOH(i)) {
      lock.refillOwned := false.B
    }
    when(refillAcquireThisEntry) {
      lock.refillOwned := s4_replCAMUse
    }

    when(io.toDir(i).ReplLock) {
      lock.valid := true.B
      lock.set := requestSet(io.toDir(i))
      lock.way := io.toDir(i).REPL_LOCK_WAY
      lock.wayOH := UIntToOH(io.toDir(i).REPL_LOCK_WAY, ways)
      lock.camIndex := dirWbReplCAMIndexVec(i)
      lock.camOH := UIntToOH(dirWbReplCAMIndexVec(i), nMSHR)
      lock.hitHold := true.B
    }
  }

  effectiveLockTable.zipWithIndex.foreach { case (e, i) =>
    assert(!(e.valid && io.tshrIdle(i)),
      s"Directory: blockRefill leaked after owner MSHR retired at TSHR $i")
  }

  if (enableDirPlruProbe) {
    io.debugRrip.get.valid := replWen
    io.debugRrip.get.set := s4_set
    io.debugRrip.get.state := Mux(replWen, replNextState, s4_repl)
    io.debugRrip.get.s4Valid := s4_valid
    io.debugRrip.get.s4Tshr := s4_tshr
    io.debugRrip.get.s4IsDirRd := s4_isDirRd
    io.debugRrip.get.s4IsRepl := s4_isRepl
    io.debugRrip.get.wayS4 := way_s4
    io.debugRrip.get.s4Rrip := s4_repl
    io.debugRrip.get.currentSetRrip := s4_repl
    for (i <- 0 until nMSHR) {
      if (useRRIPSram) {
        io.debugReplCAM.get(i).valid := replCAM.get(i).valid
        io.debugReplCAM.get(i).set := replCAM.get(i).set
        io.debugReplCAM.get(i).repl := replCAM.get(i).repl
        io.debugReplCAM.get(i).ownerCount := PopCount(replCAMOwnerMaskVec(i))
        if (useOriginSram) {
          io.debugReplCAM.get(i).origin.get := replCAM.get(i).origin.get
        } else {
          io.debugReplCAM.get(i).origin.get := originFF.get(replCAM.get(i).set)
        }
      } else {
        io.debugReplCAM.get(i) := 0.U.asTypeOf(io.debugReplCAM.get(i))
      }
    }
    io.debugRetry.get.replStall := replStall
    io.debugRetry.get.s2Valid := s2_valid
    io.debugRetry.get.s2Tshr := s2_tshr
    io.debugRetry.get.s2IsDirRd := s2_isDirRd
    io.debugRetry.get.s2IsRepl := s2_isRepl
    io.debugRetry.get.s2Set := s2_set
    io.debugRetry.get.s4Valid := s4_valid
    io.debugRetry.get.s4Tshr := s4_tshr
    io.debugRetry.get.s4IsDirRd := s4_isDirRd
    io.debugRetry.get.s4IsRepl := s4_isRepl
    io.debugRetry.get.s4Set := s4_set
    io.debugRetry.get.hasInvalid := hasInvalid
    io.debugRetry.get.invalidWay := invalidWay
    io.debugRetry.get.hitWay := hitWay
    io.debugRetry.get.replWay := replWay
    io.debugRetry.get.chosenWay := chosenWay
    io.debugRetry.get.victimWay := victimWay
    io.debugRetry.get.blockRefillMaskS2 := blockRefillMask_s2
    io.debugRetry.get.freeWayMaskS4 := freeWayMask_s4
    io.debugRetry.get.dirWbDone := grantDirWb
    io.debugRetry.get.dirWbDoneSet := reqSet
    io.debugRetry.get.dirWbDoneWay := winReq.WAY(wayBits - 1, 0)
    // re-synthesized per-(set,way) view of the CAM lock table (probe-only, default off)
    io.debugRetry.get.blockRefillLocked := VecInit((0 until sets).map { s =>
      VecInit((0 until ways).map { w =>
        VecInit(effectiveLockTable.map(e => e.valid && e.set === s.U && e.wayOH(w))).asUInt.orR
      }).asUInt
    })
    io.debugRetry.get.ageWb := ageWb
    io.debugRetry.get.ageRd := ageRd
    io.debugRetry.get.rrReplRd := (nMSHR - 1).U - PopCount(rrReplRdUpper)
    io.debugRetry.get.rrDirWb := (nMSHR - 1).U - PopCount(rrDirWbUpper)
    io.debugRetry.get.rrDirRd := (nMSHR - 1).U - PopCount(rrDirRdUpper)
    io.debugRetry.get.replRegs := replFF.getOrElse(VecInit(Seq.fill(sets)(0.U(replBits.W))))
    io.debugRetry.get.originRegs := originFF.getOrElse(VecInit(Seq.fill(sets)(0.U(ways.W))))
    io.debugRetry.get.psel := psel.getOrElse(0.U)
    val dirRelDebug = io.debugRetry.get.dirRelScheduling
    dirRelDebug.grant := dirRelGrant
    dirRelDebug.active := relActive
    dirRelDebug.commit := dirRelCommitFire
    dirRelDebug.wait_cycles := dirRelWait
    dirRelDebug.retry := dirRelRetry
    dirRelDebug.block_normal := dirRelBlockNormal
    dirRelDebug.block_pipeline := dirRelBlockPipeline
    dirRelDebug.block_conflict := dirRelBlockConflict
    dirRelDebug.block_cam_commit := dirRelBlockCAMCommit
    dirRelDebug.block_backing := dirRelBlockBacking
    dirRelDebug.normal_block := normalBlockDirRel
    dirRelDebug.dir_rd_block := dirRdBlockDirRel
    dirRelDebug.dir_wb_block := dirWbBlockDirRel
    dirRelDebug.repl_rd_block := replRdBlockDirRel
    dirRelDebug.normal_block_winning := normalBlockDirRelWinning
    dirRelDebug.dir_rd_block_winning := dirRdBlockDirRelWinning
    dirRelDebug.dir_wb_block_winning := dirWbBlockDirRelWinning
    dirRelDebug.repl_rd_block_winning := replRdBlockDirRelWinning
    dirRelDebug.normal_block_inflight := normalBlockDirRelInflight
    dirRelDebug.dir_rd_block_inflight := dirRdBlockDirRelInflight
    dirRelDebug.dir_wb_block_inflight := dirWbBlockDirRelInflight
    dirRelDebug.repl_rd_block_inflight := replRdBlockDirRelInflight
    dirRelDebug.initialized := !initActive
    dirRelDebug.commit_set := relCommitSet
    dirRelDebug.commit_way := relCommitWay
    dirRelDebug.commit_tshr := relCommitTshr
    dirRelDebug.commit_local_valid := relCommitLocalValid
    dirRelDebug.commit_prefetch := relCommitPrefetch
    dirRelDebug.commit_base := relBase
    dirRelDebug.commit_origin_base := relOriginBase
    dirRelDebug.commit_next_state := relNextState
    dirRelDebug.commit_next_origin := relNextOrigin
    dirRelDebug.commit_cam_hit := relCommitReplCAMHitNow
    dirRelDebug.repl_write_valid := replWriteValid
    dirRelDebug.repl_write_row := replWriteRow
    dirRelDebug.repl_write_set := replWriteSet
    dirRelDebug.repl_write_mask := replWriteMask
    dirRelDebug.origin_write_valid := originWriteValid
    dirRelDebug.origin_write_row := originWriteRow
    dirRelDebug.origin_write_set := originWriteSet
    dirRelDebug.origin_write_mask := originWriteMask
    dirRelDebug.tag_write_valid := tagWriteValid
    dirRelDebug.meta_write_valid := metaWriteValid
    dirRelDebug.meta_write_mask := dirWriteMetaMask
    dirRelDebug.origin_launch := originReadRelLaunch_s1
    dirRelDebug.origin_response := originReadRelResponseValid_s1
    dirRelDebug.origin_issued := relOriginReadIssued.getOrElse(false.B)
    dirRelDebug.origin_hold_valid := relOriginHoldValid.getOrElse(false.B)
    dirRelDebug.grant_tshr := dirRelReq.TSHRID
    dirRelDebug.grant_set := dirRelSet
    dirRelDebug.grant_second := dirRelGrantSecond
    dirRelDebug.queue_valid := Cat(rel2Active, relActive)
    dirRelDebug.queue_origin_issued := Cat(
      rel2OriginReadIssued.getOrElse(false.B), relOriginReadIssued.getOrElse(false.B))
    dirRelDebug.queue_origin_hold_valid := Cat(
      rel2OriginHoldValid.getOrElse(false.B), relOriginHoldValid.getOrElse(false.B))
    dirRelDebug.second_retry := rel2Active && rel2Conflict
    dirRelDebug.origin_second_launch := originReadRelSecondLaunch_s1
    dirRelDebug.origin_second_response := originReadRelSecondResponse_s1
    dirRelDebug.normal_grant := anyGrant
    dirRelDebug.normal_grant_tshr := winReq.TSHRID
    dirRelDebug.normal_grant_repl := grantReplRd
    dirRelDebug.normal_grant_dir_rd := grantDirRd
    dirRelDebug.normal_grant_dir_wb := grantDirWb
    dirRelDebug.meta_write_prefetch := dirWriteEntry.meta.prefetch
    dirRelDebug.head_retry := relActive && relConflict
    dirRelDebug.relq_enqueue := relQEnqueueFire
    dirRelDebug.relq_enqueue_tshr := relQEnqueueReq.map(_.TSHRID).getOrElse(0.U(mshrIndexWidth.W))
    dirRelDebug.relq_full := relQFull
    dirRelDebug.relq_full_stall := relQFullStall
    dirRelDebug.relq_enqueue_limited := relQEnqueueLimited
    dirRelDebug.relq_w_block := relQEnqueueRequested && !relQEnqueueFire
    dirRelDebug.relq_occupancy := relQOccupancy
    dirRelDebug.relq_states := relQStatesDebug
    dirRelDebug.relq_ages := relQAgesDebug
    dirRelDebug.relq_early_mode := earlyDirRelQueueRelease.B
    dirRelDebug.relq_early_ack := earlyDirRelQueueRelease.B && relQEnqueueFire
    dirRelDebug.relq_duplicate_stall := relQDuplicateStall
    dirRelDebug.relq_normal_set_block := relQEarlyNormalBlock
  }


  // ══════════════════════════════════════════════════════════════════
  // Response (one-to-one per TSHR)
  // ══════════════════════════════════════════════════════════════════
  io.fromDir.zipWithIndex.foreach { case (o, i) =>
    o.TSHRID         := i.U
    o.META           := 0.U.asTypeOf(new L2Directory.MetaReadResult)
    o.REPL           := 0.U.asTypeOf(new L2Directory.ReplReadResult)
    o.DirRdArbComp   := false.B
    o.DirRdResp      := false.B
    o.DirWbArbComp   := false.B
    o.ReplRdArbComp  := false.B
    o.ReplRdResp     := false.B
    o.ReplRdRetryAck := false.B
    o.DirRelArbComp  := false.B
    o.ReplLockConflict := replLockConflictVec(i)
  }

  // ArbComp — combinational at grant cycle (N) for all three operations.
  // For DirWb the write lands at the edge ending the grant cycle; any access
  // granted from cycle N+1 on observes it, so no delayed completion is needed.
  // ArbComp remains combinational at grant for all three operations.
  for (i <- 0 until nMSHR) {
    io.fromDir(i).DirRdArbComp := grantDirRd && winDirRdOH(i)
    io.fromDir(i).ReplRdArbComp := grantReplRd && winReplRdOH(i)
    io.fromDir(i).DirWbArbComp := grantDirWb && winDirWbOH(i)
  }
  // W-only mode completes at actual W. Early queue mode acknowledges only the
  // enqueue edge, directly to the selected requester, and sends no response at W.
  when(dirRelCommitFire && !earlyDirRelQueueRelease.B) {
    io.fromDir(relCommitTshr(idxW - 1, 0)).DirRelArbComp := true.B
  }
  if (useDirRelQueue) {
    for (i <- 0 until nMSHR) {
      when (earlyDirRelQueueRelease.B && relQEnqueueFire && relQEnqueueOH(i)) {
        assert(io.toDir(i).TSHRID === i.U,
          "Directory: early DirRel acknowledgment crossed the one-to-one TSHR route")
        io.fromDir(i).DirRelArbComp := true.B
      }
    }
  }

  // Resp at S4 — routed one-to-one to the originating TSHR
  when(s4_valid) {
    val o = io.fromDir(s4_tshr)
    val dirRdEntry_s4 = dirData_s4(Mux(hit_s4, hitWay, 0.U))
    when (s4_isDirRd && hit_s4) {
      o.META.state := dirRdEntry_s4.meta.state
      o.META.dirty := dirRdEntry_s4.meta.dirty
      o.META.clients := dirRdEntry_s4.meta.clients
      o.META.alias := dirRdEntry_s4.meta.alias
      o.META.prefetch := dirRdEntry_s4.meta.prefetch
      o.META.way := hitWay
      o.META.hit := true.B
    }
    when(s4_isRepl) {
      o.ReplRdResp := !replRetry
      o.ReplRdRetryAck := replRetry
      when(!replRetry) {
        o.REPL.paddr := Cat(entry_s4.tag, s4_set, 0.U(offsetBits.W))
        o.REPL.way := way_s4
        o.REPL.meta := entry_s4.meta
      }
    }.otherwise {
      o.DirRdResp := true.B
    }
  }

  // ══════════════════════════════════════════════════════════════════
  // Assertions
  // ══════════════════════════════════════════════════════════════════
  io.toDir.zipWithIndex.foreach { case (req, i) =>
    assert(PopCount(Seq(req.ReplRd, req.DirRd, req.DirWb, req.DirRel)) <= 1.U,
      s"Directory: TSHR $i asserts multiple op types")
  }
  assert(PopCount(Seq(grantReplRd, grantDirWb, grantDirRd)) <= 1.U,
    "Directory: multiple grants in one cycle")
  assert(!(grantReplRd && replStall),
    "Directory: ReplRd granted while replStall (replacement-state hazard)")
  assert(!(grantDirRd && !useRRIPSram.B && replStall),
    "Directory: full-FF DirRd granted while replStall (replacement-state hazard)")
  // Functional requests ARE allowed at the directory ports during the power-on
  // init sweep; they are masked out of arbitration (anyReplRd/anyDirWb/anyDirRd
  // are qualified with !initActive) and simply wait until the sweep completes.
  // The invariant is that no functional request is ever arbitrated during init.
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
  XSPerfAccumulate("grant_dirRd",   grantDirRd)
  XSPerfAccumulate("grant_replRd",  grantReplRd)
  XSPerfAccumulate("grant_dirWb",   grantDirWb)
  XSPerfAccumulate("grant_dirRel",  dirRelGrant)
  XSPerfAccumulate("replStall",     replStall)
  XSPerfAccumulate("replRetry",     replRetry)
  XSPerfAccumulate("blockRefill_locked", PopCount(effectiveLockTable.map(_.valid)))
  XSPerfAccumulate("dirRd_hit",     s4_valid && s4_isDirRd && hit_s4)
  XSPerfAccumulate("dirRd_miss",    s4_valid && s4_isDirRd && !hit_s4)
  XSPerfAccumulate("repl_upd",      replWen)
  XSPerfAccumulate("repl_rel_upd",     dirRelFire)
  XSPerfAccumulate("dir_init_active", initActive)
  XSPerfAccumulate("starve_wb",     wbStarved)
  XSPerfAccumulate("starve_rd",     rdStarved)
  // Cycles a pending/active DirRel cannot advance at R or W; init-masked and disabled paths are excluded.
  XSPerfAccumulate("dirRel_wait", dirRelWait)
  // Retry events aborted by relConflict after two-cycle R; single-cycle grants and successful W commits never count.
  XSPerfAccumulate("dirRel_retry", dirRelRetry)
  // R/W wait cycles where a real normal grant is the sole remaining slot blocker; independent hazards are excluded.
  XSPerfAccumulate("dirRel_block_normal", dirRelBlockNormal)
  // R/W wait cycles with older normal S2/S3/S4 occupancy; an idle pipeline never increments this counter.
  XSPerfAccumulate("dirRel_block_pipeline", dirRelBlockPipeline)
  // Two-cycle W waits with same-set/CAM-lifetime conflict; R waits and single-cycle updates never count.
  XSPerfAccumulate("dirRel_block_conflict", dirRelBlockConflict)
  // Two-cycle W waits with an actual DirWb-window CAM commit; mere commit eligibility does not count.
  XSPerfAccumulate("dirRel_block_cam_commit", dirRelBlockCAMCommit)
  // Two-cycle W waits with an actual direct replacement-backing write; CAM-resident updates do not count.
  XSPerfAccumulate("dirRel_block_backing", dirRelBlockBacking)
  // Cycles with a real normal grant suppressed in either DirRel phase; idle/draining/independently blocked normal work and dirrel-low are excluded.
  XSPerfAccumulate("normal_block_dirRel", normalBlockDirRel)
  // Cycles a would-be-winning DirRd loses a real grant to either DirRel phase; normal-group losers and independent hazards are excluded.
  XSPerfAccumulate("dirRd_block_dirRel", dirRdBlockDirRel)
  // Cycles a would-be-winning DirWb loses a real grant to either DirRel phase; normal-group losers and independent hazards are excluded.
  XSPerfAccumulate("dirWb_block_dirRel", dirWbBlockDirRel)
  // Cycles a would-be-winning ReplRd loses a real grant to either DirRel phase; normal-group losers and independent hazards are excluded.
  XSPerfAccumulate("replRd_block_dirRel", replRdBlockDirRel)
  // Cycles a class-winning, pre-inflight DirRel suppresses a real normal grant; idle/commit-blocked/independent stalls and dirrel-low are excluded.
  XSPerfAccumulate("normal_block_dirRel_winning", normalBlockDirRelWinning)
  // Winning-phase cycles suppressing a real would-be-winning DirRd grant; in-flight W and non-grantable DirRd requests are excluded.
  XSPerfAccumulate("dirRd_block_dirRel_winning", dirRdBlockDirRelWinning)
  // Winning-phase cycles suppressing a real would-be-winning DirWb grant; in-flight W and non-grantable DirWb requests are excluded.
  XSPerfAccumulate("dirWb_block_dirRel_winning", dirWbBlockDirRelWinning)
  // Winning-phase cycles suppressing a real would-be-winning ReplRd grant; in-flight W and non-grantable ReplRd requests are excluded.
  XSPerfAccumulate("replRd_block_dirRel_winning", replRdBlockDirRelWinning)
  // Cycles an accepted two-cycle DirRel awaiting W suppresses a real normal grant; idle/single-cycle/dirrel-low traffic is excluded.
  XSPerfAccumulate("normal_block_dirRel_inflight", normalBlockDirRelInflight)
  // In-flight-W cycles suppressing a real would-be-winning DirRd grant; winning/R, single-cycle, and idle-normal cycles are excluded.
  XSPerfAccumulate("dirRd_block_dirRel_inflight", dirRdBlockDirRelInflight)
  // In-flight-W cycles suppressing a real would-be-winning DirWb grant; winning/R, single-cycle, and idle-normal cycles are excluded.
  XSPerfAccumulate("dirWb_block_dirRel_inflight", dirWbBlockDirRelInflight)
  // In-flight-W cycles suppressing a real would-be-winning ReplRd grant; winning/R, single-cycle, and idle-normal cycles are excluded.
  XSPerfAccumulate("replRd_block_dirRel_inflight", replRdBlockDirRelInflight)
  println(resetTree.graphString)
}
