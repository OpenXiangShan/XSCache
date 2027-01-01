package oceanus.l2

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import utility.sram.SRAMTemplate
import utility.{PerfCounterOptionsKey, XSPerfAccumulate, XSPerfMax, XSPerfReference}

// ============================================================================
// Configuration and slice parameter mapping
// ============================================================================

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
  // Direct fire acknowledges selected hints even without a free tracker.
  // It suppresses the release completion pulse, including for accepted hints.
  enableReplUpdateDirectFire: Boolean = false,
  banks: Int = 2,
  enableSameSetLateForward: Boolean = true,
  // A partition has one physical row store, but retains the full slice set
  // on the tracker, ordering, Directory, victim and policy interfaces.
  partition: Option[Int] = None
) {
  require(tshrs > 1, "The engine requires at least two trackers")
  require(banks == 1 || banks == 2)
  require(partition.forall(b => banks == 1 && (b == 0 || b == 1)))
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

  // Fold row bit 3 into the bank bit to distribute short sequential bursts.
  // The row still holds every lower set bit, so opposite halves never alias.
  // Small banks without row bit 3 keep the original high-bit selection.
  def bankIndex(set: UInt): UInt = {
    if (banks == 1) 0.U
    else L2ArrayBank.index(set, setBits)
  }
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
      enableReplUpdateDirectFire = paramL2.enableReplUpdateDirectFire
    )
  }
}

// ============================================================================
// Operations and Directory payloads
// ============================================================================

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

// ============================================================================
// Debug, engine and TSHR interfaces
// ============================================================================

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
  val bankRead = Output(Vec(config.banks, Bool()))
  val bankWrite = Output(Vec(config.banks, Bool()))

  val allocated = Output(UInt(config.tshrs.W))
  val dropped = Output(UInt(config.tshrs.W))
  val write = Output(UInt(config.tshrs.W))
  val published = Output(UInt(config.tshrs.W))
  val trackerOccupancy = Output(UInt((log2Ceil(config.tshrs + 1) max 1).W))
  val valid = Output(Vec(config.tshrs, Bool()))
  val code = Output(Vec(config.tshrs, UInt(3.W)))
}

// Between partitions only registered owner occupancy and the old policy
// value are shared. Votes terminate at the slice PSEL register.
class L2ReplacementPartitionIO(n: Int) extends Bundle {
  val busy = Output(UInt(n.W))
  val peerBusy = Input(UInt(n.W))
  val psel = Input(UInt(10.W))
  val increment = Output(Bool())
  val decrement = Output(Bool())
}

class L2DRRIPRSQEngineIO(val config: L2DRRIPRSQConfig) extends Bundle {
  val ready = Output(Bool())
  val directoryInitialized = Input(Bool())
  val partition = Option.when(config.partition.isDefined)(new L2ReplacementPartitionIO(config.tshrs))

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
  val repl_hit_update = Decoupled(new L2DRRIPRSQUpdatePayload(c))
  val repl_release_update = Decoupled(new L2DRRIPRSQUpdatePayload(c))
  val repl_release_update_done = Input(Bool())
}

// ============================================================================
// Replacement policy SRAM storage
// ============================================================================

/** Reads return a complete row. Hits commit only RRPV; releases and refills write both arrays. */
class ReplacementRows(c: L2DRRIPRSQConfig)(implicit p: Parameters) extends Module {
  val io = IO(new Bundle {
    val ready = Output(Bool())
    val read  = Input(Vec(c.banks, Bool()))
    val write = Input(Vec(c.banks, Bool()))
    val writeOrigin = Input(Vec(c.banks, Bool()))
    val set   = Input(Vec(c.banks, UInt(c.setBits.W)))
    val data  = Input(Vec(c.banks, UInt((3 * c.ways).W)))
    val row   = Output(Vec(c.banks, UInt((3 * c.ways).W)))
  })

  private val depth = c.sets / (if (c.partition.isDefined) 2 else c.banks)
  private val initialized = Seq.tabulate(c.banks) { b =>
    val index = io.set(b)(log2Ceil(depth) - 1, 0)

    val repl = Module(new SRAMTemplate(gen = UInt(2.W), set = depth, way = c.ways,
      singlePort = true, shouldReset = true, hasMbist = c.hasMbist, hasSramCtl = c.hasSramCtl,
      suffix = Some(s"${c.sramSuffix}_repl")))
    val org  = Module(new SRAMTemplate(gen = Bool(), set = depth, way = c.ways,
      singlePort = true, shouldReset = true, hasMbist = c.hasMbist, hasSramCtl = c.hasSramCtl,
      suffix = Some(s"${c.sramSuffix}_orgb")))

    // One origin bit above two RRPV bits per way.
    val mask = Fill(c.ways, true.B)
    repl.io.w(io.write(b), VecInit(Seq.tabulate(c.ways)(i => io.data(b)(2 * i + 1, 2 * i))), index, mask)
    org.io.w(io.writeOrigin(b), VecInit(io.data(b).head(c.ways).asBools), index, mask)
    val rrpv   = repl.io.r(io.read(b), index).resp.data.asUInt
    val origin = org.io.r(io.read(b), index).resp.data.asUInt
    io.row(b) := Cat(origin, rrpv)

    assert(!(io.read(b) && io.write(b)))
    assert(!io.writeOrigin(b) || io.write(b))
    when (io.read(b) || io.write(b)) {
      assert(io.ready)
      assert(c.bankIndex(io.set(b)) === b.U)
      c.partition.foreach(id => assert(L2ArrayBank.index(io.set(b), c.setBits) === id.U))
    }

    repl.io.resetDone && org.io.resetDone
  }
  io.ready := initialized.reduce(_ && _)
}

// ============================================================================
// Replacement engine implementation
// ============================================================================

/** One fixed context per requester. Rows travel forward on publication. No consumer
  * dereferences a retired tracker's state, even if a response is held indefinitely.
  */
class L2ReplacementEngine(val config: L2DRRIPRSQConfig, groupedReset: Boolean = false)
    (implicit p: Parameters) extends Module {
  val io = IO(new L2DRRIPRSQEngineIO(config))

  // ============================================================================
  // 01. Geometry, set decoding and DRRIP ranking
  // ============================================================================

  private val n     = config.tshrs
  private val ways  = config.ways
  private val ids   = 0 until n
  private val lanes = 0 until ways
  private val banks = 0 until config.banks

  private def toMask(xs: Seq[Bool]): UInt = VecInit(xs).asUInt
  private def getSet(addr: UInt) = addr(config.offsetBits + config.setBits - 1, config.offsetBits)

  private def inBank(set: UInt, b: Int): Bool =
    config.bankIndex(set) === b.U

  // Prefer the largest RRPV, breaking ties by way index. All zeros select way zero.
  private def getCandidate(row: UInt): UInt = {
    val rrpv  = lanes.map(i => row(2 * i + 1, 2 * i))
    val rank3 = toMask(rrpv.map(_ === 3.U))
    val rank2 = toMask(rrpv.map(_ === 2.U))
    val rank1 = toMask(rrpv.map(_ === 1.U))
    val highestRankMask = Mux(rank3.orR, rank3, Mux(rank2.orR, rank2, rank1))
    OHToUInt(L2Common.parallelFirstOne(highestRankMask)._1)
  }

  // Leader A compares equal halves; leader B compares complementary halves.
  private def isLeader(set: UInt, invert: Boolean): Bool = {
    val half = config.setBits / 2
    val low  = set(config.setBits - half - 1, 0)
    set(config.setBits - 1, half) === (if (invert) ~low else low)
  }

  // ============================================================================
  // 02. Reset distribution, register helpers and round-robin arbitration
  // ============================================================================

  // Slice leaves are siblings of the engine reset, never a second stage
  // beneath it. Standalone harnesses may drive the common module reset.
  val trackerReset = Option.when(groupedReset) {
    Seq.tabulate(config.trackerGroups) { group =>
      IO(Input(Reset())).suggestName(s"trackerReset_$group")
    }
  }

  private def TrackerRegInit[T <: Data](i: Int, init: T): T = {
    val leaf = trackerReset.map(_(i / config.trackersPerLeaf)).getOrElse(reset)
    withReset(leaf) { RegInit(init) }
  }

  // Keep trackers on their assigned reset leaves even when consumers use a packed mask.
  private def TrackerRegFlags() = ids.map(i => TrackerRegInit(i, false.B))

  private def TrackerRegNextMask(next: UInt): UInt = toMask(ids.map { i =>
    val bit = TrackerRegInit(i, false.B)
    bit := next(i)
    bit
  })

  // Each call owns an independent priority mask. A stalled selection must not rotate it.
  private def RoundRobinSelectOH(request: UInt, advance: Bool = true.B): UInt = {
    val priorityMask = RegInit(0.U(request.getWidth.W))

    // Rank the rotating interval first, then the wrapped interval. Compute
    // both exclusive prefixes in parallel; each lane only tests whether an
    // earlier eligible lane exists in its own or the preceding interval.
    def prefix(bits: UInt) = toMask((0 until request.getWidth).map(i =>
      if (i == 0) false.B else bits(i - 1, 0).orR))

    val priorityRequests = request & priorityMask
    val earlierPriority  = prefix(priorityRequests)
    val earlierRequest   = prefix(request)
    val wrapAround       = !priorityRequests.orR

    when (request.orR && advance) { priorityMask := earlierPriority | (earlierRequest & Fill(n, wrapAround)) }

    // Compute the first request in both intervals independently. Only the
    // fallback term depends on whether the whole upper interval was empty.
    (priorityRequests & ~earlierPriority) | (request & ~earlierRequest & Fill(n, wrapAround))
  }

  // Only hit and release admissions share the cross-lane free-tracker mask.
  // Resolve each group locally while the group summaries compete. The two
  // intervals still use the same flat rotating order, even on a partial group.
  private def AdmissionSelectOH(request: UInt, advance: Bool): UInt = {
    val priorityMask = RegInit(0.U(n.W))
    def interval(bits: UInt): (UInt, UInt) = {
      val groups = (0 until n by 8).map(i => bits(math.min(i + 8, n) - 1, i))
      val occupied = toMask(groups.map(_.orR))
      val decisions = groups.zipWithIndex.map { case (group, g) =>
        val earlierGroup = if (g == 0) false.B else occupied(g - 1, 0).orR
        val localPrefix = toMask((0 until group.getWidth).map { i =>
          if (i == 0) false.B else group(i - 1, 0).orR
        })
        val earlier = Fill(group.getWidth, earlierGroup)
        ((group & ~localPrefix) & ~earlier, localPrefix | earlier)
      }
      (Cat(decisions.reverse.map(_._1)), Cat(decisions.reverse.map(_._2)))
    }
    val upper = request & priorityMask
    val (upperWinner, upperPrefix) = interval(upper)
    val (wrapWinner, wrapPrefix) = interval(request)
    val wrap = !upper.orR
    when (request.orR && advance) {
      priorityMask := upperPrefix | (wrapPrefix & Fill(n, wrap))
    }
    upperWinner | (wrapWinner & Fill(n, wrap))
  }

  // Policy SRAM initialization and Directory initialization finish independently.
  val memory    = Module(new ReplacementRows(config))
  val mem_ready = RegNext(memory.io.ready, false.B)
  io.ready := mem_ready && !reset.asBool

  // ============================================================================
  // 03. Tracker state and policy row storage
  // ============================================================================

  // One tracker per TSHR. Only replacement reads need the address and miss indication.
  val trk_operation = Reg(Vec(n, new L2DRRIPRSQUpdatePayload(config)))
  val trk_paddr     = Reg(Vec(n, UInt(config.physicalAddrWidth.W)))
  val trk_miss      = Reg(Vec(n, Bool()))

  val resp_payload = Reg(Vec(n, new L2DRRIPRSQReplResp(config)))

  // Publish one value at the S4 edge. Each current recipient takes its
  // private copy on the following edge. Consecutive publications may
  // replace the shared value, but never an older owner's private copy.
  val trk_privateRow  = Reg(Vec(n, UInt((3 * ways).W)))
  val pub_prevReplRow = Reg(UInt((3 * ways).W))
  val pub_fromRepl    = TrackerRegFlags()

  // Normal updates and S4 can publish together, but to distinct sets.
  // Each publication has a private recipient bitmap. Capture its value
  // before the shared row can be overwritten by the following cycle.
  val pub_prevHintRow = Reg(UInt((3 * ways).W))
  val pub_fromHint    = TrackerRegFlags()

  val trk_effectiveRow = VecInit(ids.map { i =>
    assert(!(pub_fromRepl(i) && pub_fromHint(i)))
    when (pub_fromRepl(i)) { trk_privateRow(i) := pub_prevReplRow }
    when (pub_fromHint(i)) { trk_privateRow(i) := pub_prevHintRow }
    Mux(pub_fromRepl(i), pub_prevReplRow, Mux(pub_fromHint(i), pub_prevHintRow, trk_privateRow(i)))
  })

  // Scheduling and waiting state, indexed by tracker.
  val trk_pending       = TrackerRegFlags() // Admission through logical publication.
  val trk_baseRowValid  = TrackerRegFlags() // A private or forwarded row is available.
  val trk_s_write       = TrackerRegFlags() // Publication through write dispatch.
  val trk_w_dir_rd      = TrackerRegFlags() // Directory reservation through S4.
  val trk_w_response    = TrackerRegFlags() // S4 response held until the TSHR accepts it.
  val trk_s_update_done = TrackerRegFlags() // One-cycle release completion after writeback.

  // Active tracks same-set ordering until a physical write or retry. A held response
  // keeps the tracker busy for admission without blocking a younger operation.
  val trk_activeNext = Wire(UInt(n.W))
  val trk_active     = TrackerRegNextMask(trk_activeNext)
  assert(!((toMask(trk_pending) | toMask(trk_s_write)) & ~trk_active).orR)

  val trk_busyNext = Wire(UInt(n.W))
  val trk_busy     = TrackerRegNextMask(trk_busyNext)
  assert(trk_busy === (trk_active | toMask(trk_w_response) | toMask(trk_s_update_done)))

  // ============================================================================
  // 04. Replacement, hit and release admission
  // ============================================================================

  // Direct requests reserve their own free slot immediately. Fair admission chooses
  // one normal hint among eligible targets, alternating classes under contention.
  // A TSHR can be recycled in the other partition before its previous
  // policy write drains. A busy tracker blocks that ID in both lanes.
  io.partition.foreach { bank =>
    bank.busy := trk_busy
    assert(!(bank.peerBusy & trk_busy).orR)
  }
  val adm_busy = io.partition.map(_.peerBusy | trk_busy).getOrElse(trk_busy)
  val adm_preferRelease    = RegInit(false.B)
  val adm_replRequestMask  = toMask(io.replRd.map(_.valid))
  val adm_replAllocateMask = adm_replRequestMask & ~adm_busy & Fill(n, io.ready)

  // Normally only free trackers compete. Direct fire checks availability
  // after arbitration, so a selected hint can fire without allocating.
  val adm_freeMask           = ~(adm_busy | adm_replRequestMask)
  val adm_hintEligibleMask   = if (config.enableReplUpdateDirectFire) Fill(n, true.B) else adm_freeMask
  val adm_hitRequestMask     = toMask(io.dirRd.map(_.valid)) & adm_hintEligibleMask
  val adm_releaseRequestMask = toMask(io.dirRel.map(_.valid)) & adm_hintEligibleMask
  val adm_selectRelease      = adm_releaseRequestMask.orR && (!adm_hitRequestMask.orR || adm_preferRelease)

  val adm_hitOH = AdmissionSelectOH(adm_hitRequestMask, io.ready && !adm_selectRelease) &
    Fill(n, io.ready && !adm_selectRelease)
  val adm_releaseOH = AdmissionSelectOH(adm_releaseRequestMask, io.ready && adm_selectRelease) &
    Fill(n, io.ready && adm_selectRelease)
  val adm_hintOH = adm_hitOH | adm_releaseOH
  when (io.ready && (adm_hitRequestMask.orR || adm_releaseRequestMask.orR)) {
    adm_preferRelease := !adm_selectRelease
  }

  // Direct mode may acknowledge a hint for an unavailable tracker and drop its training.
  // A replacement request instead returns an explicit retry when its tracker is busy.
  val adm_hintAllocateOH = adm_hintOH & adm_freeMask
  val adm_allocateMask   = adm_hintAllocateOH | adm_replAllocateMask

  io.debug.allocated := adm_hintAllocateOH
  io.debug.dropped := adm_hintOH & ~adm_freeMask
  if (!config.enableReplUpdateDirectFire) assert(!io.debug.dropped.orR)

  for (i <- ids) {
    val adm_request = io.replRd(i)
    adm_request.ready := io.ready
    io.replRdRetry(i) := adm_request.fire && adm_busy(i)

    io.dirRd(i).ready := adm_hitOH(i)
    io.dirRel(i).ready := adm_releaseOH(i)
    io.dirRdUpdateFire(i) := config.enableReplUpdateDirectFire.B && io.dirRd(i).fire
    io.dirRelUpdateFire(i) := config.enableReplUpdateDirectFire.B && io.dirRel(i).fire

    val adm_hint = Mux(adm_selectRelease, io.dirRel(i).bits, io.dirRd(i).bits)
    when (adm_allocateMask(i)) {
      trk_pending(i) := true.B
      trk_baseRowValid(i) := false.B
      trk_operation(i) := adm_hint

      when (adm_replAllocateMask(i)) {
        trk_operation(i).DirRel := false.B
        trk_operation(i).DirRd := false.B
        trk_operation(i).ReplRd := true.B
        trk_operation(i).set := getSet(adm_request.bits.paddr)
        trk_operation(i).prefetch := adm_request.bits.prefetch
        trk_paddr(i) := adm_request.bits.paddr
        trk_miss(i) := adm_request.bits.miss
      }.otherwise {
        assert(!adm_hint.ReplRd && adm_hint.DirRd === !adm_selectRelease && adm_hint.DirRel === adm_selectRelease)
        assert(PopCount(adm_hint.wayOH) === 1.U)
      }
    }

    // A qualifying physical write below raises the completion pulse for one cycle.
    io.dirRelUpdateDone(i) := trk_s_update_done(i)
    trk_s_update_done(i) := false.B

    when (trk_busy(i)) {
      val op = trk_operation(i)
      assert(PopCount(Seq(op.DirRd, op.DirRel, op.ReplRd)) === 1.U)
    }
  }

  // ============================================================================
  // 05. Same-set dependencies
  // ============================================================================

  // dep_olderMask(i)(j) means i must follow j. A held external response alone is
  // outside the ordering domain. The column is invalid before j can be reused.
  val dep_olderMask = ids.map(i => TrackerRegInit(i, 0.U(n.W)))

  // One common population snapshot replaces 32 identical copies captured
  // under the late admission enables. Narrow on the existing query cycle.
  val dep_priorActiveMask   = RegNext(trk_active, 0.U(n.W))
  val adm_acceptedMaskReg   = RegNext(adm_allocateMask, 0.U(n.W))
  val adm_hintAllocateOHReg = RegNext(adm_hintAllocateOH, 0.U(n.W))
  val dep_liveOlderMask     = Wire(Vec(n, UInt(n.W)))

  for (i <- ids) {
    // Capture the older population on admission. Give the single hint
    // priority over same-edge replacements and rank peers by tracker index
    // only after all handshakes and sets are registered.
    val dep_earlierPeers   = adm_hintAllocateOHReg | (adm_acceptedMaskReg & ((BigInt(1) << i) - 1).U(n.W))
    val dep_sameCycleOlder = Mux(adm_hintAllocateOHReg(i), 0.U(n.W), dep_earlierPeers)
    val dep_sameSetMask    = toMask(ids.map(j => trk_operation(i).set === trk_operation(j).set))
    val dep_stillActive    = dep_olderMask(i) & trk_active

    dep_olderMask(i) := Mux(adm_acceptedMaskReg(i),
      ((dep_priorActiveMask & trk_active) | dep_sameCycleOlder) & dep_sameSetMask,
      dep_stillActive)
    dep_liveOlderMask(i) := dep_stillActive & Fill(n, !adm_acceptedMaskReg(i))

    when (trk_active(i)) {
      assert(!dep_liveOlderMask(i)(i))
      assert(!(dep_liveOlderMask(i) & toMask(ids.map(j =>
        Mux(adm_acceptedMaskReg(j), dep_priorActiveMask(i), dep_olderMask(j)(i))))).orR,
        "Two live generations form a dependency cycle")
    }
  }

  // ============================================================================
  // 06. Bank arbitration and read/write scheduling
  // ============================================================================

  // Writes are selected in per-set commit order. A new reader arriving after
  // publication but before the write takes that physical write's full row.
  // A same-set predecessor can leave active only on a retry publication
  // or a physical write, both of which supply the base. Thus the registered
  // age row alone blocks a backing read. A scheduled write is always active.
  // The bank dispatch registers are the first cycle of wait state. Keep
  // the arbiter off the path into a second copy of per-tracker wait bits.
  val bank_s_read           = Wire(UInt(n.W))
  val bank_writeRequestMask = Wire(UInt(n.W))

  // One fixed-latency pipeline per row bank. Same-set grants are FIFO through both stages.
  val bank_targetMask = banks.map(b => toMask(trk_operation.map(h => inBank(h.set, b))))
  val bank_grantOH    = banks.map(b => RoundRobinSelectOH((bank_s_read | bank_writeRequestMask) & bank_targetMask(b)))

  val bank_dispatchOH   = bank_grantOH.map(g => RegNext(g, 0.U(n.W)))
  val bank_dispatchMask = bank_dispatchOH.reduce(_ | _)
  val bank_launchOH     = bank_dispatchOH.map(d => RegNext(d, 0.U(n.W)))

  val mem_readInFlightMask  = RegInit(0.U(n.W))
  val mem_writeInFlightMask = RegInit(0.U(n.W))

  val bank_w_read        = mem_readInFlightMask | (bank_dispatchMask & toMask(trk_pending))
  val bank_w_write       = mem_writeInFlightMask | (bank_dispatchMask & ~toMask(trk_pending))
  val bank_writeWaitMask = toMask(trk_s_write) & ~bank_dispatchMask

  bank_s_read := toMask(ids.map { i =>
    trk_pending(i) && !adm_acceptedMaskReg(i) && !trk_baseRowValid(i) &&
      !bank_w_read(i) && !dep_olderMask(i).orR
  })
  bank_writeRequestMask := toMask(ids.map { i =>
    bank_writeWaitMask(i) && !(dep_olderMask(i) & bank_writeWaitMask).orR
  })

  assert(trk_active === (toMask(trk_pending) | toMask(trk_s_write) | bank_w_write))

  // ============================================================================
  // 07. SRAM access and return pipeline
  // ============================================================================

  // If idle, any offered request is admissible. Do not put the normal
  // winner selection on the path to the debug address register.
  // A recycled ID can still be occupied by a policy write in its peer.
  // Debug quiescence must use the same registered mask as admission.
  val dbg_requestMask = adm_replRequestMask | toMask(io.dirRd.map(_.valid)) | toMask(io.dirRel.map(_.valid))
  io.debug.readReady := io.ready && !adm_busy.orR && !dbg_requestMask.orR
  assert(io.debug.readReady === (io.ready && !adm_busy.orR && !adm_allocateMask.orR))
  val dbg_readFire = io.debug.readValid && io.debug.readReady

  val mem_readRow = RegNext(memory.io.row)

  // Recover the read tag from the persistent owner after launch. Avoid
  // driving tracker comparisons from the SRAM address-launch registers.
  val mem_readSet   = bank_launchOH.map(g => RegNext(Mux1H(g, trk_operation.map(_.set))))
  val mem_returnSet = mem_readSet.map(set => RegNext(set))

  val mem_returnOH = banks.map { b =>
    val dispatchOH  = bank_dispatchOH(b)
    val debugAccess = dbg_readFire && inBank(io.debug.readSet, b)

    // Register both SRAM enables at dispatch. A hit still forwards the full
    // row and retires on the RRPV write, but leaves the origin SRAM idle.
    val writeOH = dispatchOH & toMask(trk_s_write)
    val readEnable  = RegNext((dispatchOH & toMask(trk_pending)).orR, false.B)
    val writeEnable = RegNext(writeOH.orR, false.B)
    val writeOrigin = RegNext((writeOH & ~toMask(trk_operation.map(_.DirRd))).orR, false.B)
    val accessSet   = RegNext(Mux(debugAccess, io.debug.readSet, Mux1H(dispatchOH, trk_operation.map(_.set))))
    val writeData   = RegNext(Mux1H(dispatchOH, trk_effectiveRow))
    val debugRead   = RegNext(debugAccess, false.B)

    memory.io.set(b)   := accessSet
    memory.io.data(b)  := writeData
    memory.io.read(b)  := readEnable || debugRead
    memory.io.write(b) := writeEnable
    memory.io.writeOrigin(b) := writeOrigin

    io.debug.bankRead(b) := readEnable
    io.debug.bankWrite(b) := writeEnable
    assert(PopCount(bank_grantOH(b)) <= 1.U)
    assert((readEnable || writeEnable) === bank_launchOH(b).orR)

    // Delay the read owner to match the captured SRAM data and set.
    val readOwnerOH = RegNext(bank_launchOH(b) & Fill(n, readEnable), 0.U(n.W))
    RegNext(readOwnerOH, 0.U(n.W))
  }

  mem_readInFlightMask := (bank_w_read & ~mem_returnOH.reduce(_ | _))
  mem_writeInFlightMask := bank_dispatchMask & toMask(trk_s_write)

  val mem_writeOH = banks.map(b => bank_launchOH(b) & Fill(n, memory.io.write(b)))
  io.debug.write := mem_writeOH.reduce(_ | _)
  io.debug.rrpvRead := io.debug.bankRead.asUInt.orR
  io.debug.originRead := io.debug.rrpvRead
  assert(PopCount(io.debug.write) === PopCount(io.debug.bankWrite))
  if (config.banks == 2) assert(!(bank_grantOH(0) & bank_grantOH(1)).orR)

  for (i <- ids) {
    when (bank_dispatchMask(i)) {
      assert(trk_pending(i) ^ trk_s_write(i))
      trk_s_write(i) := false.B
    }

    when (io.debug.write(i)) {
      assert(bank_w_write(i) && !(dep_liveOlderMask(i) & (toMask(trk_s_write) | bank_w_write.asUInt)).orR)
      trk_s_update_done(i) := trk_operation(i).DirRel && trk_operation(i).wOnly && !config.enableReplUpdateDirectFire.B
    }
  }

  // ============================================================================
  // 08. Base row forwarding from SRAM reads and physical writes
  // ============================================================================

  for (i <- ids) {
    // Only the original read owner clears bank_w_read. Every waiting peer on
    // this set needs the same base before it can reserve a Directory slot.
    for (b <- banks) {
      when (mem_returnOH(b)(i)) {
        assert(bank_w_read(i) && trk_pending(i) && mem_returnSet(b) === trk_operation(i).set && bank_targetMask(b)(i),
          "Wrong backing read generation or bank")
      }
    }

    // The first compare cycle precedes the narrowed age row. Do not
    // forward a physical write if an intervening predecessor has a newer row.
    val fwd_olderMask = Mux(adm_acceptedMaskReg(i),
      dep_priorActiveMask & toMask(trk_operation.map(_.set === trk_operation(i).set)),
      dep_liveOlderMask(i))
    val fwd_isLatestWrite = !(fwd_olderMask & toMask(trk_s_write)).orR
    val fwd_fromRead = banks.map(b => mem_returnOH(b).orR && mem_returnSet(b) === trk_operation(i).set)
    val fwd_fromWrite = banks.map(b => (fwd_olderMask & mem_writeOH(b)).orR && fwd_isLatestWrite)
    val fwd_sourceSelect = fwd_fromRead ++ fwd_fromWrite

    when (trk_pending(i) && !trk_baseRowValid(i) && toMask(fwd_sourceSelect).orR) {
      assert(PopCount(fwd_sourceSelect) === 1.U)
      trk_privateRow(i) := Mux1H(fwd_sourceSelect, mem_readRow.toSeq ++ memory.io.data.toSeq)
      trk_baseRowValid(i) := true.B
    }
  }

  // ============================================================================
  // 09. Directory reservation and issue
  // ============================================================================

  // A queued launch cannot be overtaken. With the fixed S1..S4 interface,
  // earlier granted replacements will publish no later than this request's S3.
  val dir_replMask = toMask(trk_operation.map(_.ReplRd))

  // Cache the outstanding-before-reservation condition at the state boundary.
  // The age row has already discarded inactive columns before they can be
  // reassigned. No active/write mask participates in the grant reduction.
  val dir_unreservedNext = Wire(UInt(n.W))
  val dir_unreserved     = TrackerRegNextMask(dir_unreservedNext)
  assert(dir_unreserved === (toMask(trk_pending) & ~toMask(trk_w_dir_rd)))

  val dir_blockerMask = if (config.enableSameSetLateForward) dir_unreserved else toMask(trk_pending)
  val dir_s_dir_rd = toMask(ids.map { i =>
    dir_unreserved(i) && !adm_acceptedMaskReg(i) && dir_replMask(i) && trk_baseRowValid(i) &&
      !(dep_olderMask(i) & dir_blockerMask).orR
  })

  // Candidate work may overlap Directory initialization. Keep the head
  // reserved and invisible to S1 until the independent tag/meta sweep ends.
  val dir_issueQueue = Module(new Queue(chiselTypeOf(io.replDirectoryRead.bits), 1, pipe = true, flow = false))
  io.replDirectoryRead.bits := dir_issueQueue.io.deq.bits
  io.replDirectoryRead.valid := dir_issueQueue.io.deq.valid && io.directoryInitialized
  dir_issueQueue.io.deq.ready := io.replDirectoryRead.ready && io.directoryInitialized
  when (io.replDirectoryRead.valid) { assert(io.ready) }
  assert(!io.ready || memory.io.ready)

  // A reserved tracker is already ordered, even if the queue stops accepting
  // work. Its payload remains live until S4, including intervening forwards.
  val dir_reserveOH = RoundRobinSelectOH(dir_s_dir_rd, dir_issueQueue.io.enq.ready)
  val dir_issueOH   = RegEnable(dir_reserveOH, 0.U(n.W), dir_issueQueue.io.enq.ready)

  val dir_enqueue = dir_issueQueue.io.enq
  dir_enqueue.valid := dir_issueOH.orR
  dir_enqueue.bits.tracker := OHToUInt(dir_issueOH)
  dir_enqueue.bits.paddr := Mux1H(dir_issueOH, trk_paddr)
  dir_enqueue.bits.set := getSet(dir_enqueue.bits.paddr)
  dir_enqueue.bits.miss := Mux1H(dir_issueOH, trk_miss)

  // Rank the publication and the private rows independently. Selecting an
  // owner with a fresh publication no longer precedes the RRPV reduction.
  val dir_privateCandidates = trk_privateRow.map(getCandidate)
  val dir_replCandidate     = getCandidate(pub_prevReplRow)
  val dir_freshReplMask     = toMask(pub_fromRepl)
  val dir_freshHintMask     = toMask(pub_fromHint)
  val dir_hintCandidate     = getCandidate(pub_prevHintRow)

  def selectCandidate(sel: UInt): UInt = {
    val privateCandidate = Mux1H(sel & ~(dir_freshReplMask | dir_freshHintMask), dir_privateCandidates)
    privateCandidate | Mux((sel & dir_freshReplMask).orR, dir_replCandidate, 0.U) |
      Mux((sel & dir_freshHintMask).orR, dir_hintCandidate, 0.U)
  }

  dir_enqueue.bits.candidate := selectCandidate(dir_issueOH)
  when (dir_enqueue.valid) {
    assert(dir_enqueue.bits.candidate === getCandidate(Mux1H(dir_issueOH, trk_effectiveRow)))
  }

  for (i <- ids) {
    when (dir_issueQueue.io.enq.ready && dir_reserveOH(i)) {
      assert(trk_baseRowValid(i) && !trk_w_dir_rd(i))
      trk_w_dir_rd(i) := true.B
    }
  }

  // ============================================================================
  // 10. Hit and release updates
  // ============================================================================

  // Only one normal update publishes per cycle, independently of the fixed
  // Directory result stream. Its set cannot match the simultaneous S4 result.
  val upd_ownerOH = RegInit(0.U(n.W))
  val upd_readyMask = toMask(ids.map { i =>
    trk_pending(i) && !adm_acceptedMaskReg(i) && !dir_replMask(i) && trk_baseRowValid(i) &&
      !upd_ownerOH(i) && !(dep_olderMask(i) & toMask(trk_pending) & ~upd_ownerOH).orR
  })
  upd_ownerOH := RoundRobinSelectOH(upd_readyMask)

  val upd_operation = Mux1H(upd_ownerOH, trk_operation)
  val upd_baseRow   = Mux1H(upd_ownerOH, trk_effectiveRow)
  val upd_origin    = upd_baseRow.head(ways)
  val upd_reused    = (upd_origin & upd_operation.wayOH).orR

  // Leader sets force insertion at 2 (A) or 3 (B). Followers use the high PSEL bit.
  // Demand hits promote to 0; prefetch hits leave the way's RRPV unchanged.
  val policy_psel = io.partition.map(_.psel).getOrElse(RegInit(512.U(10.W)))
  val upd_releaseInsert = upd_operation.DirRel &&
    (!upd_reused || (upd_operation.localValid && upd_operation.prefetch))
  val upd_usePolicyB = !isLeader(upd_operation.set, false) &&
    (isLeader(upd_operation.set, true) || policy_psel(9))
  val upd_insertRrpv = Mux(upd_releaseInsert, Cat(true.B, upd_usePolicyB), 0.U(2.W))

  // Origin records a release since refill. Neither demand nor prefetch hits
  // should make the first release look like a repeated release.
  val upd_nextOrigin = Mux(upd_operation.DirRel, upd_origin | upd_operation.wayOH, upd_origin)
  val upd_nextRow = Cat(upd_nextOrigin, VecInit(lanes.map(i =>
    Mux(upd_operation.wayOH(i) && !(upd_operation.DirRd && upd_operation.prefetch),
      upd_insertRrpv, upd_baseRow(2 * i + 1, 2 * i)))).asUInt)

  // ============================================================================
  // 11. Directory S2/S3 tracking and adjacent grants
  // ============================================================================

  // S3 selects the next owner's full row. If S4 publishes its immediate
  // predecessor on this edge the bypass below also captures that new row.
  val dir_s3_tracker = io.replDirectoryS3

  // Decode the accepted grant before S3. A stalled request does not enter
  // the pipeline. Keep the live S3 tracker as an independent check.
  val dir_s3_ownerOH = if (config.enableSameSetLateForward) {
    val port = io.replDirectoryRead
    val dir_grantOH    = UIntToOH(port.bits.tracker, n) & Fill(n, port.fire)
    val dir_s2_ownerOH = RegNext(dir_grantOH, 0.U(n.W))
    val ownerOH        = RegNext(dir_s2_ownerOH, 0.U(n.W))
    assert(ownerOH === (UIntToOH(dir_s3_tracker.bits, n) & Fill(n, dir_s3_tracker.valid)), "S3 grant mismatch")
    ownerOH
  } else UIntToOH(dir_s3_tracker.bits, n)

  val dir_s3_baseRow          = Mux1H(dir_s3_ownerOH, trk_effectiveRow)
  val dir_s3_olderPendingMask = dep_liveOlderMask(dir_s3_tracker.bits) & toMask(trk_pending)

  val dir_s4_response = io.replDirectoryReadResp
  dir_s4_response.ready := true.B
  when (dir_s4_response.valid) { assert(io.ready, "No Directory return before memory initialization") }
  val dir_s4_result          = dir_s4_response.bits
  val dir_s4_returnedOwnerOH = UIntToOH(dir_s4_result.tracker, n) & Fill(n, dir_s4_response.fire)

  // A production S3 has exactly one S4 successor. Predecode once, and
  // retain the returned owner check even though it no longer drives fanout.
  val dir_s4_ownerOH = if (config.enableSameSetLateForward) {
    val ownerOH = RegNext(UIntToOH(dir_s3_tracker.bits, n) & Fill(n, dir_s3_tracker.valid), 0.U(n.W))
    assert(ownerOH === dir_s4_returnedOwnerOH, "Wrong or missing S4 transfer")
    ownerOH
  } else dir_s4_returnedOwnerOH

  // With fixed S1..S4 timing only adjacent grants can require same-edge
  // bypass. Qualify by actual grants, not by presentation of a stalled head.
  val dir_s3_dependencyBypass = (dir_s3_olderPendingMask & dir_s4_ownerOH).orR
  val dir_s3_bypassFromS4 = if (config.enableSameSetLateForward) {
    val port = io.replDirectoryRead
    val dir_prevGrantSet   = RegNext(port.bits.set)
    val dir_prevGrantValid = RegNext(port.fire, false.B)
    val dir_adjacentSameSet = port.fire && dir_prevGrantValid && dir_prevGrantSet === port.bits.set
    val dir_s2_adjacentSameSet = RegNext(dir_adjacentSameSet, false.B)
    val bypass = RegNext(dir_s2_adjacentSameSet, false.B)
    when (dir_s3_tracker.valid) {
      assert(bypass === dir_s3_dependencyBypass, "Grant order disagrees with S3 predecessor")
    }
    bypass
  } else dir_s3_dependencyBypass

  // ============================================================================
  // 12. Directory S4 replacement commit and policy training
  // ============================================================================

  // The S3 bypass below supplies the next base row. Staging it keeps tracker
  // selection out of the S4 victim and aging paths.
  val dir_s3_nextBaseRow = Wire(UInt((3 * ways).W))
  val dir_s4_baseRow = if (config.enableSameSetLateForward) {
    val baseRow = RegNext(dir_s3_nextBaseRow)
    val expectedTracker = RegNext(dir_s3_tracker.bits)
    val expectedValid = RegNext(dir_s3_tracker.valid, false.B)
    when (dir_s4_response.fire) {
      assert(expectedValid && expectedTracker === dir_s4_result.tracker,
        "S4 does not follow the same S3 owner")
      assert(baseRow === Mux1H(dir_s4_ownerOH, trk_effectiveRow), "S3 captured stale row for S4")
    }
    baseRow
  } else Mux1H(dir_s4_ownerOH, trk_effectiveRow)

  val dir_s4_set =
    if (config.enableSameSetLateForward) RegNext(trk_operation(dir_s3_tracker.bits).set)
    else Mux1H(dir_s4_ownerOH, trk_operation.map(_.set))
  val dir_s4_prefetch =
    if (config.enableSameSetLateForward) RegNext(trk_operation(dir_s3_tracker.bits).prefetch)
    else (dir_s4_ownerOH & toMask(trk_operation.map(_.prefetch))).orR

  // Reference calculation for the assertion below: age by 3 minus the victim RRPV
  // unless an invalid way was available. Only the inserted way uses the prefetch bit.
  val dir_s4_rrpv = lanes.map(i => dir_s4_baseRow(2 * i + 1, 2 * i))
  val dir_s4_ageDelta = ~Mux1H(dir_s4_result.wayOH, dir_s4_rrpv)
  val dir_s4_referenceRrpv = VecInit(lanes.map(i => Mux(dir_s4_result.wayOH(i), Cat(false.B, dir_s4_prefetch),
    Mux(dir_s4_result.hasInvalid, dir_s4_rrpv(i), dir_s4_rrpv(i) + dir_s4_ageDelta)))).asUInt

  // Form the full post-aging alternatives from the staged row. A late
  // committed way selects both the actual row and the matching next hint.
  // Keep hasInvalid out of the age and rank cones. Both alternatives
  // implement exactly the same two-bit wrap and lowest-index tie break.
  def rrpvForVictim(v: Int, invalid: Boolean): UInt = VecInit(lanes.map { i =>
    if (i == v) Cat(false.B, dir_s4_prefetch)
    else if (invalid) dir_s4_rrpv(i)
    else dir_s4_rrpv(i) + ~dir_s4_rrpv(v)
  }).asUInt

  val dir_s4_validRrpv   = lanes.map(v => rrpvForVictim(v, invalid = false))
  val dir_s4_invalidRrpv = lanes.map(v => rrpvForVictim(v, invalid = true))
  val dir_s4_rrpvByVictim = lanes.map(v =>
    Mux(dir_s4_result.hasInvalid, dir_s4_invalidRrpv(v), dir_s4_validRrpv(v)))
  val dir_s4_selectedRrpv = Mux1H(dir_s4_result.wayOH, dir_s4_rrpvByVictim)

  // The Directory returns exactly one of retry or a one-hot victim.
  // Treat retry as a parallel, unmodified row rather than a final mux
  // after every victim. Origin is unchanged when the way mask is empty.
  val dir_s4_retryRrpv = Mux(dir_s4_result.retry, dir_s4_baseRow(2 * ways - 1, 0), 0.U)
  val dir_s4_committedRow = Cat(
    dir_s4_baseRow.head(ways) & ~dir_s4_result.wayOH, dir_s4_selectedRrpv | dir_s4_retryRrpv)

  when (dir_s4_response.fire) {
    assert(dir_s4_result.retry === !dir_s4_result.wayOH.orR, "Retry must exclude all committed ways")
    assert(dir_s4_committedRow === Mux(dir_s4_result.retry, dir_s4_baseRow,
      Cat(dir_s4_baseRow.head(ways) & ~dir_s4_result.wayOH, dir_s4_referenceRrpv)))
  }
  when (dir_s4_response.fire) {
    assert(dir_s4_set === Mux1H(dir_s4_ownerOH, trk_operation.map(_.set)))
    assert(dir_s4_prefetch === (dir_s4_ownerOH & toMask(trk_operation.map(_.prefetch))).orR)
    assert(dir_s4_result.retry || dir_s4_selectedRrpv === dir_s4_referenceRrpv,
      "Incorrect aging on delayed victim selection")
  }

  when (dir_s4_response.fire) {
    assert(dir_s4_ownerOH.orR && (dir_s4_ownerOH & toMask(trk_w_dir_rd)).orR,
      "Directory returned an unowned transaction")
    assert(dir_s4_result.retry || PopCount(dir_s4_result.wayOH) === 1.U)
    assert(!upd_ownerOH.orR || dir_s4_set =/= upd_operation.set)
  }

  val policy_train = dir_s4_response.fire && !dir_s4_result.retry && dir_s4_result.trainPsel
  val policy_increment = policy_train && isLeader(dir_s4_set, false)
  val policy_decrement = policy_train && isLeader(dir_s4_set, true)
  io.partition match {
    case Some(bank) =>
      bank.increment := policy_increment
      bank.decrement := policy_decrement
    case None =>
      when (policy_increment && !policy_psel.andR) { policy_psel := policy_psel + 1.U }
        .elsewhen (policy_decrement && policy_psel.orR) { policy_psel := policy_psel - 1.U }
  }

  // ============================================================================
  // 13. Directory S3 candidate refinement and S4 bypass
  // ============================================================================

  dir_s3_nextBaseRow := Mux(dir_s3_bypassFromS4, dir_s4_committedRow, dir_s3_baseRow)
  val dir_s4_forwardCandidate = Mux1H(dir_s4_result.wayOH, lanes.map(v =>
    Mux(dir_s4_result.hasInvalid, getCandidate(dir_s4_invalidRrpv(v)), getCandidate(dir_s4_validRrpv(v)))))

  // The one-hot sum for a retry is zero. Resolve the bypass and the
  // independent S3 selection in parallel, including an adjacent retry.
  val dir_s3_regularCandidate = selectCandidate(dir_s3_ownerOH)
  io.replDirectoryS3Candidate := Mux(dir_s3_bypassFromS4, dir_s4_forwardCandidate, 0.U) |
    Mux(!dir_s3_bypassFromS4 || dir_s4_result.retry, dir_s3_regularCandidate, 0.U)

  when (dir_s3_tracker.valid) {
    assert(io.replDirectoryS3Candidate === getCandidate(dir_s3_nextBaseRow), "Parallel refinement mismatch")
    assert(toMask(trk_pending)(dir_s3_tracker.bits) && toMask(trk_w_dir_rd)(dir_s3_tracker.bits) &&
      toMask(trk_baseRowValid)(dir_s3_tracker.bits), "S3 has no candidate owner")
    assert(!(dir_s3_olderPendingMask & ~dir_s4_ownerOH).orR,
      "Directory S3 candidate was not resolved by its older same-set response")
    assert(!dir_s3_bypassFromS4 || dir_s3_olderPendingMask === dir_s4_ownerOH,
      "Late bypass must use the immediate predecessor")
  }

  // ============================================================================
  // 14. Ordered publication and retirement
  // ============================================================================

  // Ordered publication is a broadcast to the current generation of each
  // younger tracker. Include same-edge admissions. A retry publishes the
  // unmodified snapshot for dependants and creates no physical write.
  val pub_dirReservedOH = dir_reserveOH & Fill(n, dir_issueQueue.io.enq.ready)
  dir_unreservedNext := (dir_unreserved & ~pub_dirReservedOH & ~upd_ownerOH) | adm_allocateMask
  io.debug.published := upd_ownerOH | dir_s4_ownerOH

  val pub_retryOH = dir_s4_ownerOH & Fill(n, dir_s4_result.retry)
  trk_activeNext := (trk_active & ~io.debug.write & ~pub_retryOH) | adm_allocateMask

  val pub_heldResponseMask = toMask(io.replResp.map(r => r.valid && !r.ready))
  val pub_releaseDoneMask = io.debug.write &
    toMask(trk_operation.map(h => h.DirRel && h.wOnly && !config.enableReplUpdateDirectFire.B))
  trk_busyNext := trk_activeNext | dir_s4_ownerOH | pub_heldResponseMask | pub_releaseDoneMask

  // Retain exactly one cycle of publication by value for admission on the
  // publishing edge. Same-set publication this cycle wins over this bypass.
  val pub_prevReplValid = RegNext(dir_s4_response.fire, false.B)
  val pub_prevReplSet   = RegNext(dir_s4_set)
  pub_prevReplRow := dir_s4_committedRow

  val pub_prevHintValid = RegNext(upd_ownerOH.orR, false.B)
  val pub_prevHintSet   = RegNext(upd_operation.set)
  pub_prevHintRow := upd_nextRow

  for (i <- ids) {
    val pub_trackerSet    = trk_operation(i).set
    val pub_matchPrevRepl = pub_prevReplValid && pub_trackerSet === pub_prevReplSet
    val pub_matchPrevHint = pub_prevHintValid && pub_trackerSet === pub_prevHintSet
    when (adm_acceptedMaskReg(i) && (pub_matchPrevRepl || pub_matchPrevHint)) {
      assert(!(pub_matchPrevRepl && pub_matchPrevHint))
      trk_privateRow(i) := Mux(pub_matchPrevRepl, pub_prevReplRow, pub_prevHintRow)
      trk_baseRowValid(i) := true.B
    }

    val pub_matchRepl = dir_s4_response.fire && pub_trackerSet === dir_s4_set
    val pub_matchHint = upd_ownerOH.orR && pub_trackerSet === upd_operation.set
    pub_fromRepl(i) := trk_pending(i) && pub_matchRepl
    pub_fromHint(i) := trk_pending(i) && pub_matchHint

    when (pub_fromHint(i)) {
      assert(trk_baseRowValid(i) && pub_matchPrevHint && !adm_acceptedMaskReg(i), "Stale normal update generation")
    }
    when (pub_fromRepl(i)) {
      assert(trk_baseRowValid(i) && pub_matchPrevRepl && !adm_acceptedMaskReg(i), "Stale publication generation")
    }

    when (trk_pending(i) && (pub_matchRepl || pub_matchHint)) {
      assert(!(pub_matchRepl && pub_matchHint))
      assert(adm_acceptedMaskReg(i) || io.debug.published(i) || (dep_liveOlderMask(i) & io.debug.published).orR)
      trk_baseRowValid(i) := true.B
    }

    when (io.debug.published(i)) {
      assert(trk_pending(i) && trk_baseRowValid(i) && !(dep_liveOlderMask(i) & toMask(trk_pending)).orR,
        "Publication overtook an older operation")
      trk_pending(i) := false.B
      trk_s_write(i) := !dir_s4_ownerOH(i) || !dir_s4_result.retry
    }
  }

  // ============================================================================
  // 15. TSHR response generation and backpressure
  // ============================================================================

  // One new result per cycle, but independent held responses. Split the
  // wide tag load across groups of eight. A stalled owner retains the tag
  // privately on the next edge, even when another group member commits.
  val resp_firstCycleOH = RegNext(dir_s4_ownerOH, 0.U(n.W))
  val resp_groupTag     = Seq.tabulate(config.trackerGroups) { g =>
    val lo = g * config.trackersPerLeaf
    val hi = math.min(n, lo + config.trackersPerLeaf) - 1
    RegEnable(dir_s4_result.tag, dir_s4_ownerOH(hi, lo).orR)
  }

  for (i <- ids) {
    io.replResp(i).valid := trk_w_response(i)
    io.replResp(i).bits := resp_payload(i)
    when (io.replResp(i).fire) { trk_w_response(i) := false.B }

    when (dir_s4_ownerOH(i)) {
      assert(trk_w_dir_rd(i) && trk_operation(i).ReplRd && !trk_w_response(i))
      trk_w_dir_rd(i) := false.B
      trk_w_response(i) := true.B
      resp_payload(i).retry := dir_s4_result.retry
      resp_payload(i).way := OHToUInt(dir_s4_result.wayOH)
      resp_payload(i).meta := dir_s4_result.meta
    }

    val resp_paddr = Cat(resp_groupTag(i / config.trackersPerLeaf), trk_operation(i).set, 0.U(config.offsetBits.W))
    when (resp_firstCycleOH(i)) {
      assert(trk_w_response(i))
      io.replResp(i).bits.paddr := resp_paddr
      when (!io.replResp(i).ready) { resp_payload(i).paddr := resp_paddr }
    }

    when (trk_w_response(i)) { assert(!trk_pending(i) && trk_operation(i).ReplRd) }
    when (trk_s_update_done(i)) { assert(!trk_active(i) && trk_operation(i).DirRel) }
  }

  // ============================================================================
  // 16. Debug readback and tracker visibility
  // ============================================================================

  // Match the registered SRAM command and the synchronous read latency.
  val dbg_accessSet = RegNext(io.debug.readSet)
  io.debug.respSet := RegNext(dbg_accessSet)
  val dbg_accessValid = RegNext(dbg_readFire, false.B)
  io.debug.respValid := RegNext(dbg_accessValid, false.B)

  val dbg_readRow = if (config.banks == 1) memory.io.row(0) else
    memory.io.row(config.bankIndex(io.debug.respSet))
  io.debug.respRepl := dbg_readRow(2 * ways - 1, 0)
  io.debug.respOrigin := dbg_readRow.head(ways)

  io.debug.psel := policy_psel
  io.debug.valid := VecInit(trk_busy.asBools)
  io.debug.trackerOccupancy := PopCount(trk_busy)
  for (i <- ids) {
    io.debug.code(i) := Cat(trk_operation(i).DirRel, trk_operation(i).DirRd, trk_operation(i).ReplRd)
  }

  // ============================================================================
  // 17. Performance instrumentation
  // ============================================================================

  // Instrumentation is elaboration-only. Sum waiting *trackers* per cycle,
  // not just cycles with any waiter. With a drained window, divide by the
  // corresponding grant count for average additional arbitration latency.
  if (p.lift(PerfCounterOptionsKey).exists(_.enablePerfPrint)) {
    def count(name: String, events: UInt): Unit =
      XSPerfAccumulate(s"engine_$name", Mux(io.ready, events, 0.U))
    def trackers(bits: UInt): UInt = PopCount(ids.map(i => bits(i)))

    val perf_issuedMask       = bank_grantOH.reduce(_ | _)
    val perf_replPendingMask  = toMask(trk_pending) & dir_replMask
    val perf_heldResponseMask = toMask(io.replResp.map(r => r.valid && !r.ready))

    count("ready_cycles", io.ready)
    count("tracker_cycles", trackers(trk_busy))
    XSPerfMax("engine_occupancy", trackers(trk_busy), io.ready)
    count("candidate_cycles", trackers(perf_replPendingMask & ~toMask(trk_w_dir_rd)))
    count("dependency_cycles", trackers(toMask(ids.map(i => trk_pending(i) && !adm_acceptedMaskReg(i) &&
      !trk_baseRowValid(i) && !bank_w_read(i) && dep_olderMask(i).orR))))
    count("read_pipeline_cycles", trackers(bank_w_read))
    count("write_pipeline_cycles", trackers(bank_w_write))
    count("write_order_cycles", trackers(bank_writeWaitMask & ~bank_writeRequestMask))
    count("normal_pending_cycles", trackers(toMask(trk_pending) & ~dir_replMask))
    count("normal_admission_wait", PopCount(io.dirRd.map(x => x.valid && !x.ready)) +&
      PopCount(io.dirRel.map(x => x.valid && !x.ready)))

    // Count row grants once, including RRPV-only hit writes.
    count("row_read_wait", trackers(bank_s_read & ~perf_issuedMask))
    count("row_read_grants", trackers(bank_s_read & perf_issuedMask))
    count("row_write_wait", trackers(bank_writeRequestMask & ~perf_issuedMask))
    count("row_write_grants", trackers(bank_writeRequestMask & perf_issuedMask))

    count("directory_arb_wait", trackers(dir_s_dir_rd & ~pub_dirReservedOH))
    count("directory_port_wait", io.replDirectoryRead.valid && !io.replDirectoryRead.ready)
    count("directory_grants", io.replDirectoryRead.fire)
    count("directory_reserved_cycles", trackers(toMask(trk_w_dir_rd)))
    count("allocation_retry", PopCount(io.replRdRetry))
    count("directory_retry", dir_s4_response.fire && dir_s4_result.retry)
    count("replacements", trackers(adm_replAllocateMask))
    count("response_stall", trackers(perf_heldResponseMask))
    count("response_cycles", trackers(perf_replPendingMask | toMask(trk_w_response)))
    count("responses", PopCount(io.replResp.map(_.fire)))

    for ((name, release) <- Seq("hit" -> false, "release" -> true)) {
      val perf_classSelected = adm_selectRelease === release.B
      val perf_operationMask = if (release) toMask(trk_operation.map(_.DirRel)) else toMask(trk_operation.map(_.DirRd))
      count(s"${name}_accepted", perf_classSelected && adm_hintAllocateOH.orR)
      count(s"${name}_completed", trackers(io.debug.write & perf_operationMask))
      count(s"${name}_dropped", perf_classSelected && io.debug.dropped.orR)
    }
    count("direct_accepted", config.enableReplUpdateDirectFire.B && adm_hintAllocateOH.orR)
    count("direct_dropped", io.debug.dropped.orR)
    count("release_done", PopCount(trk_s_update_done))

    val perf_trainPsel = dir_s4_response.fire && !dir_s4_result.retry && dir_s4_result.trainPsel
    count("psel_up", perf_trainPsel && isLeader(dir_s4_set, false) && !policy_psel.andR)
    count("psel_down", perf_trainPsel && isLeader(dir_s4_set, true) && policy_psel.orR)
    XSPerfReference("engine_psel", policy_psel)

    for (b <- banks) {
      val perf_writeEnable = memory.io.write(b)
      count(s"bank_${b}_writes", perf_writeEnable)
      count(s"bank_${b}_reads", memory.io.read(b))
      val perf_lastWriteData = RegEnable(memory.io.data(b), 0.U((3 * ways).W), perf_writeEnable)
      val perf_lastWriteSet = RegEnable(memory.io.set(b), 0.U(config.setBits.W), perf_writeEnable)
      XSPerfReference(s"engine_bank_${b}_last_set", perf_lastWriteSet)
      XSPerfReference(s"engine_bank_${b}_last_rrpv", perf_lastWriteData(2 * ways - 1, 0))
      XSPerfReference(s"engine_bank_${b}_last_origin", perf_lastWriteData.head(ways))
    }
  }
}
