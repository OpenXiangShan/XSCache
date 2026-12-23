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
 *
 *
 * Acknowledgement
 *
 * This implementation is inspired by several key papers:
 * [1] Pierre Michaud. "[A Best-Offset Prefetcher.](https://inria.hal.science/hal-01165600/)" 2nd Data Prefetching
 * Championship (DPC). 2015.
 * [2] Pierre Michaud. "[Best-Offset Hardware Prefetching.](https://doi.org/10.1109/HPCA.2016.7446087)" IEEE
 * International Symposium on High Performance Computer Architecture (HPCA). 2016.
 * *************************************************************************************
 */

package xscache.coupledL2.prefetch

import utility.{
  ArbPerf,
  Constantin,
  MemReqSource,
  SelectByFn,
  TwoLevelRRArbiter,
  XORFold,
  XSPerfAccumulate,
  XSPerfHistogram
}
import utility.sram.{SRAMConflictBehavior, SRAMTemplate}
import org.chipsalliance.cde.config.Parameters
import chisel3._
import chisel3.util._
import xscache.coupledL2.{L2TlbReq, L2ToL1TlbIO, Pbmt, TlbCmd}
import xscache.coupledL2.utils.PseudoLRU

case class BOPParameters(
  scoreBits:    Int = 5,
  roundMax:     Int = 50,
  tlbReplayCnt: Int = 10,
  dQEntries:    Int = 64,
  dQLatency:    Int = 300,
  dQMaxLatency: Int = 1024,
  offsetList: Seq[Int] = Seq(
    -192, -180, -162, -160, -150, -147,
    -144, -135, -128, -125, -120, -117,
    -108, -100,  -96,  -91,  -90,  -81,
     -80,  -75,  -72,  -64,  -60,  -54,
     -50,  -48,  -45,  -40,  -36,  -32,
     -30,  -27,  -25,  -24,  -20,  -18,
     -16,  -15,  -12,  -10,   -9,   -8,
      -6,   -5,   -4,   -3,   -2,   -1,
       1,    2,    3,    4,    5,    6,
       8,    9,   10,   12,   15,   16,
      18,   20,   24,   25,   27,   30,
      32,   36,   40,   45,   48,   50,
      54,   60,   64,   72,   75,   80,
      81,   90,   91,   96,  100,  108,
     117,  120,  125,  128,  135,  144,
     147,  150,  160,  162,  180,  192,
     200,  216,  225,  240,  243,  250,
  )
) extends PrefetchParameters {
  override val hasPrefetchBit:  Boolean = true
  override val hasPrefetchSrc:  Boolean = true
  override val inflightEntries: Int = 16
}

trait HasBOPParams extends HasPrefetchParameters {
  def bopParams: BOPParameters = prefetchers.collectFirst { case params: BOPParameters => params }.get

  def fullAddrBits = fullVAddrBits
  def noOffsetAddrBits = fullAddrBits - offsetBits

  def scoreBits = bopParams.scoreBits
  def roundMax = bopParams.roundMax
  def offsetList = bopParams.offsetList
  override def inflightEntries = bopParams.inflightEntries
  def dQEntries = bopParams.dQEntries
  def dQLatency = bopParams.dQLatency
  def dQMaxLatency = bopParams.dQMaxLatency

  def offsetWidth = log2Ceil(BopHistoryTable.MaxOffset + 1) + 1
  def scoreMax = (1 << scoreBits) - 1
  def pairsPerRound = offsetList.size / 2
  def samplesPerPhase = pairsPerRound * roundMax
  def phaseCountBits = log2Ceil(samplesPerPhase + 1)
  def studentPoolSize = 8
  def studentPoolIdxBits = log2Up(studentPoolSize)
  def studentConfBits = 2
}

abstract class BOPBundle(implicit val p: Parameters) extends Bundle with HasBOPParams
abstract class BOPModule(implicit val p: Parameters) extends Module with HasBOPParams {
  protected def offsetSuffix(offset: Int): String =
    if (offset < 0) s"neg_${-offset}" else s"pos_$offset"

  protected def emitOffsetDistCounters(prefix: String, offset: SInt, enable: Bool): Unit = {
    for (candidate <- offsetList) {
      XSPerfAccumulate(s"${prefix}_${offsetSuffix(candidate)}", enable && offset === candidate.S(offsetWidth.W))
    }
  }
}

object BopHistoryTable {
  val Banks = 8
  val Sets = 8
  val Ways = 4
  val TagBits = 10
  val Blocks = 64
  val Latency = 4
  val MinOffset = -192
  val MaxOffset = 256

  // A write needs the folded tag, set, bank and block within the page.
  val WriteBits = TagBits + log2Ceil(Sets) + log2Ceil(Banks) + log2Ceil(Blocks)
  def pageKey(page: UInt): UInt = Cat(XORFold(page >> 6, TagBits), page(5, 3))
}

class BopHistoryTable(implicit p: Parameters) extends BOPModule {
  import BopHistoryTable._

  val lanes = 2 + studentPoolSize
  require(blockBytes == 64 && cacheParams.pageBytes == 4096)
  require(offsetList.forall(d => d >= MinOffset && d <= MaxOffset))

  val io = IO(new Bundle {
    val query = Flipped(Valid(UInt(noOffsetAddrBits.W)))
    val offsets = Input(Vec(lanes, SInt(offsetWidth.W)))
    val laneValid = Input(UInt(lanes.W))
    val write = Flipped(Decoupled(UInt(WriteBits.W)))
    val response = Valid(UInt(lanes.W))
  })

  def bankMap[T <: Data](f: Int => T): Vec[T] = VecInit((0 until Banks).map(f))

  val tables = Seq.tabulate(Banks) { b =>
    Module(
      new SRAMTemplate(
        UInt(Blocks.W),
        set = Sets * Ways,
        singlePort = true,
        useBitmask = true,
        hasMbist = cacheParams.hasMbist,
        hasSramCtl = cacheParams.hasSramCtl,
        suffix = Some("l2_bop_history")
      )
    ).suggestName(s"historyBanks_${b}_bits")
  }
  val plru = new PseudoLRU(Ways)
  val tags = Reg(Vec(Banks, Vec(Sets, Vec(Ways, UInt(TagBits.W)))))
  val valids = RegInit(0.U.asTypeOf(Vec(Banks, Vec(Sets, UInt(Ways.W)))))
  val trees = RegInit(0.U.asTypeOf(Vec(Banks, Vec(Sets, UInt(plru.nBits.W)))))
  val replacementCount = RegInit(0.U.asTypeOf(Vec(Banks, Vec(Sets, UInt(4.W)))))

  // S0: X - offset spans exactly pages [page(X)-4, page(X)+3]. A lane needs only
  // the low nine bits to identify its bank and block. Compute the page bounds just once.
  val s0_line = io.query.bits
  val s0_page = s0_line >> 6
  val s0_pos = VecInit(io.offsets.map(d => s0_line(8, 0) - d.asUInt(8, 0)))

  // Carry-select at the page midpoint: no full-width VA increment/decrement before S1.
  val split = s0_page.getWidth / 2
  val s0_low = s0_page(split - 1, 0)
  val s0_high = s0_page >> split

  // S1: each bank occurs once in this circular window. Banks below firstBank wrapped
  // into the last group. Compare hashed tags only after selecting the correct group.
  val s1_read = RegNext(io.query.valid, false.B)
  val s1_firstLow = RegEnable(s0_low -& 4.U, io.query.valid)
  val s1_lastLow = RegEnable(s0_low +& 3.U, io.query.valid)
  val s1_high = RegEnable(s0_high, io.query.valid)
  val s1_prevHigh = RegEnable(s0_high - 1.U, io.query.valid)
  val s1_nextHigh = RegEnable(s0_high + 1.U, io.query.valid)
  val s1_first = Cat(Mux(s1_firstLow(split), s1_prevHigh, s1_high), s1_firstLow(split - 1, 0))
  val s1_last = Cat(Mux(s1_lastLow(split), s1_nextHigh, s1_high), s1_lastLow(split - 1, 0))
  val s1_pos = RegEnable(s0_pos, io.query.valid)
  val s1_lanes = RegEnable(io.laneValid, io.query.valid)
  val s1_readBanks = bankMap { b =>
    s1_read && s1_pos.indices.map(i => s1_lanes(i) && s1_pos(i)(8, 6) === b.U).reduce(_ || _)
  }.asUInt

  // A read reserves only its own bank. Hold a conflicting write in S1; when it
  // advances to S2, the same register can accept the next DelayQueue entry.
  val s1_writeValid = RegInit(false.B)
  val s1_writeAddr = RegEnable(io.write.bits, io.write.fire)
  val s1_writeBanks = Mux(s1_writeValid, UIntToOH(s1_writeAddr(8, 6)) & ~s1_readBanks, 0.U)
  val s1_writeFire = s1_writeBanks.orR
  io.write.ready := !s1_writeValid || s1_writeFire
  when(io.write.ready) { s1_writeValid := io.write.valid }

  val s1_firstKey = pageKey(s1_first)
  val s1_lastKey = pageKey(s1_last)
  val s1_writeKey = s1_writeAddr >> 9
  val s1_usedBanks = s1_readBanks | s1_writeBanks
  val s1_keys = bankMap { b =>
    val readKey = Mux(b.U < s1_first(2, 0), s1_lastKey, s1_firstKey)
    Mux(s1_readBanks(b), readKey, s1_writeKey)
  }

  // S2: compare the folded tags in parallel. Only a matching bank reads its SRAM.
  val s2_read = RegNext(s1_read, false.B)
  val s2_pos = RegEnable(s1_pos, s1_read)
  val s2_lanes = RegEnable(s1_lanes, s1_read)
  val s2_readBanks = RegNext(s1_readBanks, 0.U)
  val s2_writeBanks = RegNext(s1_writeBanks, 0.U)
  val s2_writeBit = RegEnable(UIntToOH(s1_writeAddr(5, 0)), s1_writeFire)
  val s2_keys = bankMap(b => RegEnable(s1_keys(b), s1_usedBanks(b)))
  val s2_sets = VecInit(s2_keys.map(_(2, 0)))
  val s2_tags = VecInit(s2_keys.map(_ >> 3))
  val s2_valids = bankMap(b => valids(b)(s2_sets(b)))
  val s2_hitOH = bankMap { b =>
    VecInit(tags(b)(s2_sets(b)).map(_ === s2_tags(b))).asUInt & s2_valids(b)
  }
  val s2_hits = VecInit(s2_hitOH.map(_.orR)).asUInt
  val s2_full = VecInit(s2_valids.map(_.andR)).asUInt
  val s2_sramReads = s2_readBanks & s2_hits
  val s2_allocate = s2_writeBanks & ~s2_hits
  val s2_replace = s2_allocate & s2_full
  val s2_access = s2_sramReads | s2_writeBanks

  // PLRU16 rotates the victim half on every 16th full-set replacement.
  val s2_counts = bankMap(b => replacementCount(b)(s2_sets(b)))
  val s2_keepRoot = s2_replace & ~VecInit(s2_counts.map(_.andR)).asUInt
  val s3_keepRoot = RegNext(s2_keepRoot, 0.U)
  val s3_writeBanks = RegNext(s2_writeBanks, 0.U)
  val s3_sets = bankMap(b => RegEnable(s2_sets(b), s2_access(b)))
  val s3_ways = Reg(Vec(Banks, UInt(log2Ceil(Ways).W)))
  val s3_nextTrees = bankMap { b =>
    val oldTree = trees(b)(s3_sets(b))
    val nextTree = plru.get_next_state(oldTree, s3_ways(b))
    Mux(s3_keepRoot(b), Cat(oldTree.head(1), nextTree.tail(1)), nextTree)
  }

  // Only writes forward to S2. A read hit takes effect after its PLRU update is registered.
  val s2_fillWays = bankMap { b =>
    val forwardWrite = s3_writeBanks(b) && s3_sets(b) === s2_sets(b)
    val victim = plru.get_replace_way(trees(b)(s2_sets(b)))
    val replaceWay = Mux(forwardWrite, plru.get_replace_way(s3_nextTrees(b)), victim)
    Mux(s2_full(b), replaceWay, PriorityEncoder(~s2_valids(b)))
  }
  val s2_ways = bankMap(b => Mux(s2_hits(b), OHToUInt(s2_hitOH(b)), s2_fillWays(b)))

  when(s2_writeBanks.orR) { assert(PopCount(s2_writeBit) === 1.U) }
  for (b <- tables.indices) {
    val set = s2_sets(b)
    when(s2_readBanks(b) || s2_writeBanks(b)) { assert(PopCount(s2_hitOH(b)) <= 1.U) }
    when(s2_access(b)) { s3_ways(b) := s2_ways(b) }
    when(s2_allocate(b)) {
      tags(b)(set)(s2_fillWays(b)) := s2_tags(b)
      valids(b)(set) := s2_valids(b) | UIntToOH(s2_fillWays(b), Ways)
    }
    when(s2_replace(b)) { replacementCount(b)(set) := s2_counts(b) + 1.U }
  }

  // Set a single bit on a hit and overwrite all bits on allocation.
  for ((table, b) <- tables.zipWithIndex) {
    val row = Cat(s2_sets(b), s2_ways(b))
    val writeMask = Mux(s2_hits(b), s2_writeBit, Fill(Blocks, true.B))
    table.io.r(s2_sramReads(b), row)
    table.io.w(s2_writeBanks(b), s2_writeBit, row, 1.U(1.W), writeMask)
  }

  // Combine the requested bits of all lanes sharing a bank.
  val s2_bits = s2_pos.map(pos => UIntToOH(pos(5, 0)))
  val s2_masks = bankMap { b =>
    VecInit(s2_pos.indices.map { i =>
      Mux(s2_lanes(i) && s2_pos(i)(8, 6) === b.U, s2_bits(i), 0.U)
    }).reduceTree(_ | _)
  }

  // S3: promote every write and only reads that hit a requested bit.
  val s3_readBanks = RegNext(s2_sramReads, 0.U)
  val s3_masks = bankMap(b => RegEnable(s2_masks(b), s2_sramReads(b)))
  val s3_data = VecInit(tables.map(_.io.r.resp.data.head))
  val s3_bitHits = bankMap(b => (s3_data(b) & s3_masks(b)).orR).asUInt
  val s3_touch = s3_writeBanks | (s3_readBanks & s3_bitHits)
  for (b <- tables.indices) {
    when(s3_touch(b)) { trees(b)(s3_sets(b)) := s3_nextTrees(b) }
  }

  val s3_words = bankMap(b => Mux(s3_readBanks(b), s3_data(b), 0.U))
  val s3_read = RegNext(s2_read, false.B)
  val s3_pos = RegEnable(s2_pos, s2_read)
  val s3_lanes = RegEnable(s2_lanes, s2_read)
  val s3_hits = VecInit(s3_pos.map(pos => s3_words(pos(8, 6))(pos(5, 0)))).asUInt & s3_lanes
  io.response.valid := RegNext(s3_read, false.B)
  io.response.bits := RegEnable(s3_hits, s3_read)

  XSPerfAccumulate("bitmap_read", io.query.valid)
  XSPerfAccumulate("bitmap_write", s1_writeFire)
  XSPerfAccumulate("bitmap_parallel_read_write_cycles", s1_writeFire && s1_readBanks.orR)
  XSPerfAccumulate("bitmap_page_evictions", s2_replace.orR)
  XSPerfAccumulate("bitmap_write_stall_cycles", s1_writeValid && !s1_writeFire)
}

// Each row holds two consecutive offsets. Both lanes share a row address and test the same sample.
class BopTeacher(implicit p: Parameters) extends BOPModule {
  val io = IO(new Bundle {
    val query = Input(Bool())
    val ready = Output(Bool())
    val offsets = Output(Vec(2, SInt(offsetWidth.W)))
    val hits = Flipped(Valid(UInt(2.W)))
    val prefetchOffset = Output(UInt(offsetWidth.W))
    val phaseEndPulse = Output(Bool())
    val phaseBestOffsetCommitted = Output(UInt(offsetWidth.W))
  })

  // A score read at issue cannot be written again before its response returns.
  require(offsetList.size % 2 == 0 && pairsPerRound > BopHistoryTable.Latency)
  private val offsetPairs = offsetList.grouped(2).map(row => VecInit(row.map(_.S(offsetWidth.W)))).toSeq
  private val pairScores = RegInit(0.U.asTypeOf(Vec(pairsPerRound, Vec(2, UInt(scoreBits.W)))))
  private val issuedPairs = RegInit(0.U(phaseCountBits.W))
  private val bestScore = RegInit(0.U(scoreBits.W))
  private val bestOffset = RegInit(2.S(offsetWidth.W))
  private val phaseEnd = RegInit(false.B)

  // Predecode the next pair. No offset-list mux on the path to the history address subtractors.
  private val pairOH = RegInit(1.U(pairsPerRound.W))
  private val nextPairOH = pairOH.rotateLeft(1)
  private val currentOffsets = RegInit(offsetPairs.head)
  io.offsets := currentOffsets
  when(io.query) {
    pairOH := nextPairOH
    currentOffsets := Mux1H(nextPairOH, offsetPairs)
    issuedPairs := issuedPairs + 1.U
  }

  // Pause issue until a pair that could end the phase returns from the history table.
  private val test = Wire(new Bundle {
    val row = UInt(log2Ceil(pairsPerRound).W)
    val score = Vec(2, UInt(scoreBits.W))
    val offset = Vec(2, SInt(offsetWidth.W))
    val last = Bool()
    val barrier = Bool()
  })
  test.row := OHToUInt(pairOH)
  test.score := Mux1H(pairOH, pairScores)
  test.offset := currentOffsets
  test.last := issuedPairs === (samplesPerPhase - 1).U
  test.barrier := test.last || test.score.map(_ === (scoreMax - 1).U).reduce(_ || _)

  private val pending = Pipe(io.query, test, BopHistoryTable.Latency)
  private val waitingForBoundary = RegInit(false.B)
  private val resp = pending.bits
  private val valid = io.hits.valid
  assert(valid === pending.valid)
  when(io.query && test.barrier) { waitingForBoundary := true.B }
  when(valid && resp.barrier) { waitingForBoundary := false.B }
  io.ready := !waitingForBoundary && !phaseEnd

  // An increment beats the old best iff the old per-offset score was at least
  // bestScore. Strict comparison between lanes preserves traversal order on ties.
  private val hits = io.hits.bits
  private val winningLane = hits(1) && (!hits(0) || resp.score(1) > resp.score(0))
  private val winningScore = resp.score(winningLane)
  private val scoreSaturated = hits.orR && winningScore === (scoreMax - 1).U
  phaseEnd := valid && (resp.last || scoreSaturated)
  when(valid) {
    for (i <- 0 until 2) {
      when(hits(i)) { pairScores(resp.row)(i) := resp.score(i) + 1.U }
    }
    when(hits.orR && winningScore >= bestScore) {
      bestScore := winningScore + 1.U
      bestOffset := resp.offset(winningLane)
    }
  }

  private val activeOffset = RegInit(2.U(offsetWidth.W))
  when(phaseEnd) {
    pairScores := 0.U.asTypeOf(pairScores)
    bestScore := 0.U
    pairOH := 1.U
    currentOffsets := offsetPairs.head
    issuedPairs := 0.U
    activeOffset := bestOffset.asUInt
  }
  io.phaseEndPulse := phaseEnd
  io.phaseBestOffsetCommitted := bestOffset.asUInt
  io.prefetchOffset := activeOffset

  XSPerfAccumulate("teacher_phases", phaseEnd)
  XSPerfAccumulate("teacher_saturated_phases", phaseEnd && bestScore === scoreMax.U)
  XSPerfAccumulate("teacher_offset_tests", Mux(valid, 2.U, 0.U))
  XSPerfAccumulate("teacher_offset_hits", Mux(valid, PopCount(hits), 0.U))
  XSPerfAccumulate("teacher_boundary_wait_cycles", waitingForBoundary)
  emitOffsetDistCounters("teacher_best_offset", bestOffset, phaseEnd)
}

class StudentPoolEntry(implicit p: Parameters) extends BOPBundle {
  val valid = Bool()
  val offset = SInt(offsetWidth.W)
  val conf = UInt(studentConfBits.W)
  val coverage = UInt(phaseCountBits.W)
}

class BopStudent(implicit p: Parameters) extends BOPModule {
  val io = IO(new Bundle {
    val ready = Output(Bool())
    val hits = Flipped(Valid(UInt(studentPoolSize.W)))
    val offsets = Output(Vec(studentPoolSize, SInt(offsetWidth.W)))
    val valids = Output(UInt(studentPoolSize.W))
    val teacherPhaseEnd = Input(Bool())
    val teacherBestOffset = Input(UInt(offsetWidth.W))
    val selectedOffset = Output(UInt(offsetWidth.W))
    val selectedValid = Output(Bool())
    val selectedSecondOffset = Output(SInt(offsetWidth.W))
    val selectedSecondValid = Output(Bool())
  })

  private val pool = RegInit(VecInit(Seq.fill(studentPoolSize)(0.U.asTypeOf(new StudentPoolEntry))))
  private val trainCount = RegInit(0.U(phaseCountBits.W))
  private val validMask = VecInit(pool.map(_.valid)).asUInt
  private val hitMask = io.hits.bits & validMask
  io.offsets := VecInit(pool.map(_.offset))
  io.valids := validMask

  // Phase end follows the final response. Freeze the pool through both reductions.
  // SelectByFn(pipe=true) registers each tree level except the last one.
  private val rankLatency = log2Ceil(studentPoolSize) - 1
  private val rankDone = ShiftRegister(io.teacherPhaseEnd, rankLatency, false.B, true.B)
  private val pairStart = RegNext(rankDone, false.B)
  private val pairDone = ShiftRegister(pairStart, rankLatency, false.B, true.B)
  private val commit = RegNext(pairDone, false.B)
  private val settling = RegInit(false.B)
  when(io.teacherPhaseEnd) { settling := true.B }
  when(commit) { settling := false.B }
  io.ready := !settling && !io.teacherPhaseEnd
  assert(!(io.hits.valid && !io.ready))

  // Only 28 unique pair counters. For a fixed primary, minimizing misses by both
  // candidates maximizes marginal coverage without subtracting seven overlaps.
  private val pairMisses = Wire(Vec(studentPoolSize, Vec(studentPoolSize, UInt(phaseCountBits.W))))
  for (i <- pool.indices) {
    pairMisses(i)(i) := 0.U
    for (j <- 0 until i) {
      val misses = RegInit(0.U(phaseCountBits.W))
      when(commit) {
        misses := 0.U
      }.elsewhen(io.hits.valid && !hitMask(i) && !hitMask(j)) {
        misses := misses + 1.U
      }
      pairMisses(i)(j) := misses
      pairMisses(j)(i) := misses
    }
  }
  when(io.hits.valid) {
    trainCount := trainCount + 1.U
    for (i <- pool.indices) {
      when(hitMask(i)) { pool(i).coverage := pool(i).coverage + 1.U }
    }
  }

  // Compare score and tie-break in parallel. Each level of the tree preserves
  // slot order, so a complete tie goes to the lower slot without another comparator.
  private def select(
    name:    String,
    mask:    UInt,
    score:   Seq[UInt],
    tie:     Seq[UInt],
    largest: Boolean = false
  ): ValidIO[UInt] = {
    val slots = pool.indices.map { i =>
      val slot = Wire(Valid(UInt(studentPoolIdxBits.W)))
      slot.valid := mask(i)
      slot.bits := i.U
      slot
    }
    val keys = score.zip(tie).map { case (s, t) => Cat(s, t) }
    val tieBits = tie.head.getWidth
    def prefer(a: UInt, b: UInt): Bool = {
      val (aScore, bScore) = (a >> tieBits, b >> tieBits)
      val (aTie, bTie) = (a(tieBits - 1, 0), b(tieBits - 1, 0))
      val wins = if (largest) aScore > bScore else aScore < bScore
      val winsTie = if (largest) aTie >= bTie else aTie <= bTie
      Mux(aScore === bScore, winsTie, wins)
    }
    SelectByFn(slots, keys, prefer, Some(name), pipe = true)
  }

  private val coverage = pool.map(_.coverage)
  private val confidence = pool.map(_.conf)
  private val distance = pool.map(_.offset.abs.asUInt(offsetWidth - 2, 0))
  private val negative = pool.map(_.offset(offsetWidth - 1))
  private val worstScore = pool.map(e => Cat(e.coverage, e.conf))
  private val nearFirst = pool.indices.map(i => Cat(distance(i), !negative(i)))
  private val farFirst = pool.indices.map(i => Cat(~distance(i), !negative(i)))
  private val best = select("bestSelect", validMask, coverage, confidence, largest = true)
  private val worst = select("worstSelect", validMask, worstScore, nearFirst)
  private val victim = select("victimSelect", validMask, confidence, farFirst)
  private val bestIdx = RegEnable(best.bits, rankDone)
  private val worstIdx = RegEnable(worst.bits, rankDone)

  // The primary index is registered before it selects a row of the pair matrix.
  private val secondaryMask = validMask & ~UIntToOH(bestIdx, studentPoolSize)
  private val second = select("secondSelect", secondaryMask, pairMisses(bestIdx), distance)
  private val secondIdx = RegEnable(second.bits, pairDone)
  private val hasSecond = RegEnable(second.valid, pairDone)

  // Choose the victim using confidence from the previous phase, before updating the pool.
  private val teacherOffset = RegEnable(io.teacherBestOffset.asSInt, io.teacherPhaseEnd)
  private val teacherInPool = pool.map(e => e.valid && e.offset === teacherOffset).reduce(_ || _)
  private val replaceIdx = RegEnable(Mux(validMask.andR, victim.bits, PriorityEncoder(~validMask)), rankDone)

  // Capture both offsets from the old pool before installing the Teacher's candidate.
  private val primary = pool(bestIdx)
  private val secondary = pool(secondIdx)
  io.selectedOffset := RegEnable(primary.offset.asUInt, 1.U(offsetWidth.W), commit)
  io.selectedValid := RegEnable(primary.valid, false.B, commit)
  io.selectedSecondOffset := RegEnable(secondary.offset, 0.S(offsetWidth.W), commit)
  io.selectedSecondValid := RegEnable(primary.valid && hasSecond, false.B, commit)

  // Confidence: 0 loser, 1 new/zero, 2 covered, 3 winner.
  when(commit) {
    trainCount := 0.U
    for ((entry, i) <- pool.zipWithIndex) {
      val baseConf = Mux(entry.coverage.orR, 2.U, 1.U)
      val hasExtremeConf = entry.conf === 0.U || entry.conf === 3.U
      entry.coverage := 0.U
      when(!teacherInPool && replaceIdx === i.U) {
        entry.valid := true.B
        entry.offset := teacherOffset
        entry.conf := 1.U
      }.elsewhen(entry.valid) {
        when(bestIdx === worstIdx) {
          entry.conf := Mux(hasExtremeConf, entry.conf, baseConf)
        }.elsewhen(bestIdx === i.U) {
          entry.conf := 3.U
        }.elsewhen(worstIdx === i.U) {
          entry.conf := 0.U
        }.otherwise {
          entry.conf := baseConf
        }
      }
    }
  }

  // XMR probes need named signals for dynamically indexed pool entries.
  private val bestCoverage = WireInit(primary.coverage)
  private val worstCoverage = WireInit(pool(worstIdx).coverage)
  private val primaryPhase = commit && primary.valid
  private val secondaryPhase = primaryPhase && hasSecond
  private val extraCoverage = trainCount - bestCoverage - pairMisses(bestIdx)(secondIdx)
  XSPerfAccumulate("student_phases", commit)
  XSPerfAccumulate("student_teacher_inserts", commit && !teacherInPool)
  XSPerfAccumulate("student_teacher_already_present", commit && teacherInPool)
  XSPerfAccumulate("student_fallback_phases", commit && !primary.valid)
  XSPerfAccumulate("student_secondary_phases", secondaryPhase)
  XSPerfAccumulate("student_primary_covered_samples", Mux(primaryPhase, bestCoverage, 0.U))
  XSPerfAccumulate("student_secondary_extra_samples", Mux(secondaryPhase, extraCoverage, 0.U))
  XSPerfHistogram("student_best_coverage", bestCoverage, primaryPhase, 0, 3072, 128)
  XSPerfHistogram("student_worst_coverage", worstCoverage, primaryPhase, 0, 3072, 128)
  XSPerfHistogram("student_coverage_gap", bestCoverage - worstCoverage, primaryPhase, 0, 768, 64)
  XSPerfHistogram("student_phase_samples", trainCount, commit, 1024, 4096, 256)
  emitOffsetDistCounters("student_best_offset", primary.offset, primaryPhase)
  emitOffsetDistCounters("student_second_offset", secondary.offset, secondaryPhase)
  for (off <- offsetList) {
    val suffix = offsetSuffix(off)
    val lanes = VecInit(pool.map(t => t.valid && t.offset === off.S(offsetWidth.W))).asUInt
    XSPerfAccumulate(s"student_trials_$suffix", io.hits.valid && lanes.orR)
    XSPerfAccumulate(s"student_hit_$suffix", io.hits.valid && (hitMask & lanes).orR)
  }
}

// Both the issue pipeline and the buffer carry line addresses. A physical
// line is available immediately on a same-page prediction, or after translation.
class BopReqBundle(implicit p: Parameters) extends BOPBundle {
  val vLine = UInt(noOffsetAddrBits.W)
  val pLine = Valid(UInt((fullAddressBits - offsetBits).W))
  val needT = Bool()
  val source = UInt(sourceIdBits.W)
  val issueOffset = SInt(offsetWidth.W)

  def matches(other: BopReqBundle): Bool =
    vLine === other.vLine && needT === other.needT && source === other.source

  def toPrefetchReq(): PrefetchReq = {
    val req = Wire(new PrefetchReq)
    val (tag, set, _) = parseFullAddress(pLine.bits << offsetBits)
    req.tag := tag
    req.set := set
    req.vaddr.foreach(_ := vLine)
    req.needT := needT
    req.source := source
    req.pfSource := DontCare // Assigned once at the buffer output.
    req.cdpPfDepth.foreach(_ := 0.U)
    req
  }
}

class PrefetchReqBuffer(implicit p: Parameters) extends BOPModule {
  val io = IO(new Bundle {
    val in_req = Flipped(Vec(2, Valid(new BopReqBundle)))
    val tlb_req = new L2ToL1TlbIO(nRespDups = 1)
    val out_req = DecoupledIO(new PrefetchReq)
    val out_issueOffset = Output(SInt(offsetWidth.W))
  })

  private val occupied = RegInit(VecInit(Seq.fill(inflightEntries)(false.B)))
  private val entries = Reg(Vec(inflightEntries, new BopReqBundle))
  private val retried = Reg(Vec(inflightEntries, Bool()))
  private val retryDelay = Reg(Vec(inflightEntries, UInt(4.W)))
  private val tlbRetryDelay = Constantin.createRecord("bop_firstTlbReplayCnt", bopParams.tlbReplayCnt)

  // S0 compares the previous raw inputs by line only, even if they were dropped.
  // Buffered and same-cycle requests must also match source and permissions.
  private val s0_req = VecInit(io.in_req.map(_.bits))
  private val s0_valid = VecInit(io.in_req.map(_.valid)).asUInt
  private val s1_req = RegNext(s0_req)
  private val s1_inputValid = RegNext(s0_valid, 0.U)
  private val s0_prevMatch = VecInit(s0_req.map { req =>
    s1_req.indices.map(i => s1_inputValid(i) && s1_req(i).vLine === req.vLine).reduce(_ || _)
  }).asUInt
  private val s0_bufferMatch = VecInit(s0_req.map { req =>
    entries.indices.map(i => occupied(i) && entries(i).matches(req)).reduce(_ || _)
  }).asUInt
  private val s0_sameCycleDuplicate = s0_valid(0) && s0_req(0).matches(s0_req(1))
  private val s0_duplicate = s0_bufferMatch | Cat(s0_sameCycleDuplicate, false.B)
  private val s0_newLines = s0_valid & ~s0_prevMatch
  private val s0_eligible = s0_newLines & ~s0_duplicate

  // Each one-hot mask reserves one slot until the S1 write. Zero means no allocation.
  private val s1_primaryOH = RegInit(0.U(inflightEntries.W))
  private val s1_secondaryOH = RegInit(0.U(inflightEntries.W))
  private val s1_reserved = s1_primaryOH | s1_secondaryOH
  private val s0_free = ~(occupied.asUInt | s1_reserved)
  private val s0_primaryOH = Mux(s0_eligible(0), PriorityEncoderOH(s0_free), 0.U)
  private val s0_secondaryOH = Mux(s0_eligible(1), PriorityEncoderOH(s0_free & ~s0_primaryOH), 0.U)
  s1_primaryOH := s0_primaryOH
  s1_secondaryOH := s0_secondaryOH

  private val tlbArb = Module(new TwoLevelRRArbiter(new L2TlbReq, inflightEntries))
  private val prefetchArb = Module(new TwoLevelRRArbiter(new PrefetchReq, inflightEntries))
  ArbPerf(tlbArb, "bop_tlb_req_arb")
  ArbPerf(prefetchArb, "bop_pf_req_arb")
  io.out_req <> prefetchArb.io.out
  io.out_req.bits.pfSource := MemReqSource.Prefetch2L2BOP.id.U
  private val issued = VecInit(prefetchArb.io.in.map(_.fire))
  io.out_issueOffset := Mux1H(issued, entries.map(_.issueOffset))

  // S0 chooses a slot, S1 sends the translation, S2 receives it and S3 checks PMP.
  tlbArb.io.out.ready := true.B
  io.tlb_req.req.valid := RegNext(tlbArb.io.out.valid)
  io.tlb_req.req.bits := RegEnable(tlbArb.io.out.bits, tlbArb.io.out.valid)
  io.tlb_req.req.bits.cmd := TlbCmd.read
  io.tlb_req.req.bits.size := 3.U
  io.tlb_req.req.bits.kill := false.B
  io.tlb_req.req.bits.no_translate := false.B
  io.tlb_req.req.bits.isPrefetch := true.B
  io.tlb_req.req_kill := false.B
  io.tlb_req.resp.ready := true.B

  private val s1_tlbOH = RegNext(VecInit(tlbArb.io.in.map(_.fire)).asUInt, 0.U)
  private val s2_tlbOH = RegNext(s1_tlbOH, 0.U)
  private val s3_tlbOH = RegNext(s2_tlbOH, 0.U)
  private val tlbInFlight = s1_tlbOH | s2_tlbOH | s3_tlbOH
  private val s3_respValid = RegNext(io.tlb_req.resp.valid)
  private val s3_resp = RegEnable(io.tlb_req.resp.bits, io.tlb_req.resp.valid)
  private val s3_tlbHit = s3_respValid && !s3_resp.miss
  private val s3_exceptions = s3_resp.excp.head
  private val s3_pmpFault = io.tlb_req.pmp_resp.ld
  private val s3_uncacheable = io.tlb_req.pmp_resp.mmio || Pbmt.isUncache(s3_resp.pbmt)
  private val s3_reject = s3_tlbHit && (
    s3_exceptions.pf.ld || s3_exceptions.gpf.ld || s3_exceptions.af.ld || s3_pmpFault || s3_uncacheable
  )
  private val s3_missOH = Mux(s3_respValid && s3_resp.miss, s3_tlbOH, 0.U)
  private val s3_retryOH = s3_missOH & ~retried.asUInt
  private val s3_secondMissOH = s3_missOH & retried.asUInt

  for ((entry, i) <- entries.zipWithIndex) {
    val translate = tlbArb.io.in(i)
    translate.valid := occupied(i) && !entry.pLine.valid && !tlbInFlight(i) && !retryDelay(i).orR
    translate.bits := 0.U.asTypeOf(translate.bits)
    translate.bits.vaddr := entry.vLine << offsetBits
    prefetchArb.io.in(i).valid := occupied(i) && entry.pLine.valid
    prefetchArb.io.in(i).bits := entry.toPrefetchReq()

    // Slot lifetime is independent of the address and retry data paths.
    when(s1_reserved(i)) {
      occupied(i) := true.B
    }.elsewhen(issued(i) || s3_secondMissOH(i) || (s3_tlbOH(i) && s3_reject)) {
      occupied(i) := false.B
    }

    val translated = s3_tlbOH(i) && s3_tlbHit && !s3_reject
    when(s1_reserved(i)) {
      entry := Mux(s1_secondaryOH(i), s1_req(1), s1_req(0))
    }.elsewhen(translated) {
      entry.pLine.valid := true.B
      entry.pLine.bits := s3_resp.paddr.head >> offsetBits
    }

    // Only the first miss starts a retry countdown.
    when(s1_reserved(i) || translated) {
      retried(i) := false.B
      retryDelay(i) := 0.U
    }.elsewhen(s3_retryOH(i)) {
      retried(i) := true.B
      retryDelay(i) := tlbRetryDelay
    }.elsewhen(occupied(i) && retryDelay(i).orR) {
      retryDelay(i) := retryDelay(i) - 1.U
    }
  }

  private val s0_allocated = Cat(s0_secondaryOH.orR, s0_primaryOH.orR)
  XSPerfAccumulate("buffer_requests", PopCount(s0_valid))
  XSPerfAccumulate("buffer_drop_prev_line", PopCount(s0_valid & s0_prevMatch))
  XSPerfAccumulate("buffer_drop_duplicate", PopCount(s0_newLines & s0_duplicate))
  XSPerfAccumulate("buffer_drop_full", PopCount(s0_eligible & ~s0_allocated))
  XSPerfAccumulate("buffer_pending_matches", PopCount(s0_valid & s0_bufferMatch))
  XSPerfAccumulate("buffer_allocations", PopCount(s1_reserved))
  XSPerfAccumulate("buffer_tlb_retries", s3_retryOH.orR)
  XSPerfAccumulate("buffer_drop_second_miss", s3_secondMissOH.orR)
  XSPerfAccumulate("buffer_drop_translation", s3_tlbOH.orR && s3_reject)
  XSPerfAccumulate("tlb_requests", io.tlb_req.req.valid)
  XSPerfAccumulate("tlb_misses", io.tlb_req.resp.valid && io.tlb_req.resp.bits.miss)
  XSPerfAccumulate("tlb_rejected_responses", s3_reject)
  XSPerfAccumulate("tlb_pmp_faults", s3_tlbHit && s3_pmpFault)
  XSPerfAccumulate("tlb_uncacheable", s3_tlbHit && s3_uncacheable)
}

class DelayQueue(name: String = "")(implicit p: Parameters) extends BOPModule {
  val io = IO(new Bundle {
    val pfCtrlOfDelayLatency = Input(UInt(10.W))
    val in = Flipped(Decoupled(UInt(noOffsetAddrBits.W)))
    val out = Decoupled(UInt(BopHistoryTable.WriteBits.W))
  })

  private val timeBits = log2Up(dQMaxLatency)
  private val countBits = log2Ceil(dQEntries + 1)
  private class Entry extends Bundle {
    val address = UInt(BopHistoryTable.WriteBits.W)
    val deadline = UInt((timeBits + 1).W)
  }

  // Timestamp the first cycle in which the old countdown would read zero.
  // The carry marks a deadline in the next timer epoch.
  private val timer = RegInit(0.U(timeBits.W))
  private val nextTick = timer +& 1.U
  private val wrap = nextTick(timeBits)
  timer := nextTick
  private val defaultLatency = Constantin.createRecord(name + "_delayQueueLatency", dQLatency)
  private val latency = Wire(UInt(timeBits.W))
  latency := Mux(io.pfCtrlOfDelayLatency.orR, io.pfCtrlOfDelayLatency, defaultLatency(9, 0))
  private val incoming = Wire(new Entry)
  incoming.address := Cat(BopHistoryTable.pageKey(io.in.bits >> 6), io.in.bits(8, 0))
  incoming.deadline := nextTick + latency

  // Entries surviving a wrap form a FIFO prefix. After two wraps even the
  // longest delay has elapsed, regardless of how long the write port stalls.
  private val head = Reg(new Entry)
  private val count = RegInit(0.U(countBits.W))
  private val beforeWrap = RegInit(0.U(countBits.W))
  private val beforeTwoWraps = RegInit(0.U(countBits.W))
  private val empty = count === 0.U
  private val full = count === dQEntries.U
  private val headTime = Cat(beforeWrap.orR, timer)
  io.out.valid := !empty && (beforeTwoWraps.orR || headTime >= head.deadline)
  io.out.bits := head.address

  // Full drops this sample even on a simultaneous dequeue. Training always proceeds.
  io.in.ready := true.B
  private val enqueue = io.in.valid && !full
  private val dequeue = io.out.fire
  private val nextCount = Mux(enqueue === dequeue, count, Mux(enqueue, count + 1.U, count - 1.U))
  private def remaining(prefix: UInt): UInt = Mux(dequeue && prefix.orR, prefix - 1.U, prefix)
  count := nextCount
  beforeWrap := Mux(wrap, nextCount, remaining(beforeWrap))
  beforeTwoWraps := Mux(wrap, remaining(beforeWrap), remaining(beforeTwoWraps))

  // The first two slots hide the synchronous read latency. Only the registered
  // head drives the deadline check. A pop fetches the third entry for the next pop.
  private val storage = Module(
    new SRAMTemplate(
      new Entry,
      set = dQEntries,
      singlePort = false,
      conflictBehavior = SRAMConflictBehavior.AssertionFail,
      hasMbist = cacheParams.hasMbist,
      hasSramCtl = cacheParams.hasSramCtl,
      suffix = Some("l2_bop_delay")
    )
  )
  private val readPtr = Counter(dQEntries)
  private val writePtr = Counter(dQEntries)
  private val read = dequeue && count > 2.U
  private val write = enqueue && Mux(dequeue, count > 2.U, count > 1.U)
  storage.io.r(read, readPtr.value)
  storage.io.w(write, incoming, writePtr.value, 1.U)
  when(read) { readPtr.inc() }
  when(write) { writePtr.inc() }

  private val second = Reg(new Entry)
  private val readValid = RegNext(read, false.B)
  private val readData = storage.io.r.resp.data.head
  when(enqueue && Mux(dequeue, count === 1.U, empty)) {
    head := incoming
  }.elsewhen(dequeue) {
    head := Mux(readValid, readData, second)
  }
  when(enqueue && Mux(dequeue, count === 2.U, count === 1.U)) {
    second := incoming
  }.elsewhen(readValid) {
    second := readData
  }

  XSPerfAccumulate("delay_queue_full_cycles", full)
  XSPerfAccumulate("delay_queue_empty_cycles", empty)
  XSPerfAccumulate("delay_queue_occupancy_sum", count)
  XSPerfAccumulate("delay_queue_enqueued", enqueue)
  XSPerfAccumulate("delay_queue_dropped_full", io.in.valid && full)
  XSPerfAccumulate("delay_queue_dequeued", dequeue)
  XSPerfAccumulate("delay_queue_write_stall_cycles", io.out.valid && !io.out.ready)
  XSPerfAccumulate("delay_queue_input_samples", io.in.valid)
  XSPerfAccumulate("delay_queue_output_valid_cycles", io.out.valid)
}

class BestOffsetPrefetch(implicit p: Parameters) extends BOPModule {
  val io = IO(new Bundle {
    val enable = Input(Bool())
    val pfCtrlOfDelayLatency = Input(UInt(10.W))
    val fdbkDegree = Input(UInt(degreeBits.W))
    val train = Flipped(DecoupledIO(new PrefetchTrain))
    val tlb_req = new L2ToL1TlbIO(nRespDups = 1)
    val req = DecoupledIO(new PrefetchReq)
    val resp = Flipped(DecoupledIO(new PrefetchResp))
  })

  private val runtimeEnable = Constantin.createRecord(s"bop_enable${cacheParams.hartId}", initValue = 1)
  private val delayQueue = Module(new DelayQueue("bop"))
  private val history = Module(new BopHistoryTable)
  private val teacher = Module(new BopTeacher)
  private val student = Module(new BopStudent)
  private val reqBuffer = Module(new PrefetchReqBuffer)

  // S0 trains both learners on the same virtual line, even when issue is disabled.
  io.train.ready := delayQueue.io.in.ready && teacher.io.ready && student.io.ready
  private val s0_train = io.train.fire
  private val s0_vLine = io.train.bits.vaddr.getOrElse(0.U(noOffsetAddrBits.W))
  private val s0_pLine = Cat(io.train.bits.tag, io.train.bits.set)
  delayQueue.io.pfCtrlOfDelayLatency := io.pfCtrlOfDelayLatency
  delayQueue.io.in.valid := s0_train
  delayQueue.io.in.bits := s0_vLine
  history.io.write <> delayQueue.io.out

  // The low lanes belong to the Teacher. The Student tests every occupied slot.
  private val teacherLanes = teacher.io.offsets.size
  history.io.query.valid := s0_train
  history.io.query.bits := s0_vLine
  history.io.laneValid := Cat(student.io.valids, Fill(teacherLanes, true.B))
  history.io.offsets := VecInit(teacher.io.offsets.toSeq ++ student.io.offsets.toSeq)
  private val response = history.io.response
  teacher.io.query := s0_train
  teacher.io.hits.valid := response.valid
  teacher.io.hits.bits := response.bits(teacherLanes - 1, 0)
  student.io.hits.valid := response.valid
  student.io.hits.bits := response.bits >> teacherLanes
  student.io.teacherPhaseEnd := teacher.io.phaseEndPulse
  student.io.teacherBestOffset := teacher.io.phaseBestOffsetCommitted

  // Offsets are signed cache-line distances. Only crossing a page needs a TLB lookup.
  private val primary = Mux(student.io.selectedValid, student.io.selectedOffset, teacher.io.prefetchOffset).asSInt
  private val secondary = student.io.selectedSecondOffset
  private val hasSecondary = student.io.selectedSecondValid && secondary =/= primary
  private val lineInPageBits = pageOffsetBits - offsetBits
  private val s0_requests = VecInit(Seq(primary, secondary).map { offset =>
    val req = Wire(new BopReqBundle)
    req.vLine := s0_vLine + offset.pad(noOffsetAddrBits).asUInt
    req.pLine.valid := (req.vLine >> lineInPageBits) === (s0_vLine >> lineInPageBits)
    req.pLine.bits := s0_pLine + offset.pad(s0_pLine.getWidth).asUInt
    req.needT := io.train.bits.needT
    req.source := io.train.bits.source
    req.issueOffset := offset
    req
  })

  // Check enable at both pipeline stages. Feedback gates the S1 requests only.
  private val enabled = io.enable && runtimeEnable.orR
  private val s0_issue = s0_train && enabled
  private val s1_valid = RegNext(VecInit(s0_issue, s0_issue && hasSecondary), VecInit(false.B, false.B))
  private val s1_requests = RegEnable(s0_requests, s0_train)
  private val feedbackAllowsIssue = io.fdbkDegree.orR
  for ((port, lane) <- reqBuffer.io.in_req.zipWithIndex) {
    port.valid := s1_valid(lane) && enabled && feedbackAllowsIssue
    port.bits := s1_requests(lane)
  }
  io.tlb_req <> reqBuffer.io.tlb_req
  io.req <> reqBuffer.io.out_req
  io.resp.ready := true.B

  XSPerfAccumulate("bitmap_student_hits", Mux(response.valid, PopCount(student.io.hits.bits), 0.U))
  XSPerfAccumulate("bitmap_student_trials", Mux(s0_train, PopCount(student.io.valids), 0.U))
  XSPerfAccumulate("bop_train", s0_train)
  XSPerfAccumulate("bop_train_teacher_wait_cycles", io.train.valid && !teacher.io.ready)
  XSPerfAccumulate("bop_train_student_wait_cycles", io.train.valid && !student.io.ready)
  XSPerfAccumulate("bop_train_valid_tlb_busy_cycles", io.train.valid && !io.tlb_req.req.ready)
  XSPerfAccumulate("bop_issue_disabled_samples", s0_train && !enabled)
  XSPerfAccumulate("bop_student_selected_samples", s0_train && student.io.selectedValid)
  XSPerfAccumulate("bop_feedback_dropped_requests", Mux(enabled && !feedbackAllowsIssue, PopCount(s1_valid), 0.U))
  XSPerfAccumulate("bop_req", io.req.fire)
  XSPerfAccumulate("bop_resp", io.resp.fire)
  emitOffsetDistCounters("prefetch_sent_issue_offset", reqBuffer.io.out_issueOffset, io.req.fire)
}
