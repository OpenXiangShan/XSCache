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
  CircularQueuePtr,
  Constantin,
  HasCircularQueuePtrHelper,
  MemReqSource,
  SelectByFn,
  TwoLevelRRArbiter,
  XORFold,
  XSPerfAccumulate,
  XSPerfHistogram
}
import utility.sram.SRAMTemplate
import org.chipsalliance.cde.config.Parameters
import chisel3._
import chisel3.util._
import xscache.coupledL2.{L2TlbReq, L2ToL1TlbIO, Pbmt, TlbCmd}
import xscache.coupledL2.utils.DRRIP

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

  def minOffset = -192
  def maxOffset = 256
  def offsetWidth = log2Ceil(maxOffset + 1) + 1
  def scoreMax = (1 << scoreBits) - 1
  def scoreTableIdxBits = log2Up(offsetList.size)
  def phaseCountBits = log2Ceil(offsetList.size / 2 * roundMax + 1)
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
  val historyTagBits = 10
  val queryLatency = 6 // S0 request through the registered S5 response
  def pageKey(page: UInt): UInt = Cat(XORFold(page >> 6, historyTagBits), page(5, 3))
  def encodeWriteAddr(addrNoOff: UInt): UInt = Cat(pageKey(addrNoOff >> 6), addrNoOff(8, 0))
}

class BopQueryResp(lanes: Int)(implicit p: Parameters) extends BOPBundle {
  val ptr = UInt(scoreTableIdxBits.W)
  val hits = UInt(lanes.W)
}

class BopHistoryTable(implicit p: Parameters) extends BOPModule {
  import BopHistoryTable._

  val bankCount = 8
  val setsPerBank = 8
  val waysPerSet = 4
  val blocksPerPage = 64
  val writeBits = historyTagBits + log2Ceil(setsPerBank) + log2Ceil(bankCount) + log2Ceil(blocksPerPage)
  val lanes = 2 + studentPoolSize
  require(blockBytes == 64 && cacheParams.pageBytes == 4096)
  require(offsetList.forall(d => d >= minOffset && d <= maxOffset))

  val io = IO(new Bundle {
    val queryReq = Flipped(Valid(new Bundle {
      val addrNoOff = UInt(noOffsetAddrBits.W)
      val ptr = UInt(scoreTableIdxBits.W)
      val offsets = Vec(lanes, SInt(offsetWidth.W))
      val offsetValidMask = UInt(lanes.W)
    }))
    val writeReq = Flipped(Decoupled(UInt(writeBits.W)))
    val queryResp = Valid(new BopQueryResp(lanes))
  })

  class Query extends Bundle {
    val ptr = UInt(scoreTableIdxBits.W)
    val offsetValidMask = UInt(lanes.W)
    val bank = Vec(lanes, UInt(log2Ceil(bankCount).W))
    val block = Vec(lanes, UInt(log2Ceil(blocksPerPage).W))
  }

  val tables = Seq.tabulate(bankCount) { b =>
    Module(
      new SRAMTemplate(
        UInt(blocksPerPage.W),
        set = setsPerBank * waysPerSet,
        singlePort = true,
        useBitmask = true,
        hasMbist = cacheParams.hasMbist,
        hasSramCtl = cacheParams.hasSramCtl,
        suffix = Some("l2_bop_history")
      )
    ).suggestName(s"historyBanks_${b}_bits")
  }
  val tags = Reg(Vec(bankCount, Vec(setsPerBank, Vec(waysPerSet, UInt(historyTagBits.W)))))
  val valids = RegInit(0.U.asTypeOf(Vec(bankCount, Vec(setsPerBank, UInt(waysPerSet.W)))))
  val policy = new DRRIP(waysPerSet)
  val rrpv = RegInit(0.U.asTypeOf(Vec(bankCount, Vec(setsPerBank, Vec(waysPerSet, UInt(2.W))))))
  val psel = RegInit(15.U(5.W))
  val brripLfsr = RegInit(1.U(8.W))

  // S0: all offsets target pages in [page - 4, page + 3], one page per bank.
  val s0_valid = io.queryReq.valid
  val s0_addrNoOff = io.queryReq.bits.addrNoOff
  val s0_page = s0_addrNoOff >> 6
  val s0_query = Wire(new Query)
  s0_query.ptr := io.queryReq.bits.ptr
  s0_query.offsetValidMask := io.queryReq.bits.offsetValidMask
  for ((offset, i) <- io.queryReq.bits.offsets.zipWithIndex) {
    val addr = s0_addrNoOff(8, 0) - offset.asUInt(8, 0)
    s0_query.bank(i) := addr(8, 6)
    s0_query.block(i) := addr(5, 0)
  }

  // S1: banks below the first bank wrap into the next group of eight pages.
  val s1_valid = RegNext(s0_valid, false.B)
  val s1_query = RegEnable(s0_query, s0_valid)
  val s1_firstPage = RegEnable(s0_page - 4.U, s0_valid)
  val s1_lastPage = RegEnable(s0_page + 3.U, s0_valid)
  val s1_firstKey = pageKey(s1_firstPage)
  val s1_lastKey = pageKey(s1_lastPage)
  val s1_readBanks = VecInit(s1_query.bank.zipWithIndex.map { case (bank, i) =>
    Mux(s1_valid && s1_query.offsetValidMask(i), UIntToOH(bank), 0.U)
  }).reduceTree(_ | _)

  // Reads take priority. Hold a conflicting write until its bank is free.
  val s1_writeValid = RegInit(false.B)
  val s1_writeAddr = RegEnable(io.writeReq.bits, io.writeReq.fire)
  val s1_writeSet = s1_writeAddr(11, 9)
  val s1_writeBank = s1_writeAddr(8, 6)
  val s1_writeBanks = Mux(s1_writeValid, UIntToOH(s1_writeBank) & ~s1_readBanks, 0.U)
  val s1_writeFire = s1_writeBanks.orR
  io.writeReq.ready := !s1_writeValid || s1_writeFire
  when(io.writeReq.ready) { s1_writeValid := io.writeReq.valid }

  val s1_keys = VecInit(tables.indices.map { bank =>
    val readKey = Mux(bank.U < s1_firstPage(2, 0), s1_lastKey, s1_firstKey)
    Mux(s1_readBanks(bank), readKey, s1_writeAddr >> 9)
  })

  // S2: compare tags and select one SRAM row per bank.
  val s2_valid = RegNext(s1_valid, false.B)
  val s2_query = RegEnable(s1_query, s1_valid)
  val s2_readBanks = RegNext(s1_readBanks, 0.U)
  val s2_writeBanks = RegNext(s1_writeBanks, 0.U)
  val s2_writeBlock = RegEnable(s1_writeAddr(5, 0), s1_writeFire)
  val s2_keys = VecInit(tables.indices.map { bank =>
    RegEnable(s1_keys(bank), s1_readBanks(bank) || s1_writeBanks(bank))
  })

  // Look up all ways of the selected set in each bank.
  val s2_sets = s2_keys.map(_(2, 0))
  val s2_tags = s2_keys.map(_ >> 3)
  val s2_valids = tables.indices.map(bank => valids(bank)(s2_sets(bank)))
  val s2_hitWayOH = tables.indices.map { bank =>
    val tagMatch = VecInit(tags(bank)(s2_sets(bank)).map(_ === s2_tags(bank))).asUInt
    tagMatch & s2_valids(bank)
  }

  val s2_tagHits = VecInit(s2_hitWayOH.map(_.orR)).asUInt
  val s2_full = VecInit(s2_valids.map(_.andR)).asUInt
  val s2_readHits = s2_readBanks & s2_tagHits
  val s2_writeHits = s2_writeBanks & s2_tagHits
  val s2_allocate = s2_writeBanks & ~s2_tagHits
  val s2_replace = s2_allocate & s2_full
  val s2_writeBit = UIntToOH(s2_writeBlock)
  val s2_writeMask = Mux(s2_allocate.orR, Fill(blocksPerPage, true.B), s2_writeBit)

  // The two diagonals are leaders. Every leader allocation votes for the other policy, including cold fills.
  val s2_srripLeader = RegEnable(s1_writeSet === s1_writeBank, s1_writeFire)
  val s2_brripLeader = RegEnable(s1_writeSet === ~s1_writeBank, s1_writeFire)
  val s2_useBrrip = s2_brripLeader || (!s2_srripLeader && psel(4))
  val nextLfsr = (brripLfsr >> 1) ^ Mux(brripLfsr(0), "hb8".U, 0.U)
  val s2_insertRrpv = Mux(s2_useBrrip && nextLfsr(1, 0) =/= 1.U, 3.U, 2.U)
  when(s2_allocate.orR) {
    when(s2_srripLeader && !psel.andR) { psel := psel + 1.U }
    when(s2_brripLeader && psel.orR) { psel := psel - 1.U }
    when(s2_useBrrip) { brripLfsr := nextLfsr }
  }

  // On a full-set miss, choose the first maximum RRPV and age all ways before insertion.
  val s2_rows = Wire(Vec(bankCount, UInt(log2Ceil(setsPerBank * waysPerSet).W)))
  for (bank <- tables.indices) {
    val set = s2_sets(bank)
    val current = rrpv(bank)(set)
    val victimOH = policy.get_replace_OH(current.asUInt)
    val allocWay = Mux(s2_full(bank), OHToUInt(victimOH), PriorityEncoder(~s2_valids(bank)))
    val way = Mux(s2_tagHits(bank), OHToUInt(s2_hitWayOH(bank)), allocWay)
    s2_rows(bank) := Cat(set, way)

    when(s2_allocate(bank)) {
      tags(bank)(set)(allocWay) := s2_tags(bank)
      valids(bank)(set) := s2_valids(bank) | UIntToOH(allocWay, waysPerSet)
      when(s2_full(bank)) {
        val increment = 3.U - Mux1H(victimOH, current)
        for (i <- current.indices) { current(i) := current(i) + increment }
      }
      current(allocWay) := s2_insertRrpv
    }.elsewhen(s2_readHits(bank) || s2_writeHits(bank)) {
      current(way) := 0.U
    }
  }

  // S3: drive all SRAM inputs from registers. Only one bank writes per cycle.
  val s3_valid = RegNext(s2_valid, false.B)
  val s3_query = RegEnable(s2_query, s2_valid)
  val s3_readBanks = RegNext(s2_readHits, 0.U)
  val s3_writeBanks = RegNext(s2_writeBanks, 0.U)
  val s3_rows = RegNext(s2_rows)
  val s3_writeData = RegEnable(s2_writeBit, s2_writeBanks.orR)
  val s3_writeMask = RegEnable(s2_writeMask, s2_writeBanks.orR)
  for ((table, bank) <- tables.zipWithIndex) {
    table.io.r(s3_readBanks(bank), s3_rows(bank))
    table.io.w(s3_writeBanks(bank), s3_writeData, s3_rows(bank), 1.U(1.W), s3_writeMask)
  }

  // S4: collect the raw SRAM outputs.
  val s4_valid = RegNext(s3_valid, false.B)
  val s4_query = RegEnable(s3_query, s3_valid)
  val s4_readBanks = RegNext(s3_readBanks, 0.U)
  val s4_data = VecInit(tables.map(_.io.r.resp.data.head))

  // S5: select blocks from the registered words.
  val s5_valid = RegNext(s4_valid, false.B)
  val s5_query = RegEnable(s4_query, s4_valid)
  val s5_readBanks = RegNext(s4_readBanks, 0.U)
  val s5_words = VecInit(tables.indices.map { bank =>
    val s5_data = RegEnable(s4_data(bank), s4_readBanks(bank))
    Mux(s5_readBanks(bank), s5_data, 0.U)
  })
  val s5_hits = VecInit(s5_query.bank.indices.map { i =>
    s5_words(s5_query.bank(i))(s5_query.block(i))
  }).asUInt & s5_query.offsetValidMask

  io.queryResp.valid := RegNext(s5_valid, false.B)
  io.queryResp.bits.ptr := RegEnable(s5_query.ptr, s5_valid)
  io.queryResp.bits.hits := RegEnable(s5_hits, s5_valid)

  XSPerfAccumulate("bitmap_read", s0_valid)
  XSPerfAccumulate("bitmap_write", s1_writeFire)
  XSPerfAccumulate("bitmap_parallel_read_write_cycles", s1_writeFire && s1_readBanks.orR)
  XSPerfAccumulate("bitmap_page_evictions", s2_replace.orR)
  XSPerfAccumulate("bitmap_write_stall_cycles", s1_writeValid && !s1_writeFire)
}

class BopTeacher(implicit p: Parameters) extends BOPModule {
  val io = IO(new Bundle {
    val trainFire = Input(Bool())
    val offsets = Output(Vec(2, SInt(offsetWidth.W)))
    val ptr = Output(UInt(scoreTableIdxBits.W))
    val queryResp = Flipped(Valid(new BopQueryResp(2)))
    val primaryMiss = Input(Bool())
    val selectedOffset = Output(UInt(offsetWidth.W))
    val extraOffset = Valid(SInt(offsetWidth.W))
    val phaseEndPulse = Output(Bool())
  })
  require(offsetList.nonEmpty && offsetList.size % 2 == 0)

  val offsets = VecInit(offsetList.map(_.S(offsetWidth.W)))
  val scores = RegInit(VecInit(Seq.fill(offsetList.size)(0.U(scoreBits.W))))
  val ptr = RegInit(0.U(scoreTableIdxBits.W))
  val bestScore = RegInit(0.U(scoreBits.W))
  val bestOffset = RegInit(2.S(offsetWidth.W))

  val roundFinish = ptr === (offsetList.size - 2).U
  io.ptr := ptr
  io.offsets := VecInit(offsets(ptr), offsets(ptr + 1.U))
  when(io.trainFire) {
    ptr := Mux(roundFinish, 0.U, ptr + 2.U)
  }

  val valid = io.queryResp.valid
  val respPtr = io.queryResp.bits.ptr
  val hitMask = io.queryResp.bits.hits
  val newScores = VecInit((0 until 2).map { i =>
    val oldScore = scores(respPtr + i.U)
    Mux(hitMask(i) && oldScore < scoreMax.U, oldScore + 1.U, oldScore)
  })
  val winLane = newScores(1) > newScores(0)
  val winScore = newScores(winLane)
  val offsetCount = RegInit(0.U(log2Ceil(offsetList.size * roundMax + 1).W))
  val nextOffsetCount = offsetCount + 2.U
  val nextBestOffset = Mux(winScore > bestScore, offsets(respPtr + winLane), bestOffset)
  val nextBestScore = Mux(winScore > bestScore, winScore, bestScore)
  when(valid) {
    offsetCount := nextOffsetCount
    bestOffset := nextBestOffset
    bestScore := nextBestScore
    for (i <- 0 until 2) {
      when(hitMask(i)) { scores(respPtr + i.U) := newScores(i) }
    }
  }

  val scoreSaturated = winScore === scoreMax.U
  val phaseEnd = valid && (nextOffsetCount === (offsetList.size * roundMax).U || scoreSaturated)
  val selectedOffset = RegInit(2.S(offsetWidth.W))
  when(phaseEnd) {
    ptr := 0.U
    selectedOffset := nextBestOffset
    offsetCount := 0.U
    bestScore := 0.U
    scores := 0.U.asTypeOf(scores)
  }
  io.phaseEndPulse := RegNext(phaseEnd, false.B)
  io.selectedOffset := selectedOffset.asUInt

  // Each extra hit is also a normal hit, so the normal phase limit bounds both scores.
  val extraScores     = RegInit(VecInit(Seq.fill(offsetList.size)(0.U(scoreBits.W))))
  val bestExtraScore  = RegInit(0.U(scoreBits.W))
  val bestExtraOffset = Reg(SInt(offsetWidth.W))
  val uniqueBest      = RegInit(false.B)
  val extraHits       = hitMask & Fill(2, io.primaryMiss)
  val oldExtra        = VecInit((0 until 2).map(i => extraScores(respPtr + i.U)))
  val incremented     = VecInit(oldExtra.map(_ + 1.U))

  // Scores increase by one. A new high breaks every earlier tie, unless both
  // lanes reach it together. A lane catching up makes the old high nonunique.
  val leads           = VecInit(oldExtra.indices.map(i => extraHits(i) && oldExtra(i) === bestExtraScore)).asUInt
  val ties            = VecInit(oldExtra.indices.map(i => extraHits(i) && incremented(i) === bestExtraScore)).asUInt
  val nextUnique      = Mux(leads.orR, leads.xorR, uniqueBest && !ties.orR)
  val nextExtraOffset = Mux(leads.orR, offsets(respPtr + leads(1)), bestExtraOffset)
  when(phaseEnd) {
    extraScores    := 0.U.asTypeOf(extraScores)
    bestExtraScore := 0.U
    uniqueBest     := false.B
  }.elsewhen(valid) {
    for (i <- oldExtra.indices) {
      when(extraHits(i)) { extraScores(respPtr + i.U) := incremented(i) }
    }
    when(leads.orR) {
      bestExtraScore  := bestExtraScore + 1.U
      bestExtraOffset := nextExtraOffset
    }
    uniqueBest := nextUnique
  }
  // Unique starts false, so a recommendation always has a positive score.
  io.extraOffset.valid := RegNext(phaseEnd && nextUnique, false.B)
  io.extraOffset.bits := RegEnable(nextExtraOffset, phaseEnd && nextUnique)

  XSPerfAccumulate("teacher_extra_hits", Mux(valid, PopCount(extraHits), 0.U))
  XSPerfAccumulate("teacher_extra_unique", io.extraOffset.valid)
  XSPerfAccumulate("teacher_extra_tied", phaseEnd && (bestExtraScore.orR || leads.orR) && !nextUnique)
  XSPerfAccumulate("teacher_phases", phaseEnd)
  XSPerfAccumulate("teacher_saturated_phases", valid && scoreSaturated)
  XSPerfAccumulate("teacher_offset_tests", Mux(valid, 2.U, 0.U))
  XSPerfAccumulate("teacher_offset_hits", Mux(valid, PopCount(hitMask), 0.U))
  emitOffsetDistCounters("teacher_best_offset", selectedOffset, io.phaseEndPulse)
}

class BopStudent(implicit p: Parameters) extends BOPModule {
  val io = IO(new Bundle {
    val queryResp = Flipped(Valid(UInt(studentPoolSize.W)))
    val offsets = Output(Vec(studentPoolSize, SInt(offsetWidth.W)))
    val valids = Output(UInt(studentPoolSize.W))
    val teacherPhaseEnd = Input(Bool())
    val teacherBestOffset = Input(UInt(offsetWidth.W))
    val teacherExtra = Flipped(Valid(SInt(offsetWidth.W)))
    val primaryMiss = Output(Bool())
    val selectedOffset = Output(UInt(offsetWidth.W))
    val selectedValid = Output(Bool())
    val selectedSecondOffset = Output(SInt(offsetWidth.W))
    val selectedSecondValid = Output(Bool())
  })

  class PoolEntry extends Bundle {
    val valid = Bool()
    val offset = SInt(offsetWidth.W)
    val conf = UInt(studentConfBits.W)
    val coverage = UInt(phaseCountBits.W)

    def absOffset: UInt = offset.abs.asUInt(offsetWidth - 2, 0)
    def negative: Bool = offset < 0.S
  }

  class RankCandidate extends Bundle {
    val idx = UInt(studentPoolIdxBits.W)
    val coverage = UInt(phaseCountBits.W)
    val conf = UInt(studentConfBits.W)
    val absOffset = UInt((offsetWidth - 1).W)
    val negative = Bool()
  }

  class SecondCandidate extends Bundle {
    val offset = SInt(offsetWidth.W)
    val misses = UInt(phaseCountBits.W)
    val absOffset = UInt((offsetWidth - 1).W)
    val skipFirst = Bool()
    val skipSecond = Bool()
  }

  def isBetter(lhs: RankCandidate, rhs: RankCandidate): Bool = {
    Mux(lhs.coverage === rhs.coverage, lhs.conf >= rhs.conf, lhs.coverage > rhs.coverage)
  }

  def isWorse(lhs: RankCandidate, rhs: RankCandidate): Bool = {
    val lhsScore = Cat(lhs.coverage, lhs.conf)
    val rhsScore = Cat(rhs.coverage, rhs.conf)
    val nearer = Cat(lhs.absOffset, !lhs.negative) <= Cat(rhs.absOffset, !rhs.negative)
    Mux(lhsScore === rhsScore, nearer, lhsScore < rhsScore)
  }

  def isVictim(lhs: RankCandidate, rhs: RankCandidate): Bool = {
    val farther = Cat(lhs.absOffset, lhs.negative) >= Cat(rhs.absOffset, rhs.negative)
    Mux(lhs.conf === rhs.conf, farther, lhs.conf < rhs.conf)
  }

  def isBetterSecond(lhs: SecondCandidate, rhs: SecondCandidate): Bool = {
    Mux(lhs.misses === rhs.misses, lhs.absOffset <= rhs.absOffset, lhs.misses < rhs.misses)
  }

  def selectGroups[T <: Data](inputs: Seq[ValidIO[T]], groupSize: Int, prefer: (T, T) => Bool): Vec[ValidIO[T]] = {
    VecInit(inputs.grouped(groupSize).map { group =>
      SelectByFn(group, group.map(_.bits), prefer)
    }.toSeq)
  }

  val pool = RegInit(VecInit(Seq.fill(studentPoolSize)(0.U.asTypeOf(new PoolEntry))))
  val trainCount = RegInit(0.U(phaseCountBits.W))
  // Store each unordered pair once, for j < i.
  val pairMisses = Seq.tabulate(studentPoolSize)(i => Seq.fill(i)(RegInit(0.U(phaseCountBits.W))))

  val sLearn :: sUpdate :: Nil = Enum(2)
  val state = RegInit(sLearn)
  val phaseEnd = io.teacherPhaseEnd && trainCount.orR

  // Train on responses until the phase ends.
  val learning = state === sLearn && !phaseEnd
  val validMask = VecInit(pool.map(_.valid)).asUInt
  val hitMask = io.queryResp.bits & validMask
  val train = io.queryResp.valid && learning
  io.offsets := VecInit(pool.map(_.offset))
  io.valids := Mux(learning, validMask, 0.U)

  when(train) {
    trainCount := trainCount + 1.U
    for (i <- pool.indices) {
      when(hitMask(i)) { pool(i).coverage := pool(i).coverage + 1.U }
      for (j <- 0 until i) {
        when(!hitMask(i) && !hitMask(j)) { pairMisses(i)(j) := pairMisses(i)(j) + 1.U }
      }
    }
  }

  // S0: select the best and worst candidates in each half of the pool.
  val s0_valid = state === sLearn && phaseEnd
  val s1_valid = RegNext(s0_valid, false.B)
  val s2_valid = RegNext(s1_valid, false.B)
  when(s0_valid) {
    state := sUpdate
  }
  val teacherOffset = RegEnable(io.teacherBestOffset.asSInt, s0_valid)
  val teacherExtra = RegEnable(io.teacherExtra, s0_valid)
  val s0_rankCandidates = pool.zipWithIndex.map { case (entry, i) =>
    val in = Wire(Valid(new RankCandidate))
    in.valid := entry.valid
    in.bits.idx := i.U
    in.bits.coverage := entry.coverage
    in.bits.conf := entry.conf
    in.bits.absOffset := entry.absOffset
    in.bits.negative := entry.negative
    in
  }
  val s0_bestCandidates = selectGroups(s0_rankCandidates, 4, isBetter)
  val s0_worstCandidates = selectGroups(s0_rankCandidates, 4, isWorse)

  // Confidence and offsets are fixed during learning. Reuse the two-stage
  // victim selector to rank four slots for two winners and two insertions.
  val victimCount      = 4
  val victimStep       = RegInit(0.U(log2Ceil(2 * victimCount + 1).W))
  val victims          = RegInit(VecInit(Seq.fill(victimCount)(0.U(studentPoolSize.W))))
  val ranked           = victims.reduce(_ | _)
  val emptySlots       = ~(validMask | ranked)
  val victimCandidates = s0_rankCandidates.zipWithIndex.map { case (candidate, i) =>
    val in = WireInit(candidate)
    in.valid := candidate.valid && !ranked(i)
    in
  }
  val ranking          = victimStep < (2 * victimCount).U
  val victimGroups     = RegEnable(selectGroups(victimCandidates, 4, isVictim), ranking && !victimStep(0))
  val victim           = SelectByFn(victimGroups, victimGroups.map(_.bits), isVictim, Some("victimSelect"))
  when(s2_valid) {
    victimStep := 0.U
    victims    := 0.U.asTypeOf(victims)
  }.elsewhen(ranking) {
    victimStep := victimStep + 1.U
    when(victimStep(0)) {
      val rank = victimStep(log2Ceil(victimCount), 1)
      victims(rank) := Mux(emptySlots.orR, PriorityEncoderOH(emptySlots), UIntToOH(victim.bits.idx))
    }
  }

  // S1: remove the primary from the replacement order and secondary selection.
  val s1_bestCandidates = RegEnable(s0_bestCandidates, s0_valid)
  val s1_worstCandidates = RegEnable(s0_worstCandidates, s0_valid)
  val s1_best = SelectByFn(s1_bestCandidates, s1_bestCandidates.map(_.bits), isBetter, Some("bestSelect"))
  val s1_worst = SelectByFn(s1_worstCandidates, s1_worstCandidates.map(_.bits), isWorse, Some("worstSelect"))
  val s1_slots = VecInit((0 until victimCount - 1).map { i =>
    val skip = s1_best.valid && victims.take(i + 1).reduce(_ | _)(s1_best.bits.idx)
    Mux(skip, victims(i + 1), victims(i))
  })
  val s1_teacherMask     = VecInit(pool.map(e => e.valid && e.offset === teacherOffset)).asUInt
  val s1_reserved        = VecInit(s1_slots.take(2).map(slot => (slot & s1_teacherMask).orR))
  val s1_extraInPool     = pool.map(e => e.valid && e.offset === teacherExtra.bits).reduce(_ || _)
  val s1_newExtra        = teacherExtra.valid && teacherExtra.bits =/= teacherOffset && !s1_extraInPool

  // For a fixed primary, minimizing joint misses maximizes the secondary's extra coverage.
  val s1_misses = Wire(Vec(studentPoolSize, Vec(studentPoolSize, UInt(phaseCountBits.W))))
  for (i <- pool.indices) {
    s1_misses(i)(i) := 0.U
    for (j <- 0 until i) {
      s1_misses(i)(j) := pairMisses(i)(j)
      s1_misses(j)(i) := pairMisses(i)(j)
    }
  }
  val s1_secondCandidates = s1_misses(s1_best.bits.idx).zipWithIndex.map { case (misses, i) =>
    val in = Wire(Valid(new SecondCandidate))
    in.valid := pool(i).valid && s1_best.bits.idx =/= i.U
    in.bits.offset := pool(i).offset
    in.bits.misses := misses
    in.bits.absOffset := pool(i).absOffset
    in.bits.skipFirst := s1_slots(0)(i)
    in.bits.skipSecond := s1_slots(0)(i) || s1_slots(1)(i)
    in
  }
  val s1_secondPairs = selectGroups(s1_secondCandidates, 2, isBetterSecond)

  // S2: finish the secondary selection and latch both offsets before replacing any entry.
  val s2_bestIdx = RegEnable(s1_best.bits.idx, s1_valid)
  val s2_worstIdx = RegEnable(s1_worst.bits.idx, s1_valid)
  val s2_slots = RegEnable(s1_slots, s1_valid)
  val s2_primary = pool(s2_bestIdx)
  val s2_reserved      = RegEnable(s1_reserved, s1_valid)
  val s2_teacherInPool = RegEnable(s1_teacherMask.orR, s1_valid)
  val s2_newExtra      = RegEnable(s1_newExtra, s1_valid)
  val s2_secondPairs = RegEnable(s1_secondPairs, s1_valid)
  val s2_second = SelectByFn(s2_secondPairs, s2_secondPairs.map(_.bits), isBetterSecond, Some("secondSelect"))
  val s2_skipFirst = s2_second.valid && s2_second.bits.skipFirst
  val s2_replace = Mux(s2_skipFirst, s2_slots(1), s2_slots(0))
  val s2_nextSlot      = Mux(s2_second.valid && s2_second.bits.skipSecond, s2_slots(2), s2_slots(1))
  // The normal recommendation owns its slot even when it is already resident.
  val s2_useFirst      = s2_teacherInPool && !s2_reserved(s2_skipFirst)
  val s2_extraSlot     = Mux(s2_useFirst, s2_replace, s2_nextSlot)
  io.selectedOffset := RegEnable(s2_primary.offset.asUInt, 1.U(offsetWidth.W), s2_valid)
  io.selectedValid := RegEnable(s2_primary.valid, false.B, s2_valid)
  io.selectedSecondOffset := RegEnable(s2_second.bits.offset, 0.S(offsetWidth.W), s2_valid)
  io.selectedSecondValid := RegEnable(s2_second.valid, false.B, s2_valid)

  // The protected primary stays in the same slot throughout learning. Only
  // responses to queries made with this pool can establish a primary miss.
  val primaryReady = RegInit(0.U(BopHistoryTable.queryLatency.W))
  primaryReady   := Mux(learning, Cat(primaryReady(primaryReady.getWidth - 2, 0), io.selectedValid), 0.U)
  io.primaryMiss := train && primaryReady.head(1).asBool && !hitMask(s2_bestIdx)
  // At S1, s2_bestIdx still names the primary used to train the extra scores.
  val s2_stable      = RegEnable(io.selectedValid && s1_best.valid && s1_best.bits.idx === s2_bestIdx, s1_valid)
  val s2_insertExtra = s2_newExtra && s2_stable

  // Confidence: 0 loser, 1 new/zero, 2 covered, 3 winner.
  when(s2_valid) {
    state := sLearn
    trainCount := 0.U
    for ((entry, i) <- pool.zipWithIndex) {
      val baseConf = Mux(entry.coverage.orR, 2.U, 1.U)
      entry.coverage := 0.U
      for (misses <- pairMisses(i)) { misses := 0.U }
      val insertNormal = !s2_teacherInPool && s2_replace(i)
      val insertExtra = s2_insertExtra && s2_extraSlot(i)
      when(insertNormal || insertExtra) {
        entry.valid  := true.B
        entry.offset := Mux(insertNormal, teacherOffset, teacherExtra.bits)
        entry.conf   := 1.U
      }.elsewhen(entry.valid) {
        when(s2_bestIdx === s2_worstIdx) {
          entry.conf := baseConf
        }.elsewhen(s2_bestIdx === i.U) {
          entry.conf := 3.U
        }.elsewhen(s2_worstIdx === i.U) {
          entry.conf := 0.U
        }.otherwise {
          entry.conf := baseConf
        }
      }
    }
  }

  // Phase outcomes before inserting the teacher's offset.
  val s2_primaryValid   = s2_valid && s2_primary.valid
  val s2_secondaryValid = s2_valid && s2_second.valid
  XSPerfAccumulate("student_phases", s2_valid)
  XSPerfAccumulate("student_teacher_inserts", s2_valid && !s2_teacherInPool)
  XSPerfAccumulate("student_teacher_already_present", s2_valid && s2_teacherInPool)
  XSPerfAccumulate("student_extra_inserts", s2_valid && s2_insertExtra)
  XSPerfAccumulate("student_dual_inserts", s2_valid && s2_insertExtra && !s2_teacherInPool)
  XSPerfAccumulate("student_extra_primary_changed", s2_valid && teacherExtra.valid && !s2_stable)
  XSPerfAccumulate(
    "student_protect_primary",
    s2_valid && !s2_teacherInPool && victims(0)(s2_bestIdx) && s2_primary.valid
  )
  XSPerfAccumulate("student_protect_secondary", s2_valid && !s2_teacherInPool && s2_skipFirst)
  XSPerfAccumulate("student_fallback_phases", s2_valid && !s2_primary.valid)
  XSPerfAccumulate("student_secondary_phases", s2_secondaryValid)

  // S0-S2 can skip three responses at the start of the next teacher phase.
  val pairsPerRound  = offsetList.size / 2
  val earliestFinish = math.min((scoreMax - 1) * pairsPerRound + 1, roundMax * pairsPerRound)
  val phaseStart     = math.max(0, earliestFinish - 3) / 32 * 32
  val phaseStop      = (pairsPerRound * roundMax / 64 + 1) * 64
  XSPerfHistogram("student_phase_samples", trainCount, s2_valid, phaseStart, phaseStop, 32, left_strict = true)

  // The secondary covers primary misses minus joint misses.
  val s2_bestCoverage  = WireInit(s2_primary.coverage)
  val s2_worstCoverage = WireInit(pool(s2_worstIdx).coverage)
  val s2_coverageGap   = s2_bestCoverage - s2_worstCoverage
  val s2_extraCoverage = trainCount - s2_bestCoverage - s2_second.bits.misses
  XSPerfAccumulate("student_primary_covered_samples", Mux(s2_primaryValid, s2_bestCoverage, 0.U))
  XSPerfAccumulate("student_secondary_extra_samples", Mux(s2_secondaryValid, s2_extraCoverage, 0.U))

  XSPerfHistogram("student_best_coverage", s2_bestCoverage, s2_primaryValid, 0, phaseStop, 64)
  XSPerfHistogram("student_worst_coverage", s2_worstCoverage, s2_primaryValid, 0, phaseStop, 64)
  XSPerfHistogram("student_coverage_gap", s2_coverageGap, s2_primaryValid, 0, phaseStop, 64)
  // Extra hits cannot exceed either primary hits or primary misses.
  XSPerfHistogram("student_extra_coverage", s2_extraCoverage, s2_secondaryValid, 0, phaseStop / 2, 32)

  // Restrict fine bins to low counts so larger values do not fold into the last bin.
  XSPerfHistogram("student_worst_coverage_low", s2_worstCoverage, s2_primaryValid && s2_worstCoverage < 16.U, 0, 16, 1)
  XSPerfHistogram("student_coverage_gap_low", s2_coverageGap, s2_primaryValid && s2_coverageGap < 64.U, 0, 64, 4)
  XSPerfHistogram(
    "student_extra_coverage_low",
    s2_extraCoverage,
    s2_secondaryValid && s2_extraCoverage < 64.U,
    0,
    64,
    4
  )

  emitOffsetDistCounters("student_best_offset", s2_primary.offset, s2_primaryValid)
  emitOffsetDistCounters("student_second_offset", s2_second.bits.offset, s2_secondaryValid)

  // Count trials and hits on each training response.
  for (offset <- offsetList) {
    val suffix = offsetSuffix(offset)
    val offsetMask = VecInit(pool.map(_.offset === offset.S(offsetWidth.W))).asUInt
    XSPerfAccumulate(s"student_trials_$suffix", train && (validMask & offsetMask).orR)
    XSPerfAccumulate(s"student_hit_$suffix", train && (hitMask & offsetMask).orR)
  }
}

class BopReqBundle(implicit p: Parameters) extends BOPBundle {
  val vaddrNoOffset = UInt(noOffsetAddrBits.W)
  val paddrNoOffset = Valid(UInt((fullAddressBits - offsetBits).W))
  val needT = Bool()
  val source = UInt(sourceIdBits.W)
  val issueOffset = SInt(offsetWidth.W)

  def matches(other: BopReqBundle): Bool =
    vaddrNoOffset === other.vaddrNoOffset && needT === other.needT && source === other.source

  def toPrefetchReq(): PrefetchReq = {
    val req = Wire(new PrefetchReq)
    val (tag, set, _) = parseFullAddress(paddrNoOffset.bits << offsetBits)
    req.tag := tag
    req.set := set
    req.vaddr.foreach(_ := vaddrNoOffset)
    req.needT := needT
    req.source := source
    req.pfSource := DontCare // Assigned once at the buffer output.
    req.cdpPfDepth.foreach(_ := 0.U)
    req
  }
}

class PrefetchReqBuffer(implicit p: Parameters) extends BOPModule {
  val io = IO(new Bundle {
    val in = Flipped(Vec(2, Valid(new BopReqBundle)))
    val tlbReq = new L2ToL1TlbIO(nRespDups = 1)
    val out = DecoupledIO(new PrefetchReq)
    val outIssueOffset = Output(SInt(offsetWidth.W))
  })

  val valids = RegInit(VecInit(Seq.fill(inflightEntries)(false.B)))
  val entries = Reg(Vec(inflightEntries, new BopReqBundle))
  val replayEn = Reg(Vec(inflightEntries, Bool()))
  val replayCnt = Reg(Vec(inflightEntries, UInt(4.W)))
  val firstTlbReplayCnt = Constantin.createRecord("bop_firstTlbReplayCnt", bopParams.tlbReplayCnt)

  val s0_req = VecInit(io.in.map(_.bits))
  val s0_valid = VecInit(io.in.map(_.valid)).asUInt
  val s1_valid = RegNext(s0_valid, false.B)
  val s1_req = VecInit(s0_req.indices.map(i => RegEnable(s0_req(i), s0_valid(i))))

  val s0_prevMatch = VecInit(s0_req.map { req =>
    s1_req.indices.map(i => s1_valid(i) && s1_req(i).vaddrNoOffset === req.vaddrNoOffset).reduce(_ || _)
  }).asUInt
  val s0_bufferMatch = VecInit(s0_req.map { req =>
    entries.indices.map(i => valids(i) && entries(i).matches(req)).reduce(_ || _)
  }).asUInt
  val s0_newLines = s0_valid & ~s0_prevMatch
  val s0_eligible = s0_newLines & ~s0_bufferMatch

  val s1_primaryOH = RegInit(0.U(inflightEntries.W))
  val s1_secondaryOH = RegInit(0.U(inflightEntries.W))
  val s1_reserved = s1_primaryOH | s1_secondaryOH
  val s0_free = ~(valids.asUInt | s1_reserved)
  val s0_primaryOH = Mux(s0_eligible(0), PriorityEncoderOH(s0_free), 0.U)
  val s0_secondaryOH = Mux(s0_eligible(1), Reverse(PriorityEncoderOH(Reverse(s0_free))), 0.U)
  s1_primaryOH := s0_primaryOH
  s1_secondaryOH := s0_secondaryOH

  val tlbArb = Module(new TwoLevelRRArbiter(new L2TlbReq, inflightEntries))
  val prefetchArb = Module(new TwoLevelRRArbiter(new PrefetchReq, inflightEntries))
  ArbPerf(tlbArb, "bop_tlb_req_arb")
  ArbPerf(prefetchArb, "bop_pf_req_arb")
  io.out <> prefetchArb.io.out
  io.out.bits.pfSource := MemReqSource.Prefetch2L2BOP.id.U
  val issued = VecInit(prefetchArb.io.in.map(_.fire))
  io.outIssueOffset := Mux1H(issued, entries.map(_.issueOffset))

  tlbArb.io.out.ready := true.B
  io.tlbReq.req.valid := RegNext(tlbArb.io.out.valid)
  io.tlbReq.req.bits := RegEnable(tlbArb.io.out.bits, tlbArb.io.out.valid)
  io.tlbReq.req.bits.cmd := TlbCmd.read
  io.tlbReq.req.bits.size := 3.U
  io.tlbReq.req.bits.kill := false.B
  io.tlbReq.req.bits.no_translate := false.B
  io.tlbReq.req.bits.isPrefetch := true.B
  io.tlbReq.req_kill := false.B
  io.tlbReq.resp.ready := true.B

  val s1_tlbOH = RegNext(VecInit(tlbArb.io.in.map(_.fire)).asUInt, 0.U)
  val s2_tlbOH = RegNext(s1_tlbOH, 0.U)
  val s3_tlbOH = RegNext(s2_tlbOH, 0.U)
  val tlbInFlight = s1_tlbOH | s2_tlbOH | s3_tlbOH
  val s3_respValid = RegNext(io.tlbReq.resp.valid)
  val s3_resp = RegEnable(io.tlbReq.resp.bits, io.tlbReq.resp.valid)
  val s3_tlbHit = s3_respValid && !s3_resp.miss
  val s3_tlbMiss = s3_respValid && s3_resp.miss
  val s3_exceptions = s3_resp.excp.head
  val s3_pmpFault = io.tlbReq.pmp_resp.ld
  val s3_uncacheable = io.tlbReq.pmp_resp.mmio || Pbmt.isUncache(s3_resp.pbmt)
  val s3_reject = s3_tlbHit && (
    s3_exceptions.pf.ld || s3_exceptions.gpf.ld || s3_exceptions.af.ld || s3_pmpFault || s3_uncacheable
  )
  val missFirstReplay = Wire(Vec(inflightEntries, Bool()))
  val missDrop = Wire(Vec(inflightEntries, Bool()))
  for ((entry, i) <- entries.zipWithIndex) {
    val entryMiss = s3_tlbOH(i) && s3_tlbMiss
    missFirstReplay(i) := entryMiss && !replayEn(i)
    missDrop(i) := entryMiss && replayEn(i)

    when(s3_tlbOH(i) && s3_tlbHit && !s3_reject) {
      entry.paddrNoOffset.valid := true.B
      entry.paddrNoOffset.bits := s3_resp.paddr.head >> offsetBits
      replayEn(i) := false.B
      replayCnt(i) := 0.U
    }.elsewhen(missFirstReplay(i)) {
      replayEn(i) := true.B
      replayCnt(i) := firstTlbReplayCnt
    }

    when(valids(i) && replayCnt(i).orR) {
      replayCnt(i) := replayCnt(i) - 1.U
    }

    when(s1_reserved(i)) {
      valids(i) := true.B
      entry := Mux(s1_primaryOH(i), s1_req(0), s1_req(1))
      replayEn(i) := false.B
      replayCnt(i) := 0.U
    }.elsewhen(missDrop(i) || (s3_tlbOH(i) && s3_reject) || issued(i)) {
      valids(i) := false.B
    }
  }

  for ((entry, i) <- entries.zipWithIndex) {
    tlbArb.io.in(i).valid := valids(i) && !entry.paddrNoOffset.valid && !tlbInFlight(i) && !replayCnt(i).orR
    tlbArb.io.in(i).bits := 0.U.asTypeOf(tlbArb.io.in(i).bits)
    tlbArb.io.in(i).bits.vaddr := entry.vaddrNoOffset << offsetBits
    prefetchArb.io.in(i).valid := valids(i) && entry.paddrNoOffset.valid
    prefetchArb.io.in(i).bits := entry.toPrefetchReq()
  }

  val s1_eligible = RegInit(0.U(io.in.size.W))
  s1_eligible := s0_eligible
  val s1_allocations = PopCount(s1_reserved)
  XSPerfAccumulate("buffer_requests", PopCount(s0_valid))
  XSPerfAccumulate("buffer_drop_prev_line", PopCount(s0_valid & s0_prevMatch))
  XSPerfAccumulate("buffer_drop_duplicate", PopCount(s0_newLines & s0_bufferMatch))
  XSPerfAccumulate("buffer_drop_full", PopCount(s1_eligible) - s1_allocations)
  XSPerfAccumulate("buffer_pending_matches", PopCount(s0_valid & s0_bufferMatch))
  XSPerfAccumulate("buffer_allocations", s1_allocations)
  XSPerfAccumulate("buffer_tlb_retries", missFirstReplay.asUInt.orR)
  XSPerfAccumulate("buffer_drop_second_miss", missDrop.asUInt.orR)
  XSPerfAccumulate("buffer_drop_translation", s3_tlbOH.orR && s3_reject)
  XSPerfAccumulate("tlb_requests", io.tlbReq.req.valid)
  XSPerfAccumulate("tlb_misses", io.tlbReq.resp.valid && io.tlbReq.resp.bits.miss)
  XSPerfAccumulate("tlb_rejected_responses", s3_reject)
  XSPerfAccumulate("tlb_pmp_faults", s3_tlbHit && s3_pmpFault)
  XSPerfAccumulate("tlb_uncacheable", s3_tlbHit && s3_uncacheable)
}

class DelayQueue(addrBits: Int)(implicit p: Parameters) extends BOPModule with HasCircularQueuePtrHelper {
  val io = IO(new Bundle {
    val pfCtrlOfDelayLatency = Input(UInt(10.W))
    val in = Flipped(Decoupled(UInt(addrBits.W)))
    val out = Decoupled(UInt(addrBits.W))
  })

  val latencyBits = log2Up(dQMaxLatency)
  val timeBits = latencyBits + 1
  class Entry extends Bundle {
    val address = UInt(addrBits.W)
    val deadline = UInt(timeBits.W)
  }

  class DelayQueuePtr extends CircularQueuePtr[DelayQueuePtr](dQEntries)

  val defaultLatency = Constantin.createRecord("bop_delayQueueLatency", dQLatency)
  val latency = Wire(UInt(latencyBits.W))
  latency := Mux(io.pfCtrlOfDelayLatency.orR, io.pfCtrlOfDelayLatency, defaultLatency(9, 0))

  val timer = RegInit(0.U(timeBits.W))
  timer := timer + 1.U

  val entries = Reg(Vec(dQEntries, new Entry))
  val deqPtr = RegInit(0.U.asTypeOf(new DelayQueuePtr))
  val readyPtr = RegInit(0.U.asTypeOf(new DelayQueuePtr))
  val enqPtr = RegInit(0.U.asTypeOf(new DelayQueuePtr))
  val full = isFull(enqPtr, deqPtr)
  val enqueue = io.in.valid && !full
  val dequeue = io.out.fire
  val markReady = readyPtr =/= enqPtr && (timer - entries(readyPtr.value).deadline).asSInt >= 0.S

  io.in.ready := true.B
  io.out.valid := deqPtr =/= readyPtr || markReady
  io.out.bits := entries(deqPtr.value).address

  when(enqueue) {
    entries(enqPtr.value).address := io.in.bits
    entries(enqPtr.value).deadline := timer + latency + 1.U
    enqPtr := enqPtr + 1.U
  }
  when(markReady) {
    readyPtr := readyPtr + 1.U
  }
  when(dequeue) {
    deqPtr := deqPtr + 1.U
  }

  XSPerfAccumulate("delay_queue_occupancy_sum", distanceBetween(enqPtr, deqPtr))
  XSPerfAccumulate("delay_queue_enq", enqueue)
  XSPerfAccumulate("delay_queue_deq", dequeue)
  XSPerfAccumulate("delay_queue_full_cycles", full)
  XSPerfAccumulate("delay_queue_dropped_full", io.in.valid && full)
  XSPerfAccumulate("delay_queue_output_valid_cycles", io.out.valid)
  XSPerfAccumulate("delay_queue_write_stall_cycles", io.out.valid && !io.out.ready)
}

class BestOffsetPrefetch(implicit p: Parameters) extends BOPModule {
  val io = IO(new Bundle {
    val enable = Input(Bool())
    val pfCtrlOfDelayLatency = Input(UInt(10.W))
    val fdbkDegree = Input(UInt(degreeBits.W))
    val train = Flipped(DecoupledIO(new PrefetchTrain))
    val tlbReq = new L2ToL1TlbIO(nRespDups = 1)
    val req = DecoupledIO(new PrefetchReq)
    val resp = Flipped(DecoupledIO(new PrefetchResp))
  })

  val constEnable = Constantin.createRecord(s"bop_enable${cacheParams.hartId}", initValue = true)
  val history = Module(new BopHistoryTable)
  val delayQueue = Module(new DelayQueue(history.io.writeReq.bits.getWidth))
  val teacher = Module(new BopTeacher)
  val student = Module(new BopStudent)
  val reqBuffer = Module(new PrefetchReqBuffer)

  io.train.ready := delayQueue.io.in.ready
  val s0_fire = io.train.fire
  val s0_oldFullAddrNoOff = io.train.bits.vaddr.getOrElse(0.U(noOffsetAddrBits.W))
  val s0_oldAddrNoOff = Cat(io.train.bits.tag, io.train.bits.set)
  delayQueue.io.pfCtrlOfDelayLatency := io.pfCtrlOfDelayLatency
  delayQueue.io.in.valid := s0_fire
  delayQueue.io.in.bits := BopHistoryTable.encodeWriteAddr(s0_oldFullAddrNoOff)
  history.io.writeReq <> delayQueue.io.out

  val teacherLanes = teacher.io.offsets.size
  val queryResp = history.io.queryResp
  history.io.queryReq.valid := s0_fire
  history.io.queryReq.bits.addrNoOff := s0_oldFullAddrNoOff
  history.io.queryReq.bits.ptr := teacher.io.ptr
  history.io.queryReq.bits.offsetValidMask := Cat(student.io.valids, Fill(teacherLanes, true.B))
  history.io.queryReq.bits.offsets := VecInit(teacher.io.offsets.toSeq ++ student.io.offsets.toSeq)
  teacher.io.trainFire := s0_fire
  teacher.io.queryResp.valid := queryResp.valid
  teacher.io.queryResp.bits.ptr := queryResp.bits.ptr
  teacher.io.queryResp.bits.hits := queryResp.bits.hits(teacherLanes - 1, 0)
  teacher.io.primaryMiss := student.io.primaryMiss
  student.io.queryResp.valid := queryResp.valid
  student.io.queryResp.bits := queryResp.bits.hits(queryResp.bits.hits.getWidth - 1, teacherLanes)
  student.io.teacherPhaseEnd := teacher.io.phaseEndPulse
  student.io.teacherBestOffset := teacher.io.selectedOffset
  student.io.teacherExtra := teacher.io.extraOffset

  val primary = Mux(student.io.selectedValid, student.io.selectedOffset, teacher.io.selectedOffset).asSInt
  val secondary = student.io.selectedSecondOffset
  val hasSecondary = student.io.selectedSecondValid && secondary =/= primary
  val s0_oldVPN = getPPN(s0_oldFullAddrNoOff << offsetBits)
  val s0_requests = VecInit(Seq(primary, secondary).map { offset =>
    val req = Wire(new BopReqBundle)
    req.vaddrNoOffset := s0_oldFullAddrNoOff + offset.pad(noOffsetAddrBits).asUInt
    req.paddrNoOffset.valid := getPPN(req.vaddrNoOffset << offsetBits) === s0_oldVPN
    req.paddrNoOffset.bits := s0_oldAddrNoOff + offset.pad(s0_oldAddrNoOff.getWidth).asUInt
    req.needT := io.train.bits.needT
    req.source := io.train.bits.source
    req.issueOffset := offset
    req
  })

  val enabled = io.enable && constEnable
  val feedbackAllowsIssue = io.fdbkDegree.orR
  val s0_issue = s0_fire && enabled && feedbackAllowsIssue
  val s0_issueMask = VecInit(s0_issue, s0_issue && hasSecondary)
  val s1_issue = RegNext(s0_issueMask, VecInit(false.B, false.B))
  val s1_requests = VecInit(s0_requests.indices.map(i => RegEnable(s0_requests(i), s0_issueMask(i))))
  for ((port, lane) <- reqBuffer.io.in.zipWithIndex) {
    port.valid := s1_issue(lane)
    port.bits := s1_requests(lane)
  }
  io.tlbReq <> reqBuffer.io.tlbReq
  io.req <> reqBuffer.io.out
  io.resp.ready := true.B

  XSPerfAccumulate("bitmap_student_hits", Mux(queryResp.valid, PopCount(student.io.queryResp.bits), 0.U))
  XSPerfAccumulate("bitmap_student_trials", Mux(s0_fire, PopCount(student.io.valids), 0.U))
  XSPerfAccumulate("bop_train", s0_fire)
  XSPerfAccumulate("bop_train_valid_tlb_busy_cycles", io.train.valid && !io.tlbReq.req.ready)
  XSPerfAccumulate("bop_issue_disabled_samples", s0_fire && !enabled)
  XSPerfAccumulate("bop_student_selected_samples", s0_fire && student.io.selectedValid)
  XSPerfAccumulate("bop_feedback_dropped_requests",
    Mux(s0_fire && enabled && !feedbackAllowsIssue, Mux(hasSecondary, 2.U, 1.U), 0.U))
  XSPerfAccumulate("bop_req", io.req.fire)
  XSPerfAccumulate("bop_resp", io.resp.fire)
  emitOffsetDistCounters("prefetch_sent_issue_offset", reqBuffer.io.outIssueOffset, io.req.fire)
}
