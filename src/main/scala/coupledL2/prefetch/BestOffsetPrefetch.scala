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
  ArbPerf, ChiselDB, Constantin, MemReqSource, SelectByFn, TwoLevelRRArbiter, XSPerfAccumulate, XSPerfHistogram
}
import org.chipsalliance.cde.config.Parameters
import chisel3._
import chisel3.util._
import freechips.rocketchip.util.SeqToAugmentedSeq
import xscache.coupledL2.{L2TlbReq, L2ToL1TlbIO, Pbmt, TlbCmd}
import xscache.coupledL2.utils._

case class BOPParameters(
  scoreBits:      Int = 5,
  roundMax:       Int = 50,
  badScore:       Int = 0,
  tlbReplayCnt:   Int = 10,
  dQEntries: Int = 64,
  dQLatency: Int = 300,
  dQMaxLatency: Int = 1024,
  studentPoolSize: Int = 8,
  studentCovThreshold: Int = 0,
  issueGateEnable: Boolean = false,
  issueConfThreshold: Int = 14,
  offsetList: Seq[Int] = Seq(
    -256, -250, -243, -240, -225, -216, -200, -192, -180, -162,
    -160, -150, -147, -144, -135, -128, -125, -120, -117, -108,
    -100, -96, -91, -90, -81, -80, -75, -72, -64, -60,
    -54, -50, -48, -45, -40, -36, -32, -30, -27, -25,
    -24, -20, -18, -16, -15, -12, -10, -9, -8, -6,
    -5, -4, -3, -2, -1, 1, 2, 3, 4, 5,
    6, 8, 9, 10, 12, 15, 16, 18, 20, 24,
    25, 27, 30, 32, 36, 40, 45, 48, 50, 54,
    60, 64, 72, 75, 80, 81, 90, 91, 96, 100,
    108, 117, 120, 125, 128, 135, 144, 147, 150, 160,
    162, 180, 192, 200, 216, 225, 240, 243, 250
  )
)
    extends PrefetchParameters {
  override val hasPrefetchBit:  Boolean = true
  override val hasPrefetchSrc:  Boolean = true
  override val inflightEntries: Int = 16
}

trait HasBOPParams extends HasPrefetcherHelper {
  def bopParams = prefetchers.find {
      case p: BOPParameters => true
      case _ => false
    }.get.asInstanceOf[BOPParameters]

  def fullAddrBits = fullVAddrBits
  def noOffsetAddrBits = fullAddrBits - offsetBits
  override val REQ_FILTER_SIZE = 16

  def scoreBits = bopParams.scoreBits
  def roundMax = bopParams.roundMax
  def badScore = bopParams.badScore
  def offsetList = bopParams.offsetList
  override def inflightEntries = bopParams.inflightEntries
  def dQEntries = bopParams.dQEntries
  def dQLatency = bopParams.dQLatency
  def dQMaxLatency = bopParams.dQMaxLatency
  def studentPoolSize = bopParams.studentPoolSize
  def studentCovThreshold = bopParams.studentCovThreshold
  def issueGateEnable = bopParams.issueGateEnable
  def issueConfThreshold = bopParams.issueConfThreshold

  def scores = offsetList.length
  def offsetWidth = log2Ceil(offsetList.map(math.abs).max + 1) + 1
  def scoreMax = (1 << scoreBits) - 1
  def scoreTableIdxBits = log2Up(scores)
  def studentPoolIdxBits = log2Up(studentPoolSize)
  // Signed confidence values are -1, 0, or +1.
  def studentConfBits = 2
  def studentPhaseTrainBits = log2Up(scores * roundMax / 2 + 1)

  def signedExtend(x: UInt, width: Int): UInt = {
    if (x.getWidth >= width) {
      x
    } else {
      Cat(Fill(width - x.getWidth, x.head(1)), x)
    }
  }
}

abstract class BOPBundle(implicit val p: Parameters) extends Bundle with HasBOPParams
abstract class BOPModule(implicit val p: Parameters) extends Module with HasBOPParams {
  protected def emitOffsetDistCounters(prefix: String, offset: SInt, enable: Bool): Unit = {
    for (off <- offsetList) {
      val counterName =
        if (off < 0) prefix + "_neg_" + (-off).toString
        else prefix + "_pos_" + off.toString
      XSPerfAccumulate(counterName, enable && offset === off.S(offsetWidth.W))
    }
  }

  protected def issueConf(phaseEnd: Bool, teacherDisable: Bool): Bool = {
    val conf = RegInit(0.U(4.W))
    val confAfterDisable = Mux(conf >= 13.U, 15.U, conf + 2.U)
    val confAfterEnable = Mux(conf === 0.U, 0.U, conf - 1.U)
    val nextConf = Mux(teacherDisable, confAfterDisable, confAfterEnable)
    when(phaseEnd) {
      conf := nextConf
    }
    conf < issueConfThreshold.U
  }
}

// Two lanes consume a circular list in order. With 109 offsets the second lane
// of pair 54 starts the next round. Stop accepting queries on the final response.
class OneBopTeacher(implicit p: Parameters) extends BOPModule {
  val io = IO(new Bundle {
    val query = Input(Bool())
    val ready = Output(Bool())
    val offsets = Output(Vec(2, SInt(offsetWidth.W)))
    val hits = Input(UInt(2.W))
    val prefetchOffset = Output(UInt(offsetWidth.W))
    val prefetchDisable = Output(Bool())
    val phaseEndPulse = Output(Bool())
    val phaseBestOffsetCommitted = Output(UInt(offsetWidth.W))
    val phaseIssueEnable = Output(Bool())
  })

  private val pairsPerPhase = scores * roundMax / 2
  private val offsets = VecInit(offsetList.map(_.S(offsetWidth.W)))
  private val table = RegInit(VecInit(Seq.fill(scores)(0.U(scoreBits.W))))
  private val ptr = RegInit(0.U(scoreTableIdxBits.W))
  private val pairs = RegInit(0.U(log2Ceil(pairsPerPhase + 1).W))
  private val bestScore = RegInit(0.U(scoreBits.W))
  private val bestOffset = RegInit(2.S(offsetWidth.W))
  private val phaseEnd = RegInit(false.B)

  private def nextIndex(i: UInt): UInt = Mux(i === (scores - 1).U, 0.U, i + 1.U)
  private val indices = VecInit(ptr, nextIndex(ptr))
  io.offsets := VecInit(indices.map(i => offsets(i)))
  when(io.query) {
    ptr := nextIndex(indices(1))
    pairs := pairs + 1.U
  }

  private val valid = RegNext(io.query, false.B)
  private val tested = RegEnable(indices, io.query)
  private val updated = VecInit(tested.zipWithIndex.map { case (i, lane) =>
    val score = table(i)
    Mux(io.hits(lane) && score < scoreMax.U, score + 1.U, score)
  })
  // First in traversal order wins ties, including simultaneous score saturation.
  private val lane = updated(1) > updated(0)
  private val winner = Mux(lane, updated(1), updated(0))
  private val finish = valid && (winner === scoreMax.U || pairs === pairsPerPhase.U)
  phaseEnd := finish
  when(valid) {
    for (i <- 0 until 2) {
      when(io.hits(i)) { table(tested(i)) := updated(i) }
    }
    when(winner > bestScore) {
      bestScore := winner
      bestOffset := offsets(Mux(lane, tested(1), tested(0)))
    }
  }

  private val activeOffset = RegInit(2.U(offsetWidth.W))
  private val disabled = RegInit(false.B)
  when(phaseEnd) {
    table.foreach(_ := 0.U)
    bestScore := 0.U
    ptr := 0.U
    pairs := 0.U
    activeOffset := bestOffset.asUInt
    disabled := bestScore < badScore.U
  }
  io.ready := !finish && !phaseEnd
  io.phaseEndPulse := phaseEnd
  io.phaseBestOffsetCommitted := bestOffset.asUInt
  io.phaseIssueEnable := bestScore >= badScore.U
  io.prefetchOffset := activeOffset
  io.prefetchDisable := disabled

  XSPerfAccumulate("total_learn_phase", phaseEnd)
  XSPerfAccumulate("total_bop_disable", phaseEnd && !io.phaseIssueEnable)
  XSPerfAccumulate("total_bop_high_confidence", phaseEnd && bestScore === scoreMax.U)
  XSPerfAccumulate("teacher_tests", Mux(valid, 2.U, 0.U))
  XSPerfAccumulate("teacher_hits", Mux(valid, PopCount(io.hits), 0.U))
  emitOffsetDistCounters("teacher_best_offset", bestOffset, phaseEnd)
}

class StudentPoolEntry(implicit p: Parameters) extends BOPBundle {
  val valid = Bool()
  val offset = SInt(offsetWidth.W)
  val absOffset = UInt(offsetWidth.W)
  val conf = SInt(studentConfBits.W)
  val lastPhaseCov = UInt(studentPhaseTrainBits.W)
  val curPhaseCov = UInt(studentPhaseTrainBits.W)
}

class StudentCoverageLearner(name: String = "")(implicit p: Parameters) extends BOPModule {
  require(studentCovThreshold >= 0 && studentCovThreshold <= 5, s"$name studentCovThreshold must be in [0, 5]")

  val io = IO(new Bundle {
    val query = Input(Bool())
    val ready = Output(Bool())
    val hits = Input(UInt(studentPoolSize.W))
    val offsets = Output(Vec(studentPoolSize, SInt(offsetWidth.W)))
    val valids = Output(UInt(studentPoolSize.W))
    val teacherPhaseEnd = Input(Bool())
    val teacherBestOffset = Input(UInt(offsetWidth.W))
    val teacherIssueEnable = Input(Bool())
    val selectedOffset = Output(UInt(offsetWidth.W))
    val selectedValid = Output(Bool())
    val selectedEnable = Output(Bool())
    val selectedSecondOffset = Output(SInt(offsetWidth.W))
    val selectedSecondValid = Output(Bool())
  })

  private def absOffset(offset: SInt): UInt = {
    Mux(offset < 0.S, (-offset).asUInt, offset.asUInt)
  }

  private def isBetter(lhs: StudentPoolEntry, rhs: StudentPoolEntry): Bool = {
    (lhs.curPhaseCov > rhs.curPhaseCov) ||
      (lhs.curPhaseCov === rhs.curPhaseCov && (
        (lhs.conf > rhs.conf) ||
          (lhs.conf === rhs.conf && (
            (lhs.absOffset < rhs.absOffset) ||
              (lhs.absOffset === rhs.absOffset && lhs.offset < rhs.offset)
          ))
      ))
  }

  private def isWorse(lhs: StudentPoolEntry, rhs: StudentPoolEntry): Bool = {
    (lhs.curPhaseCov < rhs.curPhaseCov) ||
      (lhs.curPhaseCov === rhs.curPhaseCov && (
        (lhs.conf < rhs.conf) ||
          (lhs.conf === rhs.conf && (
            (lhs.absOffset < rhs.absOffset) ||
              (lhs.absOffset === rhs.absOffset && lhs.offset < rhs.offset)
          ))
      ))
  }

  // Replacement is confidence-first; it is independent of phase winner/loser ranking.
  private def isVictim(lhs: StudentPoolEntry, rhs: StudentPoolEntry): Bool = {
    (lhs.conf < rhs.conf) ||
      (lhs.conf === rhs.conf && (
        (lhs.lastPhaseCov < rhs.lastPhaseCov) ||
          (lhs.lastPhaseCov === rhs.lastPhaseCov && (
            (lhs.absOffset > rhs.absOffset) ||
              (lhs.absOffset === rhs.absOffset && lhs.offset < rhs.offset)
          ))
      ))
  }

  private def covThresholdMet(selectedCov: UInt, trainCount: UInt): Bool = {
    if (studentCovThreshold == 0) {
      true.B
    } else {
      selectedCov >= (trainCount >> studentCovThreshold)
    }
  }

  val pool = RegInit(VecInit(Seq.fill(studentPoolSize)(0.U.asTypeOf(new StudentPoolEntry))))
  val selectedOffset = RegInit(1.S(offsetWidth.W))
  val selectedValid = RegInit(false.B)
  val selectedEnable = RegInit(false.B)
  val selectedSecondOffset = RegInit(0.S(offsetWidth.W))
  val selectedSecondValid = RegInit(false.B)
  val phaseTrainCount = RegInit(0.U(studentPhaseTrainBits.W))
  val endHasMatch = RegInit(false.B)
  val endIssueEn = RegInit(false.B)
  val endHasFree = RegInit(false.B)
  val endFreeIdx = RegInit(0.U(studentPoolIdxBits.W))
  val endVictimIdx = RegInit(0.U(studentPoolIdxBits.W))
  val endWorstIdx = RegInit(0.U(studentPoolIdxBits.W))
  val endBestIdx = RegInit(0.U(studentPoolIdxBits.W))
  val endRunnerIdx = RegInit(0.U(studentPoolIdxBits.W))
  val endRunnerValid = RegInit(false.B)
  val endTrainCount = RegInit(0.U(studentPhaseTrainBits.W))
  val endTeacherOffset = RegInit(0.U(offsetWidth.W))

  val s_training :: s_phaseEnd :: Nil = Enum(2)
  val state = RegInit(s_training)
  io.ready := state === s_training && !io.teacherPhaseEnd
  io.offsets := VecInit(pool.map(_.offset))
  io.valids := VecInit(pool.map(_.valid)).asUInt
  val s1_queryValid = RegNext(io.query, false.B)
  val s1_hitMask = io.hits

  val selectInputs = (0 until studentPoolSize).map { i =>
    val in = Wire(Valid(UInt(studentPoolIdxBits.W)))
    in.valid := pool(i).valid
    in.bits := i.U
    in
  }
  // The last response has updated the counters when phaseEnd is asserted.
  val bestIdx = SelectByFn(selectInputs, pool.toSeq, isBetter, Some("bestSelect"))
  val worstIdx = SelectByFn(selectInputs, pool.toSeq, isWorse, Some("worstSelect"))
  val victimIdx = SelectByFn(selectInputs, pool.toSeq, isVictim, Some("victimSelect"))
  val overlap = Wire(Vec(studentPoolSize, Vec(studentPoolSize, UInt(studentPhaseTrainBits.W))))
  for (i <- pool.indices) {
    overlap(i)(i) := pool(i).curPhaseCov
    for (j <- 0 until i) {
      val both = RegInit(0.U(studentPhaseTrainBits.W))
      when(io.teacherPhaseEnd) {
        both := 0.U
      }.elsewhen(s1_queryValid && s1_hitMask(i) && s1_hitMask(j)) {
        both := both + 1.U
      }
      overlap(i)(j) := both
      overlap(j)(i) := both
    }
  }

  // Rank the other candidates by coverage not already provided by the primary offset.
  val marginalPool = Wire(Vec(studentPoolSize, new StudentPoolEntry))
  for (i <- pool.indices) {
    marginalPool(i) := pool(i)
    marginalPool(i).curPhaseCov := pool(i).curPhaseCov - overlap(bestIdx.bits)(i)
  }
  val runnerInputs = selectInputs.zipWithIndex.map { case (in, i) =>
    val item = WireInit(in)
    item.valid := in.valid && bestIdx.valid && bestIdx.bits =/= i.U
    item
  }
  val runner = SelectByFn(runnerInputs, marginalPool.toSeq, isBetter, Some("marginalSelect"))
  val extra = marginalPool(runner.bits).curPhaseCov
  XSPerfAccumulate("student_second_phases", io.teacherPhaseEnd && runner.valid)
  XSPerfAccumulate("student_second_extra", Mux(io.teacherPhaseEnd && runner.valid, extra, 0.U))
  XSPerfAccumulate("student_top_coverage", Mux(io.teacherPhaseEnd && bestIdx.valid, pool(bestIdx.bits).curPhaseCov, 0.U))
  emitOffsetDistCounters("student_second_offset", marginalPool(runner.bits).offset, io.teacherPhaseEnd && runner.valid)

  val matchVec = VecInit(pool.map { t =>
    t.valid && io.teacherIssueEnable && (io.teacherBestOffset.asSInt === t.offset)
  }).asUInt
  val freeVec = VecInit(pool.map(t => !t.valid)).asUInt
  val hasMatch = matchVec.orR
  val hasFree = freeVec.orR
  val freeIdx = PriorityEncoder(freeVec)
  val endInjectIdx = Mux(endHasFree, endFreeIdx, endVictimIdx)

  val endSelectedValid = pool(endBestIdx).valid
  val endSelectedCov = MuxLookup(endBestIdx, 0.U(studentPhaseTrainBits.W))(
    pool.indices.map(i => i.U -> pool(i).curPhaseCov)
  )
  val endSelectedEnable = endSelectedValid && covThresholdMet(endSelectedCov, endTrainCount)
  val endSelectedOffset = pool(endBestIdx).offset
  val endWorstCov = MuxLookup(endWorstIdx, 0.U(studentPhaseTrainBits.W))(
    pool.indices.map(i => i.U -> pool(i).curPhaseCov)
  )

  when(state === s_training) {
    when(io.teacherPhaseEnd) {
      endHasMatch := hasMatch
      endIssueEn := io.teacherIssueEnable
      endHasFree := hasFree
      endFreeIdx := freeIdx
      endVictimIdx := victimIdx.bits
      endWorstIdx := worstIdx.bits
      endBestIdx := bestIdx.bits
      endRunnerIdx := runner.bits
      endRunnerValid := runner.valid
      endTrainCount := phaseTrainCount
      endTeacherOffset := io.teacherBestOffset
      state := s_phaseEnd
    }.otherwise {
      when(s1_queryValid) {
        phaseTrainCount := phaseTrainCount + 1.U
        for (i <- 0 until studentPoolSize) {
          // Accumulate coverage after selecting the requested bit from the SRAM entry.
          when(pool(i).valid && s1_hitMask(i)) {
            pool(i).curPhaseCov := pool(i).curPhaseCov + 1.U
          }
        }
      }
    }
  }.otherwise {
    // Select the best entry for next phase
    selectedValid := endSelectedValid
    selectedOffset := endSelectedOffset
    selectedEnable := endSelectedEnable
    selectedSecondOffset := pool(endRunnerIdx).offset
    selectedSecondValid := endSelectedEnable && endRunnerValid

    // Update PhaseCov counters
    pool.foreach { entry =>
      entry.lastPhaseCov := entry.curPhaseCov
      entry.curPhaseCov := 0.U
    }
    phaseTrainCount := 0.U

    // Confidence update: winner +1, loser -1, all others 0.
    // If winner and loser are the same entry, no confidence is updated.
    when (endBestIdx =/= endWorstIdx) {
      for (i <- 0 until studentPoolSize) {
        when (pool(i).valid) {
          val update = Mux(
            endBestIdx === i.U,
            1.S(studentConfBits.W),
            Mux(endWorstIdx === i.U, (-1).S(studentConfBits.W), 0.S(studentConfBits.W))
          )
          pool(i).conf := update
        }
      }
    }

    // Inject teacher offset
    when (endIssueEn && !endHasMatch) {
      pool(endInjectIdx).valid := true.B
      pool(endInjectIdx).offset := endTeacherOffset.asSInt
      pool(endInjectIdx).absOffset := absOffset(endTeacherOffset.asSInt)
      pool(endInjectIdx).conf := 0.S
      pool(endInjectIdx).curPhaseCov := 0.U
      pool(endInjectIdx).lastPhaseCov := 0.U
    }

    state := s_training
  }

  io.selectedOffset := selectedOffset.asUInt
  io.selectedValid := selectedValid
  io.selectedEnable := selectedEnable
  io.selectedSecondOffset := selectedSecondOffset
  io.selectedSecondValid := selectedSecondValid

  XSPerfAccumulate("student_phase_end", state === s_phaseEnd)
  XSPerfAccumulate("student_injected", state === s_phaseEnd && endIssueEn && !endHasMatch)
  XSPerfAccumulate("student_teacher_retained", state === s_phaseEnd && endIssueEn && endHasMatch)
  for (off <- offsetList) {
    val suffix = if (off < 0) s"neg_${-off}" else s"pos_$off"
    val lanes = VecInit(pool.map(t => t.valid && t.offset === off.S(offsetWidth.W))).asUInt
    XSPerfAccumulate(s"student_trials_$suffix", s1_queryValid && lanes.orR)
    XSPerfAccumulate(s"student_hit_$suffix", s1_queryValid && (s1_hitMask & lanes).orR)
  }
  XSPerfAccumulate("student_fallback", state === s_phaseEnd && !endSelectedEnable)
  val studentMetricEnable = state === s_phaseEnd && endSelectedValid
  emitOffsetDistCounters("student_best_offset", endSelectedOffset, studentMetricEnable)
  XSPerfHistogram("student_best_cov", endSelectedCov, studentMetricEnable, 0, 3072, 128)
  XSPerfHistogram("student_worst_cov", endWorstCov, studentMetricEnable, 0, 3072, 128)
  XSPerfHistogram("student_train_count", endTrainCount, state === s_phaseEnd, 1024, 4096, 256)
  XSPerfHistogram("student_best_worst_gap", endSelectedCov - endWorstCov, studentMetricEnable, 0, 768, 64)
}

class BopReqBundle(implicit p: Parameters) extends BOPBundle{
  val full_vaddr = UInt(fullVAddrBits.W)
  val needT = Bool()
  val source = UInt(sourceIdBits.W)
  val isBOP = Bool()
  val issueOffset = SInt(offsetWidth.W)
  val samePagePaddrValid = Bool()
  val samePagePaddr = UInt(fullAddressBits.W)
}

class BopReqBufferEntry(implicit p: Parameters) extends BOPBundle {
  // for tlb req
  val paddrValid = Bool()
  val vaddrNoOffset = UInt((fullVAddrBits-offsetBits).W)
  val paddrNoOffset = UInt((fullAddressBits-offsetBits).W)
  val replayEn = Bool()
  val replayCnt = UInt(4.W)
  // for pf req
  val needT = Bool()
  val source = UInt(sourceIdBits.W)
  val issueOffset = SInt(offsetWidth.W)

  def fromBopReqBundle(req: BopReqBundle) = {
    vaddrNoOffset := get_block_addr(req.full_vaddr)
    replayEn := false.B
    replayCnt := 0.U
    paddrValid := req.samePagePaddrValid
    paddrNoOffset := Mux(req.samePagePaddrValid,
      req.samePagePaddr(req.samePagePaddr.getWidth - 1, offsetBits),
      0.U
    )
    needT := req.needT
    source := req.source
    issueOffset := req.issueOffset
  }

  def toPrefetchReq(): PrefetchReq = {
    val req = Wire(new PrefetchReq)
    req.tag := parseFullAddress(get_pf_paddr())._1
    req.set := parseFullAddress(get_pf_paddr())._2
    req.vaddr.foreach(_ := vaddrNoOffset)
    req.needT := needT
    req.source := source
    req.pfSource := MemReqSource.Prefetch2L2BOP.id.U
    req.cdpPfDepth.foreach(_ := 0.U)
    req
  }

  def get_pf_paddr(): UInt = {
    Cat(paddrNoOffset, 0.U(offsetBits.W))
  }

  def get_tlb_vaddr(): UInt = {
    Cat(vaddrNoOffset, 0.U(offsetBits.W))
  }

  def update_paddr(paddr: UInt) = {
    paddrValid := true.B
    paddrNoOffset := paddr(paddr.getWidth-1, offsetBits)
    replayEn := false.B
    replayCnt := 0.U
  }

}

class PrefetchReqBuffer(name: String = "vbop")(implicit p: Parameters) extends BOPModule{
  val io = IO(new Bundle() {
    val in_req = Flipped(Vec(2, DecoupledIO(new BopReqBundle)))
    val tlb_req = new L2ToL1TlbIO(nRespDups = 1)
    val out_req = DecoupledIO(new PrefetchReq)
    val out_issueOffset = Output(SInt(offsetWidth.W))
  })

  val firstTlbReplayCnt = Constantin.createRecord(name+"_firstTlbReplayCnt", bopParams.tlbReplayCnt)
  // if full then drop new req, so there is no need to use s1_evicted_oh & replacement
  val valids = Seq.fill(REQ_FILTER_SIZE)(RegInit(false.B))
  val entries = Seq.fill(REQ_FILTER_SIZE)(Reg(new BopReqBufferEntry))
  val tlb_req_arb = Module(new TwoLevelRRArbiter(new L2TlbReq, REQ_FILTER_SIZE))
  val pf_req_arb = Module(new TwoLevelRRArbiter(new PrefetchReq, REQ_FILTER_SIZE))
  ArbPerf(tlb_req_arb, "bop_tlb_req_arb")
  ArbPerf(pf_req_arb, "bop_pf_req_arb")

  def alloc_entry(i: Int, e: BopReqBufferEntry): Unit = {
    valids(i) := true.B
    entries(i) := e
  }

  def invalid_entry(i: Int): Unit = {
    valids(i) := false.B
  }

  def can_send_pf(i: Int): Bool = {
    valids(i) && entries(i).paddrValid
  }

  def isEqualBopReq(i: Int, req: BopReqBundle): Bool = {
    // FIXME lyq: the comparision logic is very complicated, is there a way to simplify
    val v = valids(i)
    val e = entries(i)
    v &&
      e.vaddrNoOffset === get_block_addr(req.full_vaddr) &&
      e.needT === req.needT &&
      e.source === req.source
  }

  def isSameBopReq(lhs: BopReqBundle, rhs: BopReqBundle): Bool = {
    get_block_addr(lhs.full_vaddr) === get_block_addr(rhs.full_vaddr) &&
      lhs.needT === rhs.needT &&
      lhs.source === rhs.source
  }

  /* timing description:
   * entry    : s0 look up, s1 update & replace
   * tlb      : s0 arbiter, s1 send tlb req, s2 receive tlb resp, s3 receive pmp resp
   * prefetch : s0 arbiter & send pf req
   */

  // add a cycle for timing
  for (lane <- 0 until 2) {
    io.in_req(lane).ready := true.B
  }
  tlb_req_arb.io.out.ready := true.B
  io.tlb_req.req.valid := RegNext(tlb_req_arb.io.out.valid)
  io.tlb_req.req.bits := RegEnable(tlb_req_arb.io.out.bits, tlb_req_arb.io.out.valid)
  io.tlb_req.req.bits.cmd := TlbCmd.read
  io.tlb_req.req.bits.size := 3.U
  io.tlb_req.req.bits.kill := false.B
  io.tlb_req.req.bits.no_translate := false.B
  io.tlb_req.req.bits.isPrefetch := true.B
  io.tlb_req.req_kill := false.B
  io.tlb_req.resp.ready := true.B
  io.out_req <> pf_req_arb.io.out
  io.out_req.bits.pfSource := MemReqSource.Prefetch2L2BOP.id.U
  io.out_issueOffset := Mux1H(entries.indices.map(i =>
    pf_req_arb.io.in(i).fire -> entries(i).issueOffset.asUInt
  )).asSInt

  /* s0: entries look up */
  val prev_in_valid = RegInit(VecInit(Seq.fill(2)(false.B)))
  val prev_in_req = Reg(Vec(2, new BopReqBundle))
  val s1_valid = RegInit(VecInit(Seq.fill(2)(false.B)))
  val s1_in_req = Reg(Vec(2, new BopReqBundle))
  val s1_invalid_oh = RegInit(VecInit(Seq.fill(2)(0.U(REQ_FILTER_SIZE.W))))
  val s1_pf_fire_oh = RegNext(VecInit(pf_req_arb.io.in.map(_.fire)).asUInt, 0.U)
  val s1_tlb_fire_oh = RegNext(VecInit(tlb_req_arb.io.in.map(_.fire)).asUInt, 0.U)

  val s0_in_req = Wire(Vec(2, new BopReqBundle))
  val s0_match_oh = Wire(Vec(2, UInt(REQ_FILTER_SIZE.W)))
  val s0_match = Wire(Vec(2, Bool()))
  val s0_conflict_prev = Wire(Vec(2, Bool()))
  val s0_same_cycle_duplicate = Wire(Vec(2, Bool()))
  val s0_req_valid = Wire(Vec(2, Bool()))
  val s0_invalid_oh = Wire(Vec(2, UInt(REQ_FILTER_SIZE.W)))

  for (lane <- 0 until 2) {
    s0_in_req(lane) := io.in_req(lane).bits
    prev_in_valid(lane) := io.in_req(lane).valid
    prev_in_req(lane) := io.in_req(lane).bits
    s0_match_oh(lane) := VecInit(entries.indices.map(i => isEqualBopReq(i, s0_in_req(lane)))).asUInt
    s0_match(lane) := s0_match_oh(lane).orR
    s0_conflict_prev(lane) := (0 until 2).map(i =>
      prev_in_valid(i) && get_block_addr(prev_in_req(i).full_vaddr) === get_block_addr(s0_in_req(lane).full_vaddr)
    ).reduce(_ || _)
  }
  s0_same_cycle_duplicate(0) := false.B
  s0_same_cycle_duplicate(1) := io.in_req(0).valid && isSameBopReq(s0_in_req(0), s0_in_req(1))

  val reserved = VecInit((0 until REQ_FILTER_SIZE).map(i =>
    (0 until 2).map(lane => s1_valid(lane) && s1_invalid_oh(lane)(i)).reduce(_ || _)
  ))
  val free_lane0 = VecInit((0 until REQ_FILTER_SIZE).map(i => !valids(i) && !reserved(i))).asUInt
  val has_free_lane0 = free_lane0.orR
  s0_invalid_oh(0) := PriorityEncoderOH(free_lane0)
  s0_req_valid(0) := io.in_req(0).valid && !s0_conflict_prev(0) && !s0_match(0) && has_free_lane0

  val free_lane1 = free_lane0 & ~(s0_invalid_oh(0) & Fill(REQ_FILTER_SIZE, s0_req_valid(0)))
  val has_free_lane1 = free_lane1.orR
  s0_invalid_oh(1) := PriorityEncoderOH(free_lane1)
  s0_req_valid(1) := io.in_req(1).valid && !s0_conflict_prev(1) && !s0_match(1) &&
    !s0_same_cycle_duplicate(1) && has_free_lane1

  // Reserve the selected slots until the next-cycle entry write completes.
  for (lane <- 0 until 2) {
    s1_valid(lane) := s0_req_valid(lane)
    s1_in_req(lane) := s0_in_req(lane)
    s1_invalid_oh(lane) := s0_invalid_oh(lane)
  }
  val alloc = Wire(Vec(REQ_FILTER_SIZE, Bool()))
  val s0_tlb_fire_oh = VecInit(tlb_req_arb.io.in.map(_.fire)).asUInt
  val s0_pf_fire_oh = VecInit(pf_req_arb.io.in.map(_.fire)).asUInt
  //val s0_access_way = Mux(s0_match, OHToUInt(s0_match_oh), OHToUInt(s0_replace_oh))
  //when(s0_req_valid){
  //  replacement.access(s0_access_way)
  //}
  XSPerfAccumulate("recv_req", PopCount(VecInit(io.in_req.map(_.valid))))
  XSPerfAccumulate("recv_req_drop_conflict", PopCount(VecInit((0 until 2).map(i => io.in_req(i).valid && s0_conflict_prev(i)))))
  XSPerfAccumulate("recv_req_drop_match", PopCount(VecInit((0 until 2).map(i =>
    io.in_req(i).valid && !s0_conflict_prev(i) && (s0_match(i) || s0_same_cycle_duplicate(i))
  ))))
  XSPerfAccumulate("recv_req_drop_full", PopCount(VecInit((0 until 2).map(i =>
    io.in_req(i).valid && !s0_conflict_prev(i) && !s0_match(i) && !s0_same_cycle_duplicate(i) &&
      !(if (i == 0) has_free_lane0 else has_free_lane1)
  ))))


  /* s1 update and replace */
  val s1_alloc_entry = Wire(Vec(2, new BopReqBufferEntry))
  for (lane <- 0 until 2) {
    s1_alloc_entry(lane).fromBopReqBundle(s1_in_req(lane))
  }

  /* s2 tlb resp */
  val s2_tlb_fire_oh = RegNext(s1_tlb_fire_oh, 0.U)

  /* s3 pmp resp */
  val s3_tlb_fire_oh = RegNext(s2_tlb_fire_oh, 0.U)
  val s3_tlb_resp_valid = RegNext(io.tlb_req.resp.valid)
  val s3_tlb_resp = RegEnable(io.tlb_req.resp.bits, io.tlb_req.resp.valid)

  /* entry update */
  val exp_drop = Wire(Vec(REQ_FILTER_SIZE, Bool()))
  val miss_drop = Wire(Vec(REQ_FILTER_SIZE, Bool()))
  val miss_first_replay = Wire(Vec(REQ_FILTER_SIZE, Bool()))
  val pf_fired = Wire(Vec(REQ_FILTER_SIZE, Bool()))
  val tlb_fired = Wire(Vec(REQ_FILTER_SIZE, Bool()))
  for ((e, i) <- entries.zipWithIndex){
    val laneAlloc = VecInit((0 until 2).map(lane => s1_valid(lane) && s1_invalid_oh(lane)(i))).asUInt
    alloc(i) := laneAlloc.orR
    pf_fired(i) := s0_pf_fire_oh(i)
    exp_drop(i) := s3_tlb_fire_oh(i) && s3_tlb_resp_valid && !s3_tlb_resp.miss && (
      s3_tlb_resp.excp.head.pf.ld || s3_tlb_resp.excp.head.gpf.ld || s3_tlb_resp.excp.head.af.ld ||
      io.tlb_req.pmp_resp.ld || io.tlb_req.pmp_resp.mmio || Pbmt.isUncache(s3_tlb_resp.pbmt)
    )
    val miss = s3_tlb_fire_oh(i) && s3_tlb_resp_valid && s3_tlb_resp.miss
    tlb_fired(i) := s3_tlb_fire_oh(i) && s3_tlb_resp_valid && !s3_tlb_resp.miss && !exp_drop(i)
    miss_drop(i) := miss && e.replayEn
    miss_first_replay(i) := miss && !e.replayEn

    // old data: update replayCnt
    when(valids(i) && e.replayCnt.orR) {
      e.replayCnt := e.replayCnt - 1.U
    }
    // recent data: update tlb resp
    when(tlb_fired(i)){
      e.update_paddr(s3_tlb_resp.paddr.head)
    }.elsewhen(miss_drop(i)) { // miss
      invalid_entry(i)
    }.elsewhen(miss_first_replay(i)){
      e.replayCnt := firstTlbReplayCnt
      e.replayEn := 1.U
    }.elsewhen(exp_drop(i)){
      invalid_entry(i)
    }
    // issue data: update pf
    when(pf_fired(i)){
      invalid_entry(i)
    }
    // new data: update data
    when(alloc(i)){
      alloc_entry(i, s1_alloc_entry(OHToUInt(laneAlloc)))
    }
  }

  /* tlb & pf */
  for((e, i) <- entries.zipWithIndex){
    tlb_req_arb.io.in(i).valid := valids(i) && !e.paddrValid && !s1_tlb_fire_oh(i) && !s2_tlb_fire_oh(i) && !s3_tlb_fire_oh(i) && !e.replayCnt.orR
    tlb_req_arb.io.in(i).bits := 0.U.asTypeOf(tlb_req_arb.io.in(i).bits)
    tlb_req_arb.io.in(i).bits.vaddr := e.get_tlb_vaddr()

    pf_req_arb.io.in(i).valid := can_send_pf(i)
    pf_req_arb.io.in(i).bits := e.toPrefetchReq()
  }

  XSPerfAccumulate("tlb_req", io.tlb_req.req.valid)
  XSPerfAccumulate("tlb_miss", io.tlb_req.resp.valid && io.tlb_req.resp.bits.miss)
  XSPerfAccumulate("tlb_excp", s3_tlb_resp_valid && !s3_tlb_resp.miss && (
    s3_tlb_resp.excp.head.pf.ld || s3_tlb_resp.excp.head.gpf.ld || s3_tlb_resp.excp.head.af.ld ||
    io.tlb_req.pmp_resp.ld || io.tlb_req.pmp_resp.mmio || Pbmt.isUncache(s3_tlb_resp.pbmt)
  ))
  XSPerfAccumulate("tlb_excp_pmp_af", s3_tlb_resp_valid && !s3_tlb_resp.miss && io.tlb_req.pmp_resp.ld)
  XSPerfAccumulate("tlb_excp_uncache", s3_tlb_resp_valid && !s3_tlb_resp.miss && (io.tlb_req.pmp_resp.mmio || Pbmt.isUncache(s3_tlb_resp.pbmt)))
  XSPerfAccumulate("entry_alloc", PopCount(alloc))
  XSPerfAccumulate("entry_miss_first_replay", PopCount(miss_first_replay))
  XSPerfAccumulate("entry_miss_drop", PopCount(miss_drop))
  XSPerfAccumulate("entry_excp", PopCount(exp_drop))
  XSPerfAccumulate("entry_merge", PopCount(VecInit((0 until 2).map(i => io.in_req(i).valid && s0_match(i)))))
  XSPerfAccumulate("entry_pf_fire", PopCount(pf_fired))

  /*
  val enTalbe = WireInit(Constantin.createRecord(name+"_isWriteL2BopTable", 1.U))
  val l2BOPTable = ChiselDB. createTable("L2BOPTable", new BopReqBufferEntry, basicDB = false)
  for (i <- 0 until REQ_FILTER_SIZE){
    when(alloc(i)){
      l2BOPTable.log(
        data = entries(i),
        en = enTalbe.orR && pf_fired(i),
        site = "L2BOPTable",
        clock = clock,
        reset = reset
      )
    }
  }
  */
}

// Mode 0 preserves the configured delay. Mode 1 samples the refill average every
// phase. Mode 2 gates it on BOP training misses. Mode 3 uses CPU directory and refill events.
class BopDelayPolicy(implicit p: Parameters) extends BOPModule {
  val io = IO(new Bundle {
    val mode = Input(UInt(2.W))
    val csr = Input(UInt(10.W))
    val refillLatency = Input(UInt(timestampBits.W))
    val demand = Input(Vec(banks, new BopDemandSample))
    val train = Input(Bool())
    val miss = Input(Bool())
    val phaseEnd = Input(Bool())
    val delay = Output(UInt(10.W))
    val dynamic = Output(Bool())
  })

  private val samples = RegInit(0.U(studentPhaseTrainBits.W))
  private val misses = RegInit(0.U(studentPhaseTrainBits.W))
  private val gate = RegInit(false.B)
  private val phaseDelay = RegInit(300.U(10.W))
  private val average = io.refillLatency
  // Clamp before narrowing. Zero means the refill estimator is still cold.
  private val nextDelay = Mux(average === 0.U || average > 300.U, 300.U, Mux(average < 64.U, 64.U, average))
  when(io.train) {
    samples := samples + 1.U
    when(io.miss) { misses := misses + 1.U }
  }
  // The teacher drains the last lookup and stalls training across this pulse.
  when(io.phaseEnd) {
    assert(!io.train && samples =/= 0.U && misses <= samples)
    when((misses << 2) >= samples) {
      gate := true.B
    }.elsewhen((misses << 3) < samples) {
      gate := false.B
    }
    phaseDelay := nextDelay(9, 0)
    samples := 0.U
    misses := 0.U
  }

  private val demandDelay = Module(new BopDemandDelay)
  demandDelay.io.demand := io.demand
  demandDelay.io.phaseEnd := io.phaseEnd

  private val mixed = io.mode === 1.U || (io.mode === 2.U && gate)
  private val useDemand = io.mode === 3.U
  io.dynamic := !io.csr.orR && (mixed || (useDemand && demandDelay.io.dynamic))
  io.delay := Mux(io.csr.orR, io.csr, Mux(useDemand, demandDelay.io.delay, Mux(mixed, phaseDelay, 0.U)))
}

class DelayQueue(name: String = "")(implicit p: Parameters) extends  BOPModule{
  val io = IO(new Bundle(){
    val pfCtrlOfDelayLatency = Input(UInt(10.W))
    val in = Flipped(DecoupledIO(UInt(noOffsetAddrBits.W)))
    val out = DecoupledIO(UInt(fullAddrBits.W))
    // only record `fullAddrBits - offsetBits` bits
    // out.bits = Cat(record, 0.U(offsetBits))
  })

  /* Setting */
  val IdxWidth = log2Up(dQEntries)
  val LatencyWidth = log2Up(dQMaxLatency)
  class Entry extends Bundle{
    val addrNoOffset = UInt(noOffsetAddrBits.W)
    val cnt = UInt(LatencyWidth.W)
  }
  val queue = RegInit(VecInit(Seq.fill(dQEntries)(0.U.asTypeOf(new Entry))))
  val valids = RegInit(VecInit(Seq.fill(dQEntries)(false.B)))
  val head = RegInit(0.U(IdxWidth.W))
  val tail = RegInit(0.U(IdxWidth.W))
  val empty = head === tail && !valids.last
  val full = head === tail && valids.last
  val outValid = !empty && !queue(head).cnt.orR && valids(head)

  /* In & Out */
  var cstDqLatency = Constantin.createRecord(name+"_delayQueueLatency", dQLatency)
  val setDqLatency = Wire(UInt(10.W))
  when(io.pfCtrlOfDelayLatency =/= 0.U) {
    setDqLatency := io.pfCtrlOfDelayLatency
  }.otherwise{
    setDqLatency := cstDqLatency
  }
  when(io.in.valid && !full) {
    // if queue is full, we drop the new request
    queue(tail).addrNoOffset := io.in.bits
    queue(tail).cnt := setDqLatency // dQLatency.U
    valids(tail) := true.B
    tail := tail + 1.U

    /*
    // if full, drop the old request
    when(full && !io.deq.ready) {
      head := head + 1.U
    }
    */
  }
  when(outValid && io.out.ready) {
    valids(head) := false.B
    head := head + 1.U
  }
  io.in.ready := true.B
  io.out.valid := outValid
  io.out.bits := Cat(queue(head).addrNoOffset, 0.U(offsetBits.W))

  /* Update */
  for(i <- 0 until dQEntries){
    when(queue(i).cnt.orR){
      queue(i).cnt := queue(i).cnt - 1.U
    }
  }

  /* Perf */
  XSPerfAccumulate("full", full)
  XSPerfAccumulate("empty", empty)
  XSPerfAccumulate("entryNumber", PopCount(valids.asUInt))
  XSPerfAccumulate("enqueued", io.in.valid && !full)
  XSPerfAccumulate("delay_queue_latency_sum", Mux(io.in.valid && !full, setDqLatency, 0.U))
  XSPerfAccumulate("delay_queue_latency_short", io.in.valid && !full && setDqLatency < 300.U)
  XSPerfAccumulate("delay_queue_latency_300", io.in.valid && !full && setDqLatency === 300.U)
  XSPerfAccumulate("dropped", io.in.valid && full)
  XSPerfAccumulate("dequeued", io.out.fire)
  XSPerfAccumulate("write_blocked", io.out.valid && !io.out.ready)
  XSPerfAccumulate("inNumber", io.in.valid)
  XSPerfAccumulate("outNumber", io.out.valid)

}

class OneBestOffsetPrefetch(implicit p: Parameters) extends BOPModule {
  val io = IO(new Bundle() {
    val enable = Input(Bool())
    val pfCtrlOfDelayLatency = Input(UInt(10.W))
    val refillLatency = Input(UInt(timestampBits.W))
    val demand = Input(Vec(banks, new BopDemandSample))
    val fdbkDegree = Input(UInt(degreeBits.W))
    val train = Flipped(DecoupledIO(new PrefetchTrain))
    val tlb_req = new L2ToL1TlbIO(nRespDups= 1)
    val req = DecoupledIO(new PrefetchReq)
    val resp = Flipped(DecoupledIO(new PrefetchResp))
  })

  // 0 / 1: whether to enable
  private val cstEnable = Constantin.createRecord("vbop_enable"+cacheParams.hartId.toString, initValue = 1)
  val enable = io.enable && cstEnable.orR

  val delayQueue = Module(new DelayQueue("vbop"))
  val scoreTable = Module(new OneBopTeacher)
  val reqFilter = Module(new PrefetchReqBuffer)
  val student = Module(new StudentCoverageLearner("vbop"))
  val studentTrainReady = student.io.ready

  val s1_req_valid = RegInit(VecInit(Seq.fill(2)(false.B)))
  val s0_ready, s1_ready = WireInit(false.B)
  val s0_fire = s0_ready && io.train.valid
  val s1_fire = s1_ready && s1_req_valid.asUInt.orR

  /* s0 train */
  val phaseEnd = scoreTable.io.phaseEndPulse
  val teacherOffset = scoreTable.io.prefetchOffset
  val teacherDisable = scoreTable.io.prefetchDisable
  val studentSelectedOffset = student.io.selectedOffset
  val studentSelectedEnable = student.io.selectedEnable
  val issueOffset = Mux(studentSelectedEnable, studentSelectedOffset.asSInt, teacherOffset.asSInt)
  val secondIssueOffset = student.io.selectedSecondOffset
  val secondIssueEnable = studentSelectedEnable && student.io.selectedSecondValid && secondIssueOffset =/= issueOffset
  val issueGate = if (issueGateEnable) issueConf(phaseEnd, teacherDisable) else true.B
  val issueEnable = (studentSelectedEnable || !teacherDisable) && issueGate
  // NOTE: vaddr from l1 to l2 has no offset bits
  val s0_oldFullAddr = Cat(io.train.bits.vaddr.getOrElse(0.U), 0.U(offsetBits.W))
  val s0_oldFullAddrNoOff = s0_oldFullAddr(s0_oldFullAddr.getWidth-1, offsetBits)
  val issueOffsets = Seq(issueOffset, secondIssueOffset)
  val s0_newFullAddrs = VecInit(issueOffsets.map(offset =>
    s0_oldFullAddr + signedExtend((offset.asUInt << offsetBits), fullAddrBits)
  ))
  val s0_newPaddrs = VecInit(issueOffsets.map(offset =>
    io.train.bits.addr + signedExtend((offset.asUInt << offsetBits), fullAddressBits)
  ))
  val s0_samePage = VecInit(s0_newFullAddrs.map(addr => getPPN(addr) === getPPN(s0_oldFullAddr)))
  val s0_issue_reqs = Wire(Vec(2, new BopReqBundle))
  for (lane <- 0 until 2) {
    s0_issue_reqs(lane).full_vaddr := s0_newFullAddrs(lane)
    s0_issue_reqs(lane).needT := io.train.bits.needT
    s0_issue_reqs(lane).source := io.train.bits.source
    s0_issue_reqs(lane).isBOP := true.B
    s0_issue_reqs(lane).issueOffset := issueOffsets(lane)
    s0_issue_reqs(lane).samePagePaddrValid := s0_samePage(lane)
    s0_issue_reqs(lane).samePagePaddr := s0_newPaddrs(lane)
  }

  // All lookups use the same accepted VA. Queries have priority over delay writes.
  private val policy = Module(new BopDelayPolicy)
  private val mode = Constantin.createRecord("bop_delayPolicy", 3)
  policy.io.mode := mode(1, 0)
  policy.io.csr := io.pfCtrlOfDelayLatency
  policy.io.refillLatency := io.refillLatency
  policy.io.demand := io.demand
  policy.io.train := s0_fire
  policy.io.miss := !io.train.bits.hit
  policy.io.phaseEnd := phaseEnd
  delayQueue.io.pfCtrlOfDelayLatency := policy.io.delay
  delayQueue.io.in.valid := s0_fire
  delayQueue.io.in.bits := s0_oldFullAddrNoOff
  delayQueue.io.out.ready := !s0_fire
  scoreTable.io.query := s0_fire
  student.io.query := s0_fire
  student.io.teacherPhaseEnd := phaseEnd
  student.io.teacherBestOffset := scoreTable.io.phaseBestOffsetCommitted
  student.io.teacherIssueEnable := scoreTable.io.phaseIssueEnable

  val bitmap = Module(new OneBopBitmap)
  bitmap.clock := clock
  bitmap.hart := cacheParams.hartId.U
  bitmap.clear := reset.asBool
  bitmap.phase := phaseEnd
  bitmap.write := delayQueue.io.out.fire
  bitmap.line := delayQueue.io.out.bits >> offsetBits
  bitmap.valid := Mux(s0_fire, Cat(student.io.valids, 3.U(2.W)), 0.U)
  val offsets = scoreTable.io.offsets.toSeq ++ student.io.offsets.toSeq
  for ((offset, i) <- offsets.zipWithIndex) {
    bitmap.lookup(i) := s0_oldFullAddrNoOff - signedExtend(offset.asUInt, noOffsetAddrBits)
  }
  assert(!(delayQueue.io.out.fire && s0_fire))
  val response = RegNext(bitmap.result)
  scoreTable.io.hits := response(1, 0)
  student.io.hits := response(9, 2)
  val readResp = RegNext(s0_fire, false.B)
  val writeResp = RegNext(delayQueue.io.out.fire, false.B)
  XSPerfAccumulate("bitmap_read", readResp)
  XSPerfAccumulate("bitmap_write", writeResp)
  XSPerfAccumulate("bitmap_evicted_page", writeResp && response(31))
  XSPerfAccumulate("bitmap_bank_conflict", readResp && response(30))
  XSPerfAccumulate("bitmap_write_conflict", s0_fire && delayQueue.io.out.valid)
  XSPerfAccumulate("bitmap_teacher_replaced", Mux(readResp, PopCount(response(21, 20)), 0.U))
  XSPerfAccumulate("bitmap_student_replaced", Mux(readResp, PopCount(response(29, 22)), 0.U))
  XSPerfAccumulate("bitmap_teacher_old_hit", Mux(readResp, PopCount(response(11, 10)), 0.U))
  XSPerfAccumulate("bitmap_student_old_hit", Mux(readResp, PopCount(response(19, 12)), 0.U))
  XSPerfAccumulate("bitmap_student_hits", Mux(readResp, PopCount(response(9, 2)), 0.U))
  XSPerfAccumulate("bitmap_student_trials", Mux(s0_fire, PopCount(student.io.valids), 0.U))

  /* s1 get or send req */
  val s1_issue_reqs = Reg(Vec(2, new BopReqBundle))
  when(s0_fire) {
    s1_issue_reqs := s0_issue_reqs
  }

  s0_ready := delayQueue.io.in.ready && scoreTable.io.ready && studentTrainReady && s1_ready
  s1_ready := (0 until 2).map(lane => !s1_req_valid(lane) || reqFilter.io.in_req(lane).ready).reduce(_ && _)

  when(s0_fire) {
    s1_req_valid(0) := enable && issueEnable
    s1_req_valid(1) := enable && issueEnable && secondIssueEnable
  }.elsewhen(s1_fire){
    s1_req_valid.foreach(_ := false.B)
  }

  io.train.ready := s0_ready
  io.resp.ready := true.B
  io.tlb_req.resp.ready := true.B

  for (lane <- 0 until 2) {
    reqFilter.io.in_req(lane).valid := enable && s1_req_valid(lane) && io.fdbkDegree > 0.U
    reqFilter.io.in_req(lane).bits := s1_issue_reqs(lane)
  }

  io.tlb_req <> reqFilter.io.tlb_req
  io.req <> reqFilter.io.out_req
  io.req.valid := reqFilter.io.out_req.valid

  XSPerfAccumulate("bop_req", io.req.fire)
  emitOffsetDistCounters("prefetch_sent_issue_offset", reqFilter.io.out_issueOffset, io.req.fire)
  XSPerfAccumulate("bop_train", io.train.fire)
  XSPerfAccumulate("bop_train_miss", s0_fire && !io.train.bits.hit)
  XSPerfAccumulate("bop_delay_mode_a_cycles", mode === 1.U)
  XSPerfAccumulate("bop_delay_mode_b_cycles", mode === 2.U)
  XSPerfAccumulate("bop_delay_mode_c_cycles", mode === 3.U)
  XSPerfAccumulate("bop_delay_csr_samples", s0_fire && io.pfCtrlOfDelayLatency.orR)
  XSPerfAccumulate("bop_delay_dynamic_samples", s0_fire && policy.io.dynamic)
  XSPerfAccumulate("bop_delay_dynamic_phases", phaseEnd && policy.io.dynamic)
  XSPerfAccumulate("bop_resp", io.resp.fire)
  XSPerfAccumulate("bop_train_stall_for_st_not_ready", io.train.valid && !scoreTable.io.ready)
  XSPerfAccumulate("bop_train_stall_for_stu_not_ready", io.train.valid && !studentTrainReady)
  XSPerfAccumulate("bop_train_stall_for_tlb_not_ready", io.train.valid && !io.tlb_req.req.ready)
  XSPerfAccumulate("bop_drop_for_external_disable", s0_fire && !enable)
  XSPerfAccumulate("bop_drop_for_auto_disable", s0_fire && enable && !issueEnable)
  XSPerfAccumulate("bop_phase_auto_disable", phaseEnd && !issueEnable)
  XSPerfAccumulate("bop_student_takeover", s0_fire && studentSelectedEnable)
  XSPerfAccumulate("bop_l2_feedback_control_drop", PopCount(VecInit((0 until 2).map(lane =>
    enable && s1_req_valid(lane) && io.fdbkDegree === 0.U
  ))))
}
