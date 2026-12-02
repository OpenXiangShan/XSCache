// Copyright (c) 2026 Institute of Computing Technology, Chinese Academy of Sciences
// XiangShan is licensed under Mulan PSL v2. See LICENSE for more details.

package xscache.coupledL2.prefetch.compoundBop

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import utility.XSPerfAccumulate
import xscache.coupledL2.prefetch.PrefetchModule

class CompoundStudentPoolEntry(cp: CompoundBOPParameters) extends Bundle {
  val valid = Bool()
  val offset = SInt(cp.offsetWidth.W)
  val conf = SInt(2.W)
  val lastPhaseCov = UInt(cp.countBits.W)
  val curPhaseCov = UInt(cp.countBits.W)
}

class CompoundSelectedOffset(cp: CompoundBOPParameters) extends Bundle {
  val valid = Bool()
  val offset = SInt(cp.offsetWidth.W)
  val domain = UInt(1.W)
  val role = UInt(1.W)
}

class CompoundStudentPhaseEnd(cp: CompoundBOPParameters) extends Bundle {
  val winners = Vec(2, Valid(SInt(cp.offsetWidth.W)))
  val fallback = new CompoundSelectedOffset(cp)
}

/** One learner owns both domain partitions and all directed marginal counters.
  */
class StudentCoverageLearner(cp: CompoundBOPParameters)(implicit p: Parameters) extends PrefetchModule {
  private val slots = cp.totalStudentSlots
  private val vSlots = cp.vbop.studentPoolSize
  private val pSlots = cp.pbop.studentPoolSize
  val io = IO(new Bundle {
    val train = Flipped(Decoupled(UInt(fullVAddrBits.W)))
    val delayed = Flipped(Decoupled(UInt(fullVAddrBits.W)))
    val phaseEnd = Flipped(Decoupled(new CompoundStudentPhaseEnd(cp)))
    val observeDone = Output(Bool())
    val phaseDone = Output(Bool())
    val selected = Output(Vec(2, new CompoundSelectedOffset(cp)))
    val issueAllowed = Output(Vec(2, Bool()))
  })

  private def absOffset(offset: SInt): UInt = {
    val extended = offset.pad(cp.offsetWidth + 1)
    Mux(extended < 0.S, (-extended).asUInt, extended.asUInt)
  }

  private def isBetter(lhs: CompoundStudentPoolEntry, rhs: CompoundStudentPoolEntry): Bool = {
    lhs.curPhaseCov > rhs.curPhaseCov ||
    (lhs.curPhaseCov === rhs.curPhaseCov &&
      (lhs.conf > rhs.conf ||
        (lhs.conf === rhs.conf &&
          (absOffset(lhs.offset) < absOffset(rhs.offset) ||
            (absOffset(lhs.offset) === absOffset(rhs.offset) && lhs.offset < rhs.offset)))))
  }

  private def isWorse(lhs: CompoundStudentPoolEntry, rhs: CompoundStudentPoolEntry): Bool = {
    lhs.curPhaseCov < rhs.curPhaseCov ||
    (lhs.curPhaseCov === rhs.curPhaseCov &&
      (lhs.conf < rhs.conf ||
        (lhs.conf === rhs.conf &&
          (absOffset(lhs.offset) < absOffset(rhs.offset) ||
            (absOffset(lhs.offset) === absOffset(rhs.offset) && lhs.offset < rhs.offset)))))
  }

  private def isVictim(lhs: CompoundStudentPoolEntry, rhs: CompoundStudentPoolEntry): Bool = {
    lhs.conf < rhs.conf ||
    (lhs.conf === rhs.conf &&
      (lhs.lastPhaseCov < rhs.lastPhaseCov ||
        (lhs.lastPhaseCov === rhs.lastPhaseCov &&
          (absOffset(lhs.offset) > absOffset(rhs.offset) ||
            (absOffset(lhs.offset) === absOffset(rhs.offset) && lhs.offset < rhs.offset)))))
  }

  private def thresholdMet(coverage: UInt, count: UInt, threshold: Int): Bool = {
    // Both products retain independent carry bits; count itself is only 12 bits by default.
    val coveragePct = coverage * 100.U(7.W)
    val thresholdCount = count * threshold.U(7.W)
    count =/= 0.U && coveragePct >= thresholdCount
  }

  val pool = RegInit(VecInit(Seq.fill(slots)(0.U.asTypeOf(new CompoundStudentPoolEntry(cp)))))
  // M[v|p] counts demands that V predicted and P missed. M[p|v] answers the reverse question.
  val vMarginal = RegInit(VecInit(Seq.fill(vSlots)(VecInit(Seq.fill(pSlots)(0.U(cp.countBits.W))))))
  val pMarginal = RegInit(VecInit(Seq.fill(pSlots)(VecInit(Seq.fill(vSlots)(0.U(cp.countBits.W))))))
  val phaseTrainCount = RegInit(0.U(cp.countBits.W))
  val selected = RegInit(VecInit(Seq.fill(2)(0.U.asTypeOf(new CompoundSelectedOffset(cp)))))
  val issueConf = RegInit(VecInit(Seq.fill(2)(0.U(4.W))))
  val filter = Module(new StudentFilterTable(cp))
  val phase = RegEnable(io.phaseEnd.bits, io.phaseEnd.fire)
  val committing = RegNext(io.phaseEnd.fire, false.B)
  val learning = !io.phaseEnd.valid && !committing
  val delayedSlots = (0 until slots).filter(i => cp.domains(cp.slotDomains(i)).useDelayOut)
  val hasDelayed = delayedSlots.map(i => pool(i).valid).foldLeft(false.B)(_ || _)

  for (i <- 0 until slots) {
    filter.io.pool(i).valid := pool(i).valid
    filter.io.pool(i).bits := pool(i).offset
  }
  io.train.ready := learning && filter.io.queryReq.ready
  filter.io.queryReq.valid := learning && io.train.valid
  filter.io.queryReq.bits := io.train.bits
  io.delayed.ready := learning && (!hasDelayed || filter.io.delayed.ready)
  filter.io.delayed.valid := learning && io.delayed.valid && hasDelayed
  filter.io.delayed.bits := io.delayed.bits
  // RR has already consumed this base. With no live delayed slot it can be released immediately.
  val delayedSkip = io.delayed.fire && !hasDelayed
  // Freeze new work at phaseEnd.valid. Already accepted reads update N/C/M and old writes reach SRAM
  // before ranking starts. Bases still in the DQ pick up the new pool when learning resumes.
  io.phaseEnd.ready := !committing && filter.io.idle
  io.phaseDone := committing
  filter.io.clear := committing

  io.observeDone := filter.io.queryResp.valid
  assert(io.observeDone === RegNext(io.train.fire, false.B))
  assert(io.delayed.fire === (filter.io.delayed.fire || delayedSkip))
  when(io.observeDone) {
    val hitMask = filter.io.queryResp.bits
    assert(
      phaseTrainCount < (BigInt(cp.offsetCount) * cp.roundMax).U,
      "Compound Student train count exceeds the committed-train bound"
    )
    phaseTrainCount := phaseTrainCount + 1.U
    for (i <- 0 until slots) { when(pool(i).valid && hitMask(i)) { pool(i).curPhaseCov := pool(i).curPhaseCov + 1.U } }
    for (v <- 0 until vSlots; pLocal <- 0 until pSlots) {
      val pSlot = vSlots + pLocal
      when(pool(v).valid && pool(pSlot).valid) {
        when(hitMask(v) && !hitMask(pSlot)) { vMarginal(v)(pLocal) := vMarginal(v)(pLocal) + 1.U }
        when(hitMask(pSlot) && !hitMask(v)) { pMarginal(pLocal)(v) := pMarginal(pLocal)(v) + 1.U }
      }
    }
  }

  private def pick(
      entries: Vec[CompoundStudentPoolEntry],
      indices: Seq[Int],
      better: (CompoundStudentPoolEntry, CompoundStudentPoolEntry) => Bool
  ): (Bool, UInt) = {
    val first = (entries(indices.head).valid, indices.head.U(cp.poolIdxBits.W))
    indices.tail.foldLeft(first) { case ((valid, idx), next) =>
      val replace = entries(next).valid && (!valid || better(entries(next), entries(idx)))
      (valid || entries(next).valid, Mux(replace, next.U(cp.poolIdxBits.W), idx))
    }
  }

  // First closing edge: rank the old pool. Keep it intact for the marginal tie-break on the next edge.
  val (allValid, allBest) = pick(pool, 0 until slots, isBetter)
  val primaryIdx = RegEnable(allBest, io.phaseEnd.fire)
  val primaryEnabled = RegEnable(
    allValid && thresholdMet(pool(allBest).curPhaseCov, phaseTrainCount, cp.studentPrimaryCoverageThresholdPct),
    io.phaseEnd.fire
  )
  val retired = WireInit(pool)
  for (indices <- cp.slotRanges) {
    val (_, best) = pick(pool, indices, isBetter)
    val (_, worst) = pick(pool, indices, isWorse)
    for (i <- indices) {
      // A domain with just one live slot names it both best and worst. The worst update wins (-1).
      val conf = Mux(worst === i.U, (-1).S(2.W), Mux(best === i.U, 1.S(2.W), 0.S(2.W)))
      retired(i).conf := RegEnable(conf, io.phaseEnd.fire)
      retired(i).lastPhaseCov := pool(i).curPhaseCov
    }
  }

  private def marginal(candidate: Int, primary: UInt): UInt = {
    if (cp.slotDomains(candidate) == 0) {
      MuxLookup(primary, 0.U(cp.countBits.W))((0 until pSlots).map(pLocal =>
        (vSlots + pLocal).U -> vMarginal(candidate)(pLocal)
      ))
    } else {
      MuxLookup(primary, 0.U(cp.countBits.W))((0 until vSlots).map(v => v.U -> pMarginal(candidate - vSlots)(v)))
    }
  }

  private def marginalAt(candidate: UInt, primary: UInt): UInt = {
    MuxLookup(candidate, 0.U(cp.countBits.W))((0 until slots).map(i => i.U -> marginal(i, primary)))
  }

  private def pickExtra(primary: UInt): (Bool, UInt, UInt) = {
    val primaryDomain = VecInit(cp.slotDomains.map(_.U(1.W)))(primary)
    // Choose the opposite-domain slot that adds the most hits the primary missed. Its own coverage
    // only breaks a marginal tie, since a high-coverage slot can repeat the primary's predictions.
    val candidates = (0 until slots).map { i => pool(i).valid && cp.slotDomains(i).U =/= primaryDomain }
    val (valid, idx) = (1 until slots).foldLeft((candidates.head, 0.U(cp.poolIdxBits.W))) {
      case ((bestValid, bestIdx), next) =>
        val candidateMarginal = marginal(next, primary)
        val bestMarginal = marginalAt(bestIdx, primary)
        val replace = candidates(next) &&
          (!bestValid || candidateMarginal > bestMarginal ||
            (candidateMarginal === bestMarginal && isBetter(pool(next), pool(bestIdx))))
        (bestValid || candidates(next), Mux(replace, next.U(cp.poolIdxBits.W), bestIdx))
    }
    (valid, idx, marginalAt(idx, primary))
  }

  val primaryDomain = VecInit(cp.slotDomains.map(_.U(1.W)))(primaryIdx)
  val (baseExtraValid, baseExtraIdx, baseExtraCoverage) = pickExtra(primaryIdx)
  val (vBestValid, vBestIdx) = pick(pool, 0 until vSlots, isBetter)
  val vBestCoverage = Mux(vBestValid, pool(vBestIdx).curPhaseCov, 0.U(cp.countBits.W))
  val vBestMarginal = marginalAt(vBestIdx, primaryIdx)
  // Check the total-coverage winner from V itself. Another V slot may pass the normal extra gate,
  // but it does not preserve the timely long offset that second chance is intended to recover.
  val secondChance = cp.secondChance.B && primaryEnabled && primaryDomain === 1.U && vBestValid &&
    thresholdMet(vBestCoverage, phaseTrainCount, cp.studentPrimaryCoverageThresholdPct) &&
    !thresholdMet(vBestMarginal, phaseTrainCount, cp.studentExtraMarginalThresholdPct)
  val selectedPrimaryIdx = Mux(secondChance, vBestIdx, primaryIdx)
  val selectedPrimaryDomain = VecInit(cp.slotDomains.map(_.U(1.W)))(selectedPrimaryIdx)
  // A flip swaps the two winners directly. Recompute the directed M[old P primary | V best]
  // before applying the same extra threshold, instead of searching for a different P slot.
  val flippedExtraCoverage = marginalAt(primaryIdx, vBestIdx)
  val extraValid = Mux(secondChance, true.B, baseExtraValid)
  val extraIdx = Mux(secondChance, primaryIdx, baseExtraIdx)
  val extraCoverage = Mux(secondChance, flippedExtraCoverage, baseExtraCoverage)
  XSPerfAccumulate("student_second_chance", committing && secondChance)

  // Second closing edge: select using the old pool, evict using the retired confidence and coverage.
  when(committing) {
    selected.foreach(_ := 0.U.asTypeOf(new CompoundSelectedOffset(cp)))
    when(primaryEnabled) {
      selected(0).valid := true.B
      selected(0).offset := pool(selectedPrimaryIdx).offset
      selected(0).domain := selectedPrimaryDomain
      selected(0).role := 0.U
      selected(1).valid := extraValid &&
        thresholdMet(extraCoverage, phaseTrainCount, cp.studentExtraMarginalThresholdPct)
      selected(1).offset := pool(extraIdx).offset
      selected(1).domain := VecInit(cp.slotDomains.map(_.U(1.W)))(extraIdx)
      selected(1).role := 1.U
    }.otherwise {
      selected(0) := phase.fallback
      selected(0).role := 0.U
    }
    for (d <- 0 until 2) {
      val decremented = Mux(issueConf(d) > cp.issuePassDecrement.U, issueConf(d) - cp.issuePassDecrement.U, 0.U)
      val incremented = issueConf(d) +& cp.issueFailIncrement.U
      issueConf(d) :=
        Mux(phase.winners(d).valid, decremented, Mux(incremented >= cp.issueConfMax.U, cp.issueConfMax.U, incremented))
      val indices = cp.slotRanges(d)
      val hasMatch = VecInit(indices.map(i => pool(i).valid && pool(i).offset === phase.winners(d).bits)).asUInt.orR
      val freeMask = VecInit(indices.map(i => !pool(i).valid)).asUInt
      val freeIdx = PriorityEncoder(freeMask).pad(cp.poolIdxBits) + indices.start.U(cp.poolIdxBits.W)
      val (_, victim) = pick(retired, indices, isVictim)
      val injectIdx = Mux(freeMask.orR, freeIdx, victim)
      for (i <- indices) {
        when(pool(i).valid) {
          pool(i).conf := retired(i).conf
          pool(i).lastPhaseCov := retired(i).lastPhaseCov
        }
        when(phase.winners(d).valid && !hasMatch && injectIdx === i.U) {
          pool(i).valid := true.B
          pool(i).offset := phase.winners(d).bits
          pool(i).conf := 0.S
          pool(i).lastPhaseCov := 0.U
        }
      }
    }
    assert(filter.io.idle, "Compound Student clear requires a drained filter")
    phaseTrainCount := 0.U
    pool.foreach(_.curPhaseCov := 0.U)
    vMarginal.foreach(_.foreach(_ := 0.U))
    pMarginal.foreach(_.foreach(_ := 0.U))
  }

  io.selected := selected
  io.issueAllowed := VecInit(issueConf.map(_ < cp.issueConfThreshold.U))

  for (i <- 0 until slots) {
    assert(pool(i).curPhaseCov <= phaseTrainCount, "Compound Student C must not exceed N")
    for (j <- i + 1 until slots) {
      assert(
        !(pool(i).valid && pool(j).valid && pool(i).offset === pool(j).offset),
        "Compound Student pool offsets must be unique"
      )
    }
    when(pool(i).valid) {
      assert(
        VecInit(cp.domains(cp.slotDomains(i)).offsetList.map(off => pool(i).offset === off.S)).asUInt.orR,
        "Compound Student slot must retain its configured domain"
      )
    }
  }
  for (v <- 0 until vSlots; pLocal <- 0 until pSlots) {
    assert(vMarginal(v)(pLocal) <= phaseTrainCount, "Compound Student M[v|p] must not exceed N")
    assert(pMarginal(pLocal)(v) <= phaseTrainCount, "Compound Student M[p|v] must not exceed N")
  }

  XSPerfAccumulate("student_observe", io.observeDone)
  val hasImmediate = (0 until slots).filterNot(delayedSlots.contains).map(i => pool(i).valid).foldLeft(false.B)(_ || _)
  XSPerfAccumulate("student_immediate_update", io.train.fire && hasImmediate)
  XSPerfAccumulate("student_delayed_update", filter.io.delayed.fire)
  XSPerfAccumulate("student_delayed_skip", delayedSkip)
  XSPerfAccumulate("student_phase", io.phaseDone)
  XSPerfAccumulate("student_fallback", committing && !primaryEnabled)
}
