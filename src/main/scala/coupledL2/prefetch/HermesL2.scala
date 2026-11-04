package xscache.coupledL2.prefetch

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import utility._
import xscache.coupledL2._

class HermesOutcome extends HermesFeedback {
  val refill = Bool()
}

/**
  * L2 Hermes gate.
  *
  * The gate uses cache hit history and a compact in-flight line filter before
  * admitting a prefetch.  The final label comes from the MSHR refill latency;
  * a long refill is treated as an LLC/DDR access because the L2 does not have
  * a direct view of the downstream memory response.
  */
class HermesL2Filter(candidateCount: Int)(implicit p: Parameters) extends PrefetchModule {
  private val TableBits = 8
  private val TableSize = 1 << TableBits
  private val WeightBits = 6
  private val ScoreBits = 10
  private val RecentEntries = 16
  private val ActivationThreshold = Constantin.createRecord(
    s"hermesL2ActivationThreshold${cacheParams.hartId}",
    initValue = (1 << ScoreBits) - 18
  )(ScoreBits - 1, 0).asSInt
  private val LatencyThreshold = Constantin.createRecord(
    s"hermesL2OffchipLatency${cacheParams.hartId}", initValue = 160
  )
  private val TrainingNegativeThreshold = Constantin.createRecord(
    s"hermesL2TrainingNegative${cacheParams.hartId}",
    initValue = (1 << ScoreBits) - 35
  )(ScoreBits - 1, 0).asSInt
  private val TrainingPositiveThreshold = Constantin.createRecord(
    s"hermesL2TrainingPositive${cacheParams.hartId}", initValue = 40
  )(ScoreBits - 1, 0).asSInt

  val io = IO(new Bundle {
    val enable = Input(Bool())
    val candidateValid = Input(Vec(candidateCount, Bool()))
    val candidateFire = Input(Vec(candidateCount, Bool()))
    val candidateAddr = Input(Vec(candidateCount, UInt(fullAddressBits.W)))
    val candidatePc = Input(Vec(candidateCount, UInt(fullVAddrBits.W)))
    val candidateSource = Input(Vec(candidateCount, UInt(MemReqSource.reqSourceBits.W)))
    val candidateBypass = Input(Vec(candidateCount, Bool()))
    val admit = Output(Vec(candidateCount, Bool()))
    val hermes = Output(Vec(candidateCount, Bool()))
    val feedback = Input(Vec(banks, new PrefetchFeedbackBundle()))
    val l1Feedback = Output(Valid(new HermesFeedback))
  })

  val weights = Seq.fill(5) {
    RegInit(VecInit(Seq.fill(TableSize)(0.S(WeightBits.W))))
  }

  val hitValid = RegInit(VecInit(Seq.fill(RecentEntries)(false.B)))
  val hitAddr = Reg(Vec(RecentEntries, UInt(fullAddressBits.W)))
  val hitAge = RegInit(VecInit(Seq.fill(RecentEntries)(0.U(8.W))))
  val inflightValid = RegInit(VecInit(Seq.fill(RecentEntries)(false.B)))
  val inflightAddr = Reg(Vec(RecentEntries, UInt(fullAddressBits.W)))
  val inflightBypass = Reg(Vec(RecentEntries, Bool()))
  val inflightAge = RegInit(VecInit(Seq.fill(RecentEntries)(0.U(16.W))))
  val inflightIndices = Reg(Vec(RecentEntries, Vec(5, UInt(TableBits.W))))
  val inflightScore = Reg(Vec(RecentEntries, SInt(ScoreBits.W)))
  val inflightPrediction = Reg(Vec(RecentEntries, Bool()))

  def fold(value: UInt): UInt = {
    value(7, 0) ^ value(15, 8) ^ value(23, 16) ^ value(31, 24)
  }

  def indices(addr: UInt, pc: UInt, salt: UInt): Seq[UInt] = Seq(
    fold(pc ^ addr),
    fold(pc ^ (addr >> 6)),
    fold(addr ^ (addr >> 12)),
    fold(addr + (addr >> 6)),
    fold(pc ^ addr ^ salt)
  )

  def score(indexes: Seq[UInt]): SInt = {
    indexes.zipWithIndex.map { case (index, table) =>
      weights(table)(index)
    }.reduce(_ +& _)
  }

  def clampWeight(value: SInt): SInt = {
    Mux(value > 15.S, 15.S(WeightBits.W),
      Mux(value < (-16).S, (-16).S(WeightBits.W), value))
  }

  val inflightFree = VecInit(inflightValid.map(valid => !valid))
  val candidateIndices = io.candidateAddr.indices.map(i =>
    indices(io.candidateAddr(i), io.candidatePc(i), io.candidateSource(i)))
  val candidateScores = VecInit(candidateIndices.map(indexes => score(indexes)(ScoreBits - 1, 0).asSInt))
  val candidateMatch = VecInit(io.candidateAddr.map { addr =>
    VecInit(inflightValid.zip(inflightAddr).map {
      case (valid, pendingAddr) => valid && pendingAddr === addr
    }).asUInt.orR
  })
  for (i <- 0 until candidateCount) {
    val hitMatch = VecInit(hitValid.zip(hitAddr).map {
      case (valid, addr) => valid && addr === io.candidateAddr(i)
    }).asUInt.orR
    val predictedOffchip = candidateScores(i) > ActivationThreshold
    io.admit(i) := !io.candidateValid(i) || io.candidateBypass(i) || !io.enable ||
      (predictedOffchip && !hitMatch && !candidateMatch(i) && inflightFree.asUInt.orR)
    io.hermes(i) := io.candidateValid(i) &&
      (io.candidateBypass(i) || (io.enable && io.admit(i)))
  }

  // Each slice reports addresses with bank bits removed. Capture all event
  // classes independently before arbitration, restoring the full line key.
  val feedbackArb = Module(new RRArbiter(new HermesOutcome, banks * 3))
  val feedbackDrops = collection.mutable.ArrayBuffer.empty[Bool]
  for (bank <- 0 until banks) {
    val fb = io.feedback(bank)
    val refill = Wire(Valid(new HermesOutcome))
    refill.valid := fb.dataRefill.valid && fb.dataRefill.bits.isDemand
    refill.bits.addr := restoreAddress(fb.dataRefill.bits.addr, bank)
    refill.bits.offchip := fb.dataRefill.bits.latency >= LatencyThreshold
    refill.bits.merged := false.B
    refill.bits.refill := true.B
    val hit = Wire(Valid(new HermesOutcome))
    hit.valid := fb.dirResult.valid && fb.dirResult.bits.hit &&
      MemReqSource.isCPUReq(fb.dirResult.bits.replacerInfo.reqSource)
    hit.bits.addr := restoreAddress(
      Cat(fb.dirResult.bits.tag, fb.dirResult.bits.set, 0.U(offsetBits.W)), bank)
    hit.bits.offchip := false.B
    hit.bits.merged := false.B
    hit.bits.refill := false.B
    val merged = Wire(Valid(new HermesOutcome))
    merged.valid := fb.pfStatInMSHR.hermesMerge.valid
    merged.bits.addr := restoreAddress(fb.pfStatInMSHR.hermesMerge.bits, bank)
    merged.bits.offchip := false.B
    merged.bits.merged := true.B
    merged.bits.refill := false.B
    for ((event, kind) <- Seq(refill, hit, merged).zipWithIndex) {
      val queue = Module(new Queue(new HermesOutcome, entries = 8))
      queue.io.enq.valid := event.valid
      queue.io.enq.bits := event.bits
      feedbackDrops += event.valid && !queue.io.enq.ready
      feedbackArb.io.in(bank * 3 + kind) <> queue.io.deq
    }
  }
  feedbackArb.io.out.ready := true.B
  val feedbackValid = feedbackArb.io.out.fire
  val outcome = feedbackArb.io.out.bits
  io.l1Feedback.valid := feedbackValid
  io.l1Feedback.bits.addr := outcome.addr
  io.l1Feedback.bits.offchip := outcome.offchip
  io.l1Feedback.bits.merged := outcome.merged

  val selectedMatchVec = VecInit(inflightValid.zip(inflightAddr).map {
    case (valid, addr) => valid && addr === outcome.addr
  })
  val selectedMatch = feedbackValid && selectedMatchVec.asUInt.orR
  val selectedIndex = PriorityEncoder(selectedMatchVec.asUInt)
  val selectedOffchip = outcome.offchip && !outcome.merged
  val selectedL2Hermes = selectedMatch && !inflightBypass(selectedIndex)
  val selectedScore = inflightScore(selectedIndex)
  val selectedPrediction = inflightPrediction(selectedIndex)
  val selectedWrong = selectedPrediction =/= selectedOffchip
  val selectedInWindow = selectedScore >= TrainingNegativeThreshold &&
    selectedScore <= TrainingPositiveThreshold
  val doWeightUpdate = selectedL2Hermes && (selectedWrong || selectedInWindow)
  for (table <- 0 until 5) {
    when (doWeightUpdate) {
      val index = inflightIndices(selectedIndex)(table)
      val next = weights(table)(index) +
        Mux(selectedOffchip, 1.S(WeightBits.W), (-1).S(WeightBits.W))
      weights(table)(index) := clampWeight(next)
    }
  }

  for (i <- 0 until RecentEntries) {
    when (hitValid(i)) {
      when (hitAge(i) === 0.U) {
        hitValid(i) := false.B
      }.otherwise {
        hitAge(i) := hitAge(i) - 1.U
      }
    }
    when (inflightValid(i)) {
      when (inflightAge(i) === 0.U) {
        inflightValid(i) := false.B
      }.otherwise {
        inflightAge(i) := inflightAge(i) - 1.U
      }
    }
    when (selectedMatch && selectedMatchVec(i)) {
      inflightValid(i) := false.B
    }
  }

  val hitFree = VecInit(hitValid.map(valid => !valid))
  when (feedbackValid && !outcome.offchip && !outcome.merged && hitFree.asUInt.orR) {
    val slot = PriorityEncoder(hitFree.asUInt)
    hitValid(slot) := true.B
    hitAddr(slot) := outcome.addr
    hitAge(slot) := 255.U
  }

  // Training admission is distinct from speculative issue: retain negative
  // predictions and use the original prediction-time indices/score on return.
  val trackCandidates = VecInit((0 until candidateCount).map(i =>
    io.enable && io.candidateValid(i) && io.candidateFire(i) && !candidateMatch(i)))
  when (trackCandidates.asUInt.orR && inflightFree.asUInt.orR) {
    val request = PriorityEncoder(trackCandidates.asUInt)
    val slot = PriorityEncoder(inflightFree.asUInt)
    inflightValid(slot) := true.B
    inflightAddr(slot) := io.candidateAddr(request)
    inflightBypass(slot) := io.candidateBypass(request)
    inflightIndices(slot) := VecInit(candidateIndices.map(VecInit(_)))(request)
    inflightScore(slot) := candidateScores(request)
    inflightPrediction(slot) := candidateScores(request) > ActivationThreshold
    inflightAge(slot) := 65535.U
  }

  XSPerfAccumulate("hermes_l2_filter_admit", PopCount(io.hermes))
  XSPerfAccumulate("hermes_l2_filter_cache_hit", PopCount(io.feedback.map(f =>
    f.dirResult.valid && f.dirResult.bits.hit)))
  XSPerfAccumulate("hermes_l2_filter_refill", selectedL2Hermes && outcome.refill)
  XSPerfAccumulate("hermes_l2_filter_offchip", selectedL2Hermes && selectedOffchip)
  XSPerfAccumulate("hermes_l2_filter_merge", feedbackValid && outcome.merged)
  XSPerfAccumulate("hermes_l2_training_feedback", selectedL2Hermes)
  XSPerfAccumulate("hermes_l2_true_positive", selectedL2Hermes && selectedPrediction && selectedOffchip)
  XSPerfAccumulate("hermes_l2_false_positive", selectedL2Hermes && selectedPrediction && !selectedOffchip)
  XSPerfAccumulate("hermes_l2_true_negative", selectedL2Hermes && !selectedPrediction && !selectedOffchip)
  XSPerfAccumulate("hermes_l2_false_negative", selectedL2Hermes && !selectedPrediction && selectedOffchip)
  XSPerfAccumulate("hermes_l2_training_update", doWeightUpdate)
  XSPerfAccumulate("hermes_l2_training_skip", selectedL2Hermes && !doWeightUpdate)
  XSPerfAccumulate("hermes_l2_feedback_drop", PopCount(feedbackDrops.toSeq))
  XSPerfAccumulate("hermes_l2_pending_full", trackCandidates.asUInt.orR && !inflightFree.asUInt.orR)
  XSPerfAccumulate("hermes_l2_pending_timeout", PopCount(inflightValid.indices.map(i =>
    inflightValid(i) && inflightAge(i) === 0.U)))
}
