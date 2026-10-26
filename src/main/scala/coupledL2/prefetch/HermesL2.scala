package xscache.coupledL2.prefetch

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import utility._
import xscache.coupledL2._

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
  val inflightPc = Reg(Vec(RecentEntries, UInt(fullVAddrBits.W)))
  val inflightSource = Reg(Vec(RecentEntries, UInt(MemReqSource.reqSourceBits.W)))
  val inflightBypass = Reg(Vec(RecentEntries, Bool()))
  val inflightAge = RegInit(VecInit(Seq.fill(RecentEntries)(0.U(8.W))))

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

  for (i <- 0 until candidateCount) {
    val candidateIndices = indices(io.candidateAddr(i), io.candidatePc(i), i.U)
    val candidateScore = score(candidateIndices)
    val hitMatch = VecInit(hitValid.zip(hitAddr).map {
      case (valid, addr) => valid && addr === io.candidateAddr(i)
    }).asUInt.orR
    val inflightMatch = VecInit(inflightValid.zip(inflightAddr).map {
      case (valid, addr) => valid && addr === io.candidateAddr(i)
    }).asUInt.orR
    val predictedOffchip = candidateScore > ActivationThreshold
    io.admit(i) := !io.candidateValid(i) || io.candidateBypass(i) || !io.enable ||
      (predictedOffchip && !hitMatch && !inflightMatch)
    io.hermes(i) := io.candidateValid(i) &&
      (io.candidateBypass(i) || (io.enable && io.admit(i)))
  }

  val hermesRefillValid = VecInit(io.feedback.map(feedback =>
    feedback.dataRefill.valid && feedback.dataRefill.bits.hermes &&
      !feedback.dataRefill.bits.hermesBypass
  ))
  val anyRefillValid = VecInit(io.feedback.map(_.dataRefill.valid))
  val hitFeedbackValid = VecInit(io.feedback.map { feedback =>
    feedback.dirResult.valid && feedback.dirResult.bits.hit
  })
  val feedbackValid = anyRefillValid.asUInt.orR || hitFeedbackValid.asUInt.orR
  val selectedRefill = anyRefillValid.asUInt.orR
  val selectedBank = PriorityEncoder(
    Mux(selectedRefill, anyRefillValid.asUInt, hitFeedbackValid.asUInt)
  )
  val selectedFeedback = io.feedback(selectedBank)
  val selectedAddr = Mux(
    selectedRefill,
    selectedFeedback.dataRefill.bits.addr,
    Cat(selectedFeedback.dirResult.bits.tag, selectedFeedback.dirResult.bits.set, 0.U(offsetBits.W))
  )
  val selectedInflightMatchVec = VecInit(inflightValid.zip(inflightAddr).map {
    case (valid, addr) => valid && addr === selectedAddr
  })
  val selectedInflightMatch = selectedInflightMatchVec.asUInt.orR
  val selectedInflightIndex = PriorityEncoder(selectedInflightMatchVec.asUInt)
  val selectedPc = Mux(
    selectedRefill,
    selectedFeedback.dataRefill.bits.pc,
    Mux(selectedInflightMatch, inflightPc(selectedInflightIndex), 0.U)
  )
  val selectedSource = Mux(
    selectedRefill,
    selectedFeedback.dataRefill.bits.pfReqSrc,
    Mux(selectedInflightMatch, inflightSource(selectedInflightIndex), MemReqSource.NoWhere.id.U)
  )
  val selectedMerged = selectedFeedback.pfStatInMSHR.pfLate ||
    selectedFeedback.pfStatInMSHR.hitPf
  val selectedOffchip = selectedRefill &&
    selectedFeedback.dataRefill.bits.latency >= LatencyThreshold && !selectedMerged
  val selectedHermesRefill = selectedRefill && selectedFeedback.dataRefill.bits.hermes &&
    !selectedFeedback.dataRefill.bits.hermesBypass
  val selectedHermesHit = !selectedRefill && selectedInflightMatch &&
    !inflightBypass(selectedInflightIndex)
  val selectedHermes = selectedHermesRefill || selectedHermesHit
  val hermesOffchip = selectedHermes && selectedOffchip
  val selectedScore = score(indices(
    selectedAddr,
    selectedPc,
    selectedSource
  ))(ScoreBits - 1, 0).asSInt
  val selectedPrediction = selectedScore > ActivationThreshold
  val selectedWrong = selectedPrediction =/= selectedOffchip
  val selectedInWindow = selectedScore >= TrainingNegativeThreshold &&
    selectedScore <= TrainingPositiveThreshold

  io.l1Feedback.valid := feedbackValid
  io.l1Feedback.bits.addr := selectedAddr
  io.l1Feedback.bits.offchip := selectedOffchip
  io.l1Feedback.bits.merged := selectedMerged

  val updateValid = selectedHermes
  val doWeightUpdate = updateValid && (selectedWrong || selectedInWindow)
  val updateIndices = indices(selectedAddr, selectedPc, selectedSource)
  for (table <- 0 until 5) {
    when (doWeightUpdate) {
      val next = weights(table)(updateIndices(table)) +
        Mux(selectedOffchip, 1.S(WeightBits.W), (-1).S(WeightBits.W))
      weights(table)(updateIndices(table)) := clampWeight(next)
    }
  }

  for (i <- 0 until RecentEntries) {
    when (hitValid(i)) {
      hitAge(i) := Mux(hitAge(i) === 0.U, 0.U, hitAge(i) - 1.U)
      when (hitAge(i) === 0.U) {
        hitValid(i) := false.B
      }
    }
    when (inflightValid(i)) {
      inflightAge(i) := Mux(inflightAge(i) === 0.U, 0.U, inflightAge(i) - 1.U)
      when (inflightAge(i) === 0.U) {
        inflightValid(i) := false.B
      }
    }
    when (feedbackValid && inflightValid(i) && inflightAddr(i) === selectedAddr) {
      inflightValid(i) := false.B
    }
  }

  val hitFree = VecInit(hitValid.map(valid => !valid))
  when (hitFeedbackValid.asUInt.orR) {
    val slot = PriorityEncoder(hitFree.asUInt)
    when (hitFree.asUInt.orR) {
      hitValid(slot) := true.B
      hitAddr(slot) := selectedAddr
      hitAge(slot) := 255.U
    }
  }

  val inflightFree = VecInit(inflightValid.map(valid => !valid))
  val hermesReq = io.hermes
  when (hermesReq.asUInt.orR && inflightFree.asUInt.orR) {
    val request = PriorityEncoder(hermesReq.asUInt)
    val slot = PriorityEncoder(inflightFree.asUInt)
    inflightValid(slot) := true.B
    inflightAddr(slot) := io.candidateAddr(request)
    inflightPc(slot) := io.candidatePc(request)
    inflightSource(slot) := io.candidateSource(request)
    inflightBypass(slot) := io.candidateBypass(request)
    inflightAge(slot) := 255.U
  }

  XSPerfAccumulate("hermes_l2_filter_admit", PopCount(hermesReq))
  XSPerfAccumulate("hermes_l2_filter_cache_hit", PopCount(hitFeedbackValid))
  XSPerfAccumulate("hermes_l2_filter_refill", PopCount(hermesRefillValid))
  XSPerfAccumulate("hermes_l2_filter_offchip", hermesOffchip)
  XSPerfAccumulate("hermes_l2_filter_merge", selectedMerged)
  XSPerfAccumulate("hermes_l2_training_update", doWeightUpdate)
  XSPerfAccumulate("hermes_l2_training_skip", updateValid && !doWeightUpdate)
}
