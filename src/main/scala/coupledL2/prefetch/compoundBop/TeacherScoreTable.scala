// Copyright (c) 2026 Institute of Computing Technology, Chinese Academy of Sciences
// XiangShan is licensed under Mulan PSL v2. See LICENSE for more details.

package xscache.coupledL2.prefetch.compoundBop

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import utility.{XSPerfAccumulate, XSPerfHistogram}

class CompoundRRLookup(params: CompoundBOPParameters, addrBits: Int) extends Bundle {
  val addr = UInt(addrBits.W)
  val ptr = UInt(math.max(1, log2Ceil(params.offsetCount)).W)
  val domain = Bool()
  val lane = UInt(math.max(1, log2Ceil(params.maxTestNum)).W)
  val round = UInt(params.roundBits.W)
  val phase = Bool()
}

class CompoundRRResult(params: CompoundBOPParameters, addrBits: Int) extends Bundle {
  val lookup = new CompoundRRLookup(params, addrBits)
  val hit = Bool()
}

class CompoundTeacherWinner(params: CompoundBOPParameters) extends Bundle {
  val valid = Bool()
  val offset = SInt(params.offsetWidth.W)
  val score = UInt(params.scoreBits.W)
  val domain = Bool()
}

/** One ordered learner shared by both domains. RR responses have a fixed latency and cannot stall.
  */
class TeacherScoreTable(params: CompoundBOPParameters, addrBits: Int, offsetBits: Int)(implicit p: Parameters)
    extends Module {
  private val ptrBits = math.max(1, log2Ceil(params.offsetCount))
  private val outstandingBits = math.max(1, log2Ceil(3 * params.maxTestNum + 1))
  require(
    addrBits >= offsetBits + math.max(2 * params.rrIdxBits, params.rrIdxBits + params.rrTagBits),
    "Teacher addrBits must cover RR hash and tag"
  )

  val io = IO(new Bundle {
    val req = Flipped(Decoupled(UInt(addrBits.W)))
    val testReq = Vec(params.maxTestNum, Decoupled(new CompoundRRLookup(params, addrBits)))
    val testResp = Flipped(Vec(params.maxTestNum, Valid(new CompoundRRResult(params, addrBits))))
    val phaseDone = Output(Bool())
    val clear = Input(Bool())
    val winners = Output(Vec(2, new CompoundTeacherWinner(params)))
    val fallback = Output(new CompoundTeacherWinner(params))
    val roundDrain = Output(Bool())
    val idle = Output(Bool())
    val roundEnd = Output(Bool())
    val acceptedMask = Output(UInt(params.maxTestNum.W))
  })

  private def rrBank(addr: UInt): UInt = {
    if (params.bankNum == 1) 0.U(1.W)
    else {
      val line = addr >> offsetBits
      val idx =
        if (params.rrIdxBits == 0) 0.U(1.W)
        else line(params.rrIdxBits - 1, 0) ^ line(2 * params.rrIdxBits - 1, params.rrIdxBits)
      idx(log2Ceil(params.bankNum) - 1, 0)
    }
  }

  val s_running :: s_roundDrain :: s_phaseDone :: Nil = Enum(3)
  val state = RegInit(s_running)
  val phase = RegInit(false.B)
  val scores = RegInit(VecInit(Seq.fill(params.offsetCount)(0.U(params.scoreBits.W))))
  val offsets = VecInit(params.offsets.map(_._1.S(params.offsetWidth.W)))
  val domains = VecInit(params.offsets.map(_._2.U(1.W)))
  val basePtr = RegInit(0.U(ptrBits.W))
  val completedRounds = RegInit(0.U(params.roundBits.W))
  val outstanding = RegInit(0.U(outstandingBits.W))
  val bestScore = RegInit(0.U(params.scoreBits.W))
  val bestPtr = RegInit(0.U(ptrBits.W))
  val domainBestScore = RegInit(VecInit(Seq.fill(2)(0.U(params.scoreBits.W))))
  val domainBestPtr = RegInit(VecInit((0 until 2).map { d => params.offsets.indexWhere(_._2 == d).U(ptrBits.W) }))

  val lanePtrs = Wire(Vec(params.maxTestNum, UInt((ptrBits + 1).W)))
  val banks = Wire(Vec(params.maxTestNum, UInt(math.max(1, log2Ceil(params.bankNum)).W)))
  val accepted = Wire(Vec(params.maxTestNum, Bool()))
  for (lane <- 0 until params.maxTestNum) {
    lanePtrs(lane) := basePtr +& lane.U
    val inRound = lanePtrs(lane) < params.offsetCount.U
    val ptr = lanePtrs(lane)(ptrBits - 1, 0)
    val byteOffset = (offsets(ptr) << offsetBits).pad(addrBits + 1)
    val lookupAddr = (Cat(0.U(1.W), io.req.bits).asSInt - byteOffset).asUInt
    val laneBank = rrBank(lookupAddr(addrBits - 1, 0))
    banks(lane) := laneBank
    // Offer the conflict-free window independently of SRAM ready. RR grants a consecutive prefix.
    val previousOffered = if (lane == 0) true.B else io.testReq(lane - 1).valid
    val conflict = if (lane == 0) false.B else (0 until lane).map(j => banks(j) === laneBank).reduce(_ || _)
    io.testReq(lane).valid := state === s_running && io.req.valid && inRound && previousOffered && !conflict
    io.testReq(lane).bits.addr := lookupAddr(addrBits - 1, 0)
    io.testReq(lane).bits.ptr := ptr
    io.testReq(lane).bits.domain := domains(ptr).asBool
    io.testReq(lane).bits.lane := lane.U
    io.testReq(lane).bits.round := completedRounds
    io.testReq(lane).bits.phase := phase
    accepted(lane) := io.testReq(lane).fire
  }
  io.req.ready := state === s_running && io.testReq(0).ready
  io.acceptedMask := accepted.asUInt
  val acceptedCount = PopCount(accepted)
  val responseCount = PopCount(io.testResp.map(_.valid))
  val roundEnd = io.req.fire && (basePtr +& acceptedCount) === params.offsetCount.U
  io.roundEnd := roundEnd

  // Every lane is folded in test order, including the winner comparison.
  val nextScores = (0 to params.maxTestNum).map(_ => Wire(Vec(params.offsetCount, UInt(params.scoreBits.W))))
  val nextBestScore = Wire(Vec(params.maxTestNum + 1, UInt(params.scoreBits.W)))
  val nextBestPtr = Wire(Vec(params.maxTestNum + 1, UInt(ptrBits.W)))
  val nextDomainScore = (0 to params.maxTestNum).map(_ => Wire(Vec(2, UInt(params.scoreBits.W))))
  val nextDomainPtr = (0 to params.maxTestNum).map(_ => Wire(Vec(2, UInt(ptrBits.W))))
  nextScores.head := scores
  nextBestScore(0) := bestScore
  nextBestPtr(0) := bestPtr
  nextDomainScore.head := domainBestScore
  nextDomainPtr.head := domainBestPtr
  for (lane <- 0 until params.maxTestNum) {
    val resp = io.testResp(lane)
    val ptr = resp.bits.lookup.ptr
    val domain = resp.bits.lookup.domain
    val oldScore = nextScores(lane)(ptr)
    val newScore = Mux(oldScore === params.scoreMax.U, oldScore, oldScore + 1.U)
    val hit = resp.valid && resp.bits.hit
    nextScores(lane + 1) := nextScores(lane)
    when(hit) { nextScores(lane + 1)(ptr) := newScore }
    val replaceGlobal = hit && newScore > nextBestScore(lane)
    nextBestScore(lane + 1) := Mux(replaceGlobal, newScore, nextBestScore(lane))
    nextBestPtr(lane + 1) := Mux(replaceGlobal, ptr, nextBestPtr(lane))
    nextDomainScore(lane + 1) := nextDomainScore(lane)
    nextDomainPtr(lane + 1) := nextDomainPtr(lane)
    val replaceDomain = hit &&
      (newScore > nextDomainScore(lane)(domain) ||
        (newScore === nextDomainScore(lane)(domain) && ptr < nextDomainPtr(lane)(domain)))
    when(replaceDomain) {
      nextDomainScore(lane + 1)(domain) := newScore
      nextDomainPtr(lane + 1)(domain) := ptr
    }
    when(resp.valid) {
      assert(resp.bits.lookup.phase === phase, "RR result must belong to the active Teacher phase")
      assert(
        resp.bits.lookup.round < completedRounds || (state === s_running && resp.bits.lookup.round === completedRounds),
        "RR result has an invalid round"
      )
      assert(resp.bits.lookup.lane === lane.U, "RR result lane identity changed")
      assert(domains(ptr).asBool === domain, "RR result domain identity changed")
      assert(state =/= s_phaseDone, "No RR result may cross the phase fence")
    }
  }
  scores := nextScores.last
  bestScore := nextBestScore(params.maxTestNum)
  bestPtr := nextBestPtr(params.maxTestNum)
  domainBestScore := nextDomainScore.last
  domainBestPtr := nextDomainPtr.last
  outstanding := outstanding + acceptedCount - responseCount

  when(io.req.fire) {
    assert(accepted(0), "A committed train must accept at least one Teacher test")
    when(roundEnd) {
      basePtr := 0.U
      completedRounds := completedRounds + 1.U
      state := s_roundDrain
    }.otherwise { basePtr := basePtr + acceptedCount }
  }
  // The last returning batch can hit scoreMax. nextBestScore includes those hits on the drain's final edge.
  when(state === s_roundDrain && outstanding === responseCount) {
    state := Mux(
      nextBestScore(params.maxTestNum) >= params.scoreMax.U || completedRounds === params.roundMax.U,
      s_phaseDone,
      s_running
    )
  }
  when(io.clear) {
    assert(state === s_phaseDone && outstanding === 0.U, "Teacher clear requires a drained phase")
    state := s_running
    phase := !phase
    scores.foreach(_ := 0.U)
    basePtr := 0.U
    completedRounds := 0.U
    bestScore := 0.U
    bestPtr := 0.U
    domainBestScore.foreach(_ := 0.U)
    for (d <- 0 until 2) { domainBestPtr(d) := params.offsets.indexWhere(_._2 == d).U }
  }

  for (d <- 0 until 2) {
    io.winners(d).valid := state === s_phaseDone && domainBestScore(d) > params.domains(d).badScore.U
    io.winners(d).offset := offsets(domainBestPtr(d))
    io.winners(d).score := domainBestScore(d)
    io.winners(d).domain := (d == 1).B
  }
  io.fallback.valid := state === s_phaseDone && bestScore > params.fallbackBadScore.U
  io.fallback.offset := offsets(bestPtr)
  io.fallback.score := bestScore
  io.fallback.domain := domains(bestPtr).asBool
  io.phaseDone := state === s_phaseDone
  io.roundDrain := state === s_roundDrain
  io.idle := outstanding === 0.U

  assert(responseCount <= outstanding, "RR returned a result without an outstanding lookup")
  assert((accepted.asUInt & (accepted.asUInt + 1.U)) === 0.U, "Teacher accepted mask must be a low-bit prefix")
  for (i <- 0 until params.maxTestNum; j <- i + 1 until params.maxTestNum) {
    assert(!(accepted(i) && accepted(j) && banks(i) === banks(j)), "Teacher reads must use distinct RR banks")
  }
  XSPerfAccumulate("teacher_tests", acceptedCount)
  XSPerfHistogram("teacher_accepted_lanes", acceptedCount, io.req.fire, 0, params.maxTestNum + 1)
  XSPerfAccumulate("teacher_rounds", roundEnd)
  XSPerfAccumulate("teacher_phases", io.clear)
  XSPerfAccumulate("teacher_round_drain_cycles", state === s_roundDrain)
  XSPerfAccumulate("teacher_boundary_lanes", Mux(roundEnd, params.maxTestNum.U - acceptedCount, 0.U))
}
