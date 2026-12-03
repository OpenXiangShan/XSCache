// Copyright (c) 2026 Institute of Computing Technology, Chinese Academy of Sciences
// XiangShan is licensed under Mulan PSL v2. See LICENSE for more details.

package xscache.coupledL2.prefetch.compoundBop

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import utility.{XSPerfAccumulate, XSPerfHistogram}

class CompoundTeacherWinner(params: CompoundBOPParameters) extends Bundle {
  val valid = Bool()
  val offset = SInt(params.offsetWidth.W)
  val score = UInt(params.scoreBits.W)
  val domain = Bool()
}

/** One ordered learner shared by both domains. RR responses have a fixed latency and cannot stall. */
class TeacherScoreTable(params: CompoundBOPParameters, addrBits: Int, offsetBits: Int)(implicit p: Parameters)
    extends Module {
  private val ptrBits = math.max(1, log2Ceil(params.offsetCount))
  private val testCountBits = math.max(1, log2Ceil(params.maxTestNum + 1))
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
  val scores = RegInit(VecInit(Seq.fill(params.offsetCount)(0.U(params.scoreBits.W))))
  val offsets = VecInit(params.offsets.map(_._1.S(params.offsetWidth.W)))
  val domains = VecInit(params.offsets.map(_._2.U(1.W)))
  // This pointer tracks tests assigned to RR or the FIFO. Score state advances independently when responses return.
  val nextTestPtr = RegInit(0.U(ptrBits.W))
  val completedRounds = RegInit(0.U(params.roundBits.W))
  val outstanding = RegInit(0.U(outstandingBits.W))
  val bestScore = RegInit(0.U(params.scoreBits.W))
  val bestPtr = RegInit(0.U(ptrBits.W))
  val domainBestScore = RegInit(VecInit(Seq.fill(2)(0.U(params.scoreBits.W))))
  val domainBestPtr = RegInit(VecInit((0 until 2).map { d => params.offsets.indexWhere(_._2 == d).U(ptrBits.W) }))
  val testQueue = Module(new TeacherTestQueue(params, addrBits))

  val remainingTests = params.offsetCount.U((ptrBits + 1).W) - nextTestPtr
  val generatedCount = Wire(UInt(testCountBits.W))
  generatedCount := Mux(remainingTests > params.maxTestNum.U, params.maxTestNum.U, remainingTests)
  testQueue.io.enq.valid := state === s_running && io.req.valid
  testQueue.io.enq.bits.count := generatedCount
  for (lane <- 0 until params.maxTestNum) {
    val ptrWide = nextTestPtr +& lane.U
    val inRound = ptrWide < params.offsetCount.U
    val ptr = Mux(inRound, ptrWide(ptrBits - 1, 0), 0.U)
    val byteOffset = (offsets(ptr) << offsetBits).pad(addrBits + 1)
    val lookupAddr = (Cat(0.U(1.W), io.req.bits).asSInt - byteOffset).asUInt
    testQueue.io.enq.bits.tests(lane).addr := lookupAddr(addrBits - 1, 0)
    testQueue.io.enq.bits.tests(lane).ptr := ptr
  }
  io.req.ready := state === s_running && testQueue.io.enq.ready

  // RR receives the oldest conflict-free prefix. When the FIFO is empty this may be the current train's batch.
  val banks = Wire(Vec(params.maxTestNum, UInt(math.max(1, log2Ceil(params.bankNum)).W)))
  val offered = Wire(Vec(params.maxTestNum, Bool()))
  val issued = Wire(Vec(params.maxTestNum, Bool()))
  for (lane <- 0 until params.maxTestNum) {
    val test = testQueue.io.deq(lane)
    val laneBank = rrBank(test.bits.addr)
    banks(lane) := laneBank
    val previousOffered = if (lane == 0) true.B else offered(lane - 1)
    val conflict = if (lane == 0) false.B else (0 until lane).map(j => banks(j) === laneBank).reduce(_ || _)
    offered(lane) := test.valid && previousOffered && !conflict
    io.testReq(lane).valid := offered(lane)
    io.testReq(lane).bits := test.bits
    issued(lane) := io.testReq(lane).fire
  }
  val issuedCount = PopCount(issued)
  testQueue.io.popCount := issuedCount

  val responseCount = PopCount(io.testResp.map(_.valid))
  val roundEnd = io.req.fire && (nextTestPtr +& generatedCount) === params.offsetCount.U
  io.roundEnd := roundEnd

  // Fold every returning lane in physical lane order so simultaneous hits update scores and winners deterministically.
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
    val ptrInRange = resp.bits.lookup.ptr < params.offsetCount.U
    val ptr = Mux(ptrInRange, resp.bits.lookup.ptr, 0.U)
    val domain = domains(ptr)
    val oldScore = nextScores(lane)(ptr)
    val newScore = Mux(oldScore === params.scoreMax.U, oldScore, oldScore + 1.U)
    val hit = resp.valid && resp.bits.hit && ptrInRange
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
      assert(ptrInRange, "RR result offset pointer must be in range")
      assert(state =/= s_phaseDone, "No RR result may cross the phase fence")
    }
  }
  scores := nextScores.last
  bestScore := nextBestScore(params.maxTestNum)
  bestPtr := nextBestPtr(params.maxTestNum)
  domainBestScore := nextDomainScore.last
  domainBestPtr := nextDomainPtr.last

  val outstandingAfterResponses = outstanding + issuedCount - responseCount
  outstanding := outstandingAfterResponses
  val queueDrainsThisCycle = testQueue.io.count === issuedCount
  val roundRetires = state === s_roundDrain && queueDrainsThisCycle && outstandingAfterResponses === 0.U

  when(io.req.fire) {
    when(roundEnd) {
      nextTestPtr := 0.U
      state := s_roundDrain
    }.otherwise {
      nextTestPtr := nextTestPtr + generatedCount
    }
  }
  // The final returning batch participates in the stop decision through nextBestScore on this same edge.
  when(roundRetires) {
    val retiredRounds = completedRounds + 1.U
    completedRounds := retiredRounds
    state := Mux(
      nextBestScore(params.maxTestNum) >= params.scoreMax.U || retiredRounds >= params.roundMax.U,
      s_phaseDone,
      s_running
    )
  }
  when(io.clear) {
    assert(state === s_phaseDone && testQueue.io.count === 0.U && outstanding === 0.U,
      "Teacher clear requires a drained phase")
    state := s_running
    scores.foreach(_ := 0.U)
    nextTestPtr := 0.U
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
  io.idle := testQueue.io.count === 0.U && outstanding === 0.U

  assert(responseCount <= outstanding, "RR returned a result without an outstanding lookup")
  assert((issued.asUInt & (issued.asUInt + 1.U)) === 0.U, "RR must accept a low-lane prefix")
  assert(!(state === s_phaseDone && testQueue.io.count =/= 0.U), "No queued test may cross the phase fence")
  for (i <- 0 until params.maxTestNum; j <- i + 1 until params.maxTestNum) {
    assert(!(issued(i) && issued(j) && banks(i) === banks(j)), "Teacher reads must use distinct RR banks")
  }

  val queuedFromTrain = Mux(
    testQueue.io.count === 0.U,
    Mux(io.req.fire, generatedCount - issuedCount, 0.U),
    Mux(io.req.fire, generatedCount, 0.U)
  )
  val dequeuedFromStorage = Mux(testQueue.io.count =/= 0.U, issuedCount, 0.U)
  val hasOfferedTest = testQueue.io.deq.map(_.valid).reduce(_ || _)
  XSPerfAccumulate("teacher_tests", issuedCount)
  // Keep this legacy name tied to RR issue width. The new per-train histogram tracks allocation separately.
  XSPerfHistogram("teacher_accepted_lanes", issuedCount, hasOfferedTest, 0, params.maxTestNum + 1)
  XSPerfHistogram("teacher_tests_per_train", generatedCount, io.req.fire, 0, params.maxTestNum + 1)
  XSPerfHistogram("teacher_rr_issued_lanes", issuedCount, hasOfferedTest, 0, params.maxTestNum + 1)
  XSPerfAccumulate("teacher_test_queue_enq", queuedFromTrain)
  XSPerfAccumulate("teacher_test_queue_deq", dequeuedFromStorage)
  XSPerfAccumulate("teacher_test_queue_full_stall", state === s_running && io.req.valid && !io.req.ready)
  XSPerfHistogram(
    "teacher_test_queue_occupancy",
    testQueue.io.count,
    true.B,
    0,
    params.teacherTestQueueEntries + 1
  )
  XSPerfAccumulate("teacher_rounds", roundRetires)
  XSPerfAccumulate("teacher_phases", io.clear)
  XSPerfAccumulate("teacher_round_drain_cycles", state === s_roundDrain)
  XSPerfAccumulate("teacher_boundary_lanes", Mux(roundEnd, params.maxTestNum.U - generatedCount, 0.U))
}
