// SPDX-License-Identifier: MulanPSL-2.0
package xscache.coupledL2.prefetch

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import utility.{MemReqSource, XSPerfAccumulate}

// Independent directory and refill events for one L2 slice.
class BopDemandSample(implicit p: Parameters) extends PrefetchBundle {
  val miss = Bool()
  val bopHit = Bool()
  val refill = Valid(UInt(timestampBits.W))

  def observe(feedback: PrefetchFeedbackBundle): Unit = {
    val dir = feedback.dirResult
    val source = dir.bits.replacerInfo
    val cpuLookup = dir.valid && source.channel === 1.U && MemReqSource.isCPUReq(source.reqSource)
    val meta = dir.bits.meta
    miss := cpuLookup && !dir.bits.hit
    bopHit := cpuLookup && dir.bits.hit && meta.prefetch.getOrElse(false.B) &&
    meta.prefetchSrc.getOrElse(PfSource.NoWhere.id.U) === PfSource.BOP.id.U

    val data = feedback.dataRefill
    refill.valid := data.valid && data.bits.isDemand && data.bits.isCleanCpuMiss
    refill.bits := data.bits.latency
  }
}

// Dynamic-C samples CPU directory traffic independently of BOP training and issue.
class BopDemandDelay(implicit p: Parameters) extends BOPModule {
  val io = IO(new Bundle {
    val demand = Input(Vec(banks, new BopDemandSample))
    val phaseEnd = Input(Bool())
    val dynamic = Output(Bool())
    val delay = Output(UInt(10.W))
  })

  // Directory traffic continues during training stalls. Include the phase-end
  // cycle and saturate the counters on extended stalls.
  private val countBits = 24
  private def phaseCount(events: UInt): UInt = {
    val count = RegInit(0.U(countBits.W))
    val sum = count +& events
    val next = Mux(sum(countBits), Fill(countBits, true.B), sum(countBits - 1, 0))
    count := Mux(io.phaseEnd, 0.U, next)
    next
  }

  private val missEvents = PopCount(io.demand.map(_.miss))
  private val hitEvents = PopCount(io.demand.map(_.bopHit))
  private val misses = phaseCount(missEvents)
  private val hits = phaseCount(hitEvents)
  private val total = misses +& hits
  private val twiceMisses = misses << 1
  private val threeMisses = twiceMisses +& misses
  private val gate = RegInit(false.B)
  private val nextGate = Mux(twiceMisses >= hits, true.B, Mux(threeMisses < hits, false.B, gate))
  when(io.phaseEnd && total.orR) {
    gate := nextGate
  }

  // Round 8 * clamp(8*M/(M+H) - 2, 0, 1) at the eight half-step thresholds.
  // For K >= j, compare 32*(3*M-H) against (2*j-1)*(M+H).
  private val scaled = Mux(threeMisses > hits, threeMisses - hits, 0.U) << 5
  private val triple = (total << 1) +& total
  private val thresholds = Seq(
    total,
    triple,
    (total << 2) +& total,
    (total << 3) - total,
    (total << 3) +& total,
    (total << 3) +& triple,
    (total << 4) - triple,
    (total << 4) - total
  )
  private val nextK = PopCount(thresholds.map(bound => scaled >= bound))

  // Seed the Q16.8 EWMA with the first refill after reset. Fold simultaneous
  // last beats in bank order and keep the estimate across phase boundaries.
  private val fraction = 8
  private val average = RegInit(0.U((timestampBits + fraction).W))
  private val initialized = RegInit(false.B)
  private val (nextAverage, nextInitialized) = io.demand.foldLeft((average, initialized)) {
    case ((previous, seen), sample) =>
      val latency = sample.refill.bits << fraction
      val delta = latency.zext - previous.zext
      val adjustment = (delta + 8.S) >> 4
      val updated = (previous.zext + adjustment).asUInt
      val estimate = Mux(seen, updated(average.getWidth - 1, 0), latency)
      (Mux(sample.refill.valid, estimate, previous), seen || sample.refill.valid)
  }
  average := nextAverage
  initialized := nextInitialized

  private val hasRefill = RegInit(false.B)
  private val refills = PopCount(io.demand.map(_.refill.valid))
  private val fresh = hasRefill || refills.orR
  hasRefill := !io.phaseEnd && fresh
  private val rounded = (nextAverage + (1 << (fraction - 1)).U) >> fraction
  private val latency = Mux(rounded < 64.U, 64.U, Mux(rounded > 300.U, 300.U, rounded(8, 0)))

  // Only the registered decision reaches the enqueue path. Missing evidence for
  // this phase selects 300 cycles without discarding the hysteresis or EWMA state.
  private val active = RegEnable(total.orR && fresh && nextGate, false.B, io.phaseEnd)
  private val k = RegEnable(nextK, 0.U(4.W), io.phaseEnd)
  private val gap = RegEnable(300.U - latency, 0.U(9.W), io.phaseEnd)
  private val multiples = VecInit(
    Seq(
      0.U,
      gap,
      gap << 1,
      (gap << 1) +& gap,
      gap << 2,
      (gap << 2) +& gap,
      (gap << 3) - (gap << 1),
      (gap << 3) - gap,
      gap << 3
    )
  )
  private val reduction = (multiples(k) + 4.U) >> 3
  io.dynamic := active
  io.delay := Mux(active, 300.U - reduction, 300.U)

  XSPerfAccumulate("demand_miss", missEvents)
  XSPerfAccumulate("demand_bop_hit", hitEvents)
  XSPerfAccumulate("demand_refills", refills)
  XSPerfAccumulate("demand_refill_cycles", io.demand.map(s => Mux(s.refill.valid, s.refill.bits, 0.U)).reduce(_ +& _))
  XSPerfAccumulate("gate_changes", io.phaseEnd && total.orR && gate =/= nextGate)
  XSPerfAccumulate("phases_no_refill", io.phaseEnd && !fresh)
  for (i <- 0 to 8) {
    XSPerfAccumulate(s"dynamic_k_${i}_phases", io.phaseEnd && active && k === i.U)
  }
}
