package xscache.prism

import chisel3._
import chisel3.util._

class PrismDemandSample extends Bundle {
  val useful = Bool()
  val llcHitPrefix = UInt(64.W)
  val llcLoadPrefix = UInt(64.W)
}

/** Sampling runs before the current demand's prediction and training. */
class PrismSampling(
  interval: Long = 10000000L,
  windowLength: Int = 100000,
  diagnostic: Option[PrismDiagnostic] = None
) extends Module {
  require(windowLength > 0 && interval > windowLength)
  val io = IO(new Bundle {
    val start = Flipped(Decoupled(Bool()))
    val demand = Flipped(Decoupled(new PrismDemandSample))
    val proceed = Decoupled(Bool())
    val complete = Flipped(Valid(new PrismEventResult))
    val resize = Decoupled(new PrismAllocation)
    val resized = Flipped(Valid(Bool()))
    val restart = Input(Bool())
    val abort = Output(Bool())
    val fault = Output(Bool())
    val window = Valid(new PrismWindow)
    val allocation = Output(new PrismAllocation)
    val sampling = Output(Bool())
    val failedCount = Output(UInt(64.W))
    val reference = Option.when(diagnostic.nonEmpty)(Input(new PrismSamplingReference))
  })

  val policy = Module(new PrismAllocationPolicy(windowLength))
  val idle :: submitWindow :: awaitDecision :: requestResize :: awaitResize :: releaseDemand :: executing :: Nil = Enum(7)
  val state = RegInit(idle)
  val enabled = RegInit(false.B)
  val firstSample = RegInit(true.B)
  val sampling = RegInit(false.B)
  val demandCount = RegInit(0.U(64.W))
  val usefulCount = RegInit(0.U(64.W))
  val queuedCount = RegInit(0.U(64.W))
  val failedCount = RegInit(0.U(64.W))
  val startHits = Reg(UInt(64.W))
  val startLoads = Reg(UInt(64.W))
  val snapshot = Reg(new PrismWindow)
  val initialAllocation = Wire(new PrismAllocation)
  initialAllocation.markovWays := 8.U
  initialAllocation.patWays := 0.U
  val current = RegInit(initialAllocation)
  val requested = Reg(new PrismAllocation)
  val fault = RegInit(false.B)
  val selected = WireDefault(policy.io.allocation.bits)

  io.start.ready := state === idle && !fault
  io.demand.ready := state === idle && !io.start.valid && !fault
  io.proceed.valid := state === releaseDemand
  io.proceed.bits := sampling
  io.resize.valid := state === requestResize
  io.resize.bits := requested
  io.window.valid := policy.io.window.fire
  io.window.bits := snapshot
  io.allocation := current
  io.sampling := sampling
  io.failedCount := failedCount
  io.fault := fault
  io.abort := state === awaitResize && io.resized.valid && !io.resized.bits
  policy.io.window.valid := state === submitWindow
  policy.io.window.bits := snapshot
  policy.io.allocation.ready := state === awaitDecision

  when(io.start.fire) {
    enabled := true.B
    failedCount := 0.U
  }
  when(io.demand.fire) {
    state := releaseDemand
    when(enabled) {
      val nextCount = demandCount + 1.U
      val opening = firstSample || nextCount >= interval.U
      demandCount := Mux(opening, 0.U, nextCount)
      when(opening) {
        firstSample := false.B
        sampling := true.B
        startHits := io.demand.bits.llcHitPrefix
        startLoads := io.demand.bits.llcLoadPrefix
        usefulCount := io.demand.bits.useful
        queuedCount := 0.U
      }.elsewhen(sampling) {
        usefulCount := usefulCount + io.demand.bits.useful
        when(nextCount >= windowLength.U) {
          snapshot.llcHits := io.demand.bits.llcHitPrefix - startHits
          snapshot.llcLoads := io.demand.bits.llcLoadPrefix - startLoads
          snapshot.useful := usefulCount + io.demand.bits.useful
          snapshot.queued := queuedCount
          snapshot.failed := failedCount
          snapshot.markovWays := current.markovWays
          failedCount := 0.U
          sampling := false.B
          state := submitWindow
        }
      }
    }
  }
  when(policy.io.window.fire) { state := awaitDecision }
  when(policy.io.allocation.fire) {
    requested := selected
    state := Mux(selected.asUInt === current.asUInt, releaseDemand, requestResize)
  }
  when(io.resize.fire) { state := awaitResize }
  when(state === awaitResize && io.resized.valid) {
    when(io.resized.bits) {
      current := requested
      state := releaseDemand
    }.otherwise {
      enabled := false.B
      sampling := false.B
      fault := true.B
      state := idle
    }
  }
  when(io.proceed.fire) { state := executing }
  when(io.complete.valid) {
    assert(state === executing && !io.complete.bits.eviction)
    when(!io.complete.bits.aborted) {
      failedCount := failedCount + io.complete.bits.failed
      when(sampling) { queuedCount := queuedCount + io.complete.bits.markovAccepted }
    }
    state := idle
  }
  when(io.restart) {
    assert(state === idle)
    enabled := false.B
    firstSample := true.B
    sampling := false.B
    demandCount := 0.U
    usefulCount := 0.U
    queuedCount := 0.U
    failedCount := 0.U
    current := initialAllocation
  }

  diagnostic.foreach { settings =>
    val reference = io.reference.get.reference
    val session = RegInit(0.U(32.W))
    val demands = RegInit(0.U(64.W))
    val windows = RegInit(0.U(64.W))
    val openDemand = Reg(UInt(64.W))
    val openSequence = Reg(UInt(64.W))
    val openCycle = Reg(UInt(64.W))
    val openRetired = Reg(UInt(64.W))
    val opening = firstSample || demandCount + 1.U >= interval.U
    val openingNow = io.demand.fire && enabled && opening
    val closingNow = io.demand.fire && enabled && !opening && sampling &&
      demandCount + 1.U >= windowLength.U
    when(io.start.fire) {
      assert(session === 0.U, "PRISM quota diagnosis requires a single sampling session")
      session := session + 1.U
    }
    when(io.demand.fire && enabled) {
      assert(!demands.andR)
      demands := demands + 1.U
    }
    when(openingNow) {
      openDemand := demands + 1.U
      openSequence := io.reference.get.sequence
      openCycle := reference.cycle
      openRetired := reference.retired
    }
    when(closingNow) {
      assert(!windows.andR)
      windows := windows + 1.U
    }
    if (settings.replay) {
      selected := current
      if (settings.changes.nonEmpty) {
        val pointer = RegInit(0.U(log2Ceil(settings.changes.size + 1).max(1).W))
        // The terminal index is addressable while remaining disables its use.
        val rows = settings.changes :+ settings.changes.last
        val rowWindows = VecInit(rows.map(_.window.U(64.W)))
        val oldMarkov = VecInit(rows.map(_.oldMarkov.U(4.W)))
        val oldPat = VecInit(rows.map(_.oldPat.U(2.W)))
        val markov = VecInit(rows.map(_.markov.U(4.W)))
        val pat = VecInit(rows.map(_.pat.U(2.W)))
        val remaining = pointer < settings.changes.size.U
        val matches = remaining && rowWindows(pointer) === windows
        when(matches) {
          selected.markovWays := markov(pointer)
          selected.patWays := pat(pointer)
        }
        when(policy.io.allocation.fire && remaining) {
          assert(rowWindows(pointer) >= windows, "PRISM quota replay skipped an unconsumed change")
          when(matches) {
            assert(current.markovWays === oldMarkov(pointer) && current.patWays === oldPat(pointer),
              "PRISM quota replay previous allocation mismatch")
            pointer := pointer + 1.U
          }
        }
      }
    }
    when(io.restart) { assert(false.B, "PRISM quota diagnosis does not span runtime restart") }
    val trace = new PrismTrace(true)
    trace("quota_start", io.start.fire, "session" -> (session + 1.U),
      "reference" -> reference.cycle, "retired" -> reference.retired, "retire" -> reference.retire)
    trace("quota_open", openingNow, "session" -> session, "window" -> (windows + 1.U),
      "demand" -> (demands + 1.U), "seq" -> io.reference.get.sequence,
      "reference" -> reference.cycle, "retired" -> reference.retired,
      "hits" -> io.demand.bits.llcHitPrefix, "loads" -> io.demand.bits.llcLoadPrefix)
    trace("quota_close", closingNow, "session" -> session, "window" -> (windows + 1.U),
      "demand" -> (demands + 1.U), "seq" -> io.reference.get.sequence,
      "reference" -> reference.cycle, "retired" -> reference.retired, "retire" -> reference.retire,
      "openDemand" -> openDemand, "openSeq" -> openSequence, "openCycle" -> openCycle,
      "openRetired" -> openRetired, "startHits" -> startHits, "startLoads" -> startLoads,
      "endHits" -> io.demand.bits.llcHitPrefix, "endLoads" -> io.demand.bits.llcLoadPrefix,
      "useful" -> (usefulCount + io.demand.bits.useful), "queued" -> queuedCount,
      "failed" -> failedCount, "markov" -> current.markovWays, "pat" -> current.patWays)
    trace("quota_decision", policy.io.allocation.fire, "session" -> session, "window" -> windows,
      "seq" -> io.reference.get.sequence, "reference" -> reference.cycle, "retired" -> reference.retired,
      "naturalMarkov" -> policy.io.allocation.bits.markovWays, "naturalPat" -> policy.io.allocation.bits.patWays,
      "markov" -> selected.markovWays, "pat" -> selected.patWays,
      "oldMarkov" -> current.markovWays, "oldPat" -> current.patWays,
      "replay" -> settings.replay.B, "beyondSource" -> (settings.replay.B && windows > settings.sourceWindows.U))
    trace("quota_resize", io.resize.fire, "session" -> session, "window" -> windows,
      "reference" -> reference.cycle, "retired" -> reference.retired,
      "markov" -> requested.markovWays, "pat" -> requested.patWays)
    trace("quota_complete", state === awaitResize && io.resized.valid,
      "session" -> session, "window" -> windows, "reference" -> reference.cycle,
      "retired" -> reference.retired, "success" -> io.resized.bits,
      "markov" -> requested.markovWays, "pat" -> requested.patWays)
  }
}
