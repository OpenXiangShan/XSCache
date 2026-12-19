package xscache.prism

import chisel3._
import chisel3.util._

/** Serializes observed events, BMP changes, and predictor execution. */
class PrismController(
  interval: Long = 10000000L,
  windowLength: Int = 100000,
  trace: Boolean = false,
  diagnostic: Option[PrismDiagnostic] = None
) extends Module {
  val io = IO(new Bundle {
    val event = Flipped(Decoupled(new PrismObservedEvent))
    val startSampling = Flipped(Decoupled(UInt(64.W)))
    val restart = Input(Bool())
    val halt = Input(Bool())
    val clearFilterThrough = Flipped(Valid(UInt(64.W)))
    val candidate = Decoupled(new PrismCandidate)
    val accepted = Flipped(Decoupled(Bool()))
    val metadata = Decoupled(new PrismMetaCommand)
    val metadataResult = Flipped(Decoupled(new PrismMetaResult))
    val metadataIdle = Input(Bool())
    val resize = Decoupled(new PrismAllocation)
    val resized = Flipped(Valid(Bool()))
    val epoch = Input(UInt(8.W))
    val permissionEpoch = Input(UInt(32.W))
    val allocation = Output(new PrismAllocation)
    val complete = Valid(new PrismEventResult)
    val window = Valid(new PrismWindow)
    val initialized = Output(Bool())
    val busy = Output(Bool())
    val fault = Output(Bool())
    val aborted = Output(UInt(64.W))
    val reference = Option.when(diagnostic.nonEmpty)(Input(new PrismDiagnosticReference))
  })

  val engine = Module(new PrismEngine(trace))
  val sampling = Module(new PrismSampling(interval, windowLength, diagnostic))
  val idle :: prepare :: awaitSample :: submit :: execute :: Nil = Enum(5)
  val state = RegInit(idle)
  val event = Reg(new PrismObservedEvent)
  sampling.io.reference.foreach { context =>
    context.reference := io.reference.get
    context.sequence := event.event.sequence
  }
  val aborted = RegInit(0.U(64.W))
  val fault = engine.io.fault || sampling.io.fault || io.halt
  sampling.io.start.valid := io.startSampling.valid && state === idle && io.initialized && !fault
  io.startSampling.ready := state === idle && io.initialized && (sampling.io.start.ready || fault)
  sampling.io.start.bits := true.B
  sampling.io.demand.valid := state === prepare
  sampling.io.demand.bits := event.sample
  sampling.io.proceed.ready := state === awaitSample
  sampling.io.complete.valid := engine.io.complete.valid && !engine.io.complete.bits.eviction
  sampling.io.complete.bits := engine.io.complete.bits
  io.resize <> sampling.io.resize
  sampling.io.resized := io.resized
  sampling.io.restart := io.restart
  io.allocation := sampling.io.allocation
  io.window := sampling.io.window

  engine.io.event.valid := state === submit
  engine.io.event.bits := event.event
  engine.io.markovWays := sampling.io.allocation.markovWays
  engine.io.patWays := sampling.io.allocation.patWays
  engine.io.epoch := io.epoch
  engine.io.permissionEpoch := io.permissionEpoch
  engine.io.clearFilterThrough := io.clearFilterThrough
  io.candidate <> engine.io.candidate
  engine.io.accepted <> io.accepted
  io.metadata <> engine.io.metadata
  engine.io.metadataResult <> io.metadataResult
  engine.io.metadataIdle := io.metadataIdle
  io.fault := engine.io.fault || sampling.io.fault
  io.aborted := aborted
  io.complete := engine.io.complete
  io.initialized := engine.io.initialized
  io.busy := state =/= idle
  io.event.ready := state === idle && !io.startSampling.valid && io.initialized
  when(io.event.fire) {
    when(fault) {
      aborted := aborted + 1.U
    }.otherwise {
      event := io.event.bits
      state := Mux(io.event.bits.event.eviction, submit, prepare)
    }
  }
  when(sampling.io.demand.fire) { state := awaitSample }
  when(sampling.io.proceed.fire) { state := submit }
  when(engine.io.event.fire) { state := execute }
  when(engine.io.complete.valid) {
    assert(state === execute)
    state := idle
    when(engine.io.complete.bits.aborted) { aborted := aborted + 1.U }
  }
  when(sampling.io.abort) {
    assert(state === awaitSample)
    aborted := aborted + 1.U
    state := idle
  }
  val traceEvent = new PrismTrace(trace)
  traceEvent("sampling_start", io.startSampling.fire, "cutoff" -> io.startSampling.bits)
  traceEvent("window", io.window.valid, "seq" -> event.event.sequence,
    "hits" -> io.window.bits.llcHits, "loads" -> io.window.bits.llcLoads,
    "useful" -> io.window.bits.useful, "queued" -> io.window.bits.queued,
    "failed" -> io.window.bits.failed, "markov" -> io.window.bits.markovWays)
}
