package xscache.prism

import chisel3._
import chisel3.util._

/** Owns runtime enable transitions while an already accepted sampling resize finishes. */
class PrismRuntime(params: PrismParams) extends Module {
  val io = IO(new Bundle {
    val control = Flipped(Valid(Bool()))
    val retired = Input(UInt(64.W))
    val debtFree = Input(Bool())
    val observationsEmpty = Input(Bool())
    val controllerBusy = Input(Bool())
    val metadataIdle = Input(Bool())
    val inputFault = Input(Bool())
    val resize = Flipped(Decoupled(new PrismAllocation))
    val resized = Valid(Bool())
    val request = Decoupled(new Bundle {
      val allocation = new PrismAllocation
      val enable = Bool()
    })
    val complete = Flipped(Decoupled(Bool()))
    val allocation = Input(new PrismAllocation)
    val enabled = Input(Bool())
    val partitionBusy = Input(Bool())
    val observe = Output(Bool())
    val stopIssue = Output(Bool())
    val restart = Output(Bool())
    val startSampling = Output(Bool())
    val startBefore = Output(Bool())
    val warmupReached = Output(Bool())
    val retiredTotal = Output(UInt(64.W))
    val released = Output(Bool())
    val fault = Output(Bool())
  })

  val run :: drain :: close :: closed :: open :: failed :: Nil = Enum(6)
  val state = RegInit(run)
  val noOwner :: samplingOwner :: closeOwner :: openOwner :: Nil = Enum(4)
  val owner = RegInit(noOwner)
  val sent = RegInit(false.B)
  val requests = Module(new Queue(chiselTypeOf(io.request.bits), 1))
  io.request <> requests.io.deq
  val closeAfterOpen = RegInit(false.B)
  val fault = RegInit(false.B)
  val total = RegInit(0.U(64.W))
  val reached = RegInit((params.warmupInsts == 0).B)
  val initialStart = RegInit((params.sampleAtReset || params.warmupInsts == 0).B)
  val nextTotal = total +& io.retired
  val crossing = !reached && total < params.warmupInsts.U && nextTotal >= params.warmupInsts.U
  total := nextTotal(63, 0)
  when(crossing) { reached := true.B }
  val wanted = io.control.valid && io.control.bits
  val stop = state =/= run || !wanted || fault || io.inputFault || !io.enabled
  val metadataFailed = io.complete.fire && !io.complete.bits
  val reopen = io.complete.fire && io.complete.bits && owner === openOwner
  val closingAgain = closeAfterOpen || io.control.valid && !io.control.bits
  val resetStart = initialStart && wanted && state === run && !fault && !io.inputFault
  io.startSampling := resetStart || crossing && wanted && state === run && !params.sampleAtReset.B &&
    !fault && !io.inputFault || reopen && !closingAgain &&
    (params.sampleAtReset.B || reached || crossing)
  io.startBefore := resetStart || reopen
  when(resetStart) { initialStart := false.B }
  when(reopen) { initialStart := false.B }
  io.warmupReached := reached
  io.retiredTotal := total
  io.observe := !stop
  io.stopIssue := stop
  io.restart := reopen
  io.fault := fault
  io.released := state === closed && !io.enabled && io.debtFree && io.metadataIdle

  val drained = io.debtFree && io.observationsEmpty && !io.controllerBusy &&
    io.metadataIdle && !io.partitionBusy && owner === noOwner
  val drainedPrevious = RegNext(drained, false.B)
  when(state === run && io.control.valid && !io.control.bits) { state := drain }
  when(state === drain && drained && drainedPrevious) { state := close }
  when(state === closed && wanted && !fault) {
    closeAfterOpen := false.B
    state := open
  }
  when(state === open && io.control.valid && !io.control.bits) { closeAfterOpen := true.B }

  val sampling = (state === run || state === drain) && io.resize.valid
  requests.io.enq.valid := owner === noOwner && !fault && !io.inputFault &&
    (sampling || state === close || state === open)
  requests.io.enq.bits.allocation := Mux(sampling, io.resize.bits, io.allocation)
  requests.io.enq.bits.enable := state =/= close
  when(state === open) {
    requests.io.enq.bits.allocation.markovWays := 8.U
    requests.io.enq.bits.allocation.patWays := 0.U
  }
  io.resize.ready := owner === noOwner && sampling && requests.io.enq.ready && !fault && !io.inputFault
  io.complete.ready := owner =/= noOwner && sent
  io.resized.valid := io.complete.fire && owner === samplingOwner
  io.resized.bits := io.complete.bits
  when(requests.io.enq.fire) {
    owner := Mux(sampling, samplingOwner, Mux(state === close, closeOwner, openOwner))
    sent := false.B
  }
  when(io.request.fire) { sent := true.B }
  when(io.complete.fire) {
    owner := noOwner
    sent := false.B
    when(owner === closeOwner) { state := closed }
    when(owner === openOwner) { state := Mux(closingAgain, drain, run) }
  }
  when(io.inputFault || metadataFailed) {
    fault := true.B
    state := failed
  }
  val rejectedResize = RegNext(state === failed && owner === noOwner && io.resize.fire, false.B)
  when(state === failed && owner === noOwner) { io.resize.ready := true.B }
  when(rejectedResize) {
    io.resized.valid := true.B
    io.resized.bits := false.B
  }
}
