package xscache.prism

import chisel3._
import chisel3.util._

class PrismProtectionPort extends Bundle {
  val request = Decoupled(UInt(48.W))
  val response = Flipped(Decoupled(Bool()))
  val changed = Input(Bool())
}

class PrismIssued extends Bundle {
  val candidate = new PrismCandidate
  val permissionEpoch = UInt(32.W)
}

/** A submit succeeds after its full cache line passes the physical permission check. */
class PrismIssue(trace: Boolean = false, diagnosticSuppress: Boolean = false) extends Module {
  val io = IO(new Bundle {
    val candidate = Flipped(Decoupled(new PrismCandidate))
    val accepted = Decoupled(Bool())
    val protection = new PrismProtectionPort
    val request = Decoupled(new PrismIssued)
    val permissionEpoch = Output(UInt(32.W))
    val stop = Input(Bool())
    val fault = Output(Bool())
    val occupancy = Output(UInt(5.W))
    val idle = Output(Bool())
  })
  val idle :: check :: waitResponse :: respond :: Nil = Enum(4)
  val state = RegInit(idle)
  val candidate = Reg(new PrismCandidate)
  val cancelled = RegInit(false.B)
  val accepted = RegInit(false.B)
  val reason = Reg(UInt(3.W))
  val epoch = RegInit(0.U(32.W))
  val fault = RegInit(false.B)
  val kill = io.protection.changed || io.stop || fault
  val entries = Reg(Vec(16, new PrismIssued))
  val head = RegInit(0.U(4.W))
  val tail = RegInit(0.U(4.W))
  val count = RegInit(0.U(5.W))
  val valid = RegInit(VecInit(Seq.fill(16)(false.B)))
  val duplicate = VecInit(entries.zip(valid).map { case (entry, present) =>
    present && entry.candidate.block === candidate.block
  }).asUInt.orR
  val wouldEnqueue = state === waitResponse && io.protection.response.fire &&
    io.protection.response.bits && !cancelled && !kill && candidate.permissionEpoch === epoch && count < 16.U &&
    !duplicate && candidate.block.orR
  val enqueue = if (diagnosticSuppress) false.B else wouldEnqueue

  io.candidate.ready := state === idle
  io.accepted.valid := state === respond
  io.accepted.bits := accepted
  io.protection.request.valid := state === check && !kill
  io.protection.request.bits := Cat(candidate.block, 0.U(6.W))
  io.protection.response.ready := state === waitResponse
  io.request.valid := count.orR && !kill
  io.request.bits := entries(head)
  io.permissionEpoch := epoch
  io.fault := fault
  io.occupancy := count
  io.idle := state === idle && count === 0.U

  when(io.candidate.fire) {
    candidate := io.candidate.bits
    cancelled := kill || io.candidate.bits.permissionEpoch =/= epoch
    when(kill || io.candidate.bits.permissionEpoch =/= epoch) {
      accepted := false.B
      reason := Mux(kill, 1.U, 2.U)
      state := respond
    }.otherwise { state := check }
  }
  when(io.protection.request.fire) { state := waitResponse }
  when(state === check && kill) {
    accepted := false.B
    reason := 1.U
    state := respond
  }
  when(state === waitResponse && kill) { cancelled := true.B }
  when(io.protection.response.fire) {
    accepted := enqueue
    reason := Mux(cancelled || kill, 1.U, Mux(candidate.permissionEpoch =/= epoch, 2.U,
      Mux(!candidate.block.orR, 3.U, Mux(!io.protection.response.bits, 4.U,
        Mux(duplicate, 5.U, Mux(count === 16.U, 6.U, 0.U))))))
    if (diagnosticSuppress) {
      when(wouldEnqueue) { reason := 7.U }
    }
    state := respond
  }
  when(io.accepted.fire) { state := idle }

  count := count + enqueue.asUInt - io.request.fire.asUInt
  when(io.request.fire) {
    valid(head) := false.B
    head := head + 1.U
  }
  when(enqueue) {
    entries(tail).candidate := candidate
    entries(tail).permissionEpoch := epoch
    valid(tail) := true.B
    tail := tail + 1.U
  }
  when(io.protection.changed) {
    when(epoch.andR) { fault := true.B }.otherwise { epoch := epoch + 1.U }
  }
  when(kill) {
    count := 0.U
    head := 0.U
    tail := 0.U
    valid.foreach(_ := false.B)
  }
  assert(count <= 16.U)
  if (diagnosticSuppress) {
    assert(count === 0.U && !io.request.valid)
    when(io.accepted.valid) { assert(!io.accepted.bits) }
  }
  val diagnostic = new PrismTrace(trace)
  diagnostic("issue_decision", io.accepted.fire, "seq" -> candidate.sequence,
    "source" -> Mux(candidate.pat, 2.U, 1.U), "step" -> candidate.step,
    "block" -> candidate.block, "accepted" -> accepted, "reason" -> reason)
  diagnostic("issue_enqueue", enqueue, "seq" -> candidate.sequence,
    "source" -> Mux(candidate.pat, 2.U, 1.U), "step" -> candidate.step, "block" -> candidate.block)
  diagnostic("issue_depart", io.request.fire, "seq" -> io.request.bits.candidate.sequence,
    "source" -> Mux(io.request.bits.candidate.pat, 2.U, 1.U), "step" -> io.request.bits.candidate.step,
    "block" -> io.request.bits.candidate.block)
  for (index <- 0 until 16) {
    diagnostic("issue_cancel", kill && valid(index), "seq" -> entries(index).candidate.sequence,
      "source" -> Mux(entries(index).candidate.pat, 2.U, 1.U), "step" -> entries(index).candidate.step,
      "block" -> entries(index).candidate.block)
  }
}
