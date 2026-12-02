// Copyright (c) 2026 Institute of Computing Technology, Chinese Academy of Sciences
// XiangShan is licensed under Mulan PSL v2. See LICENSE for more details.

package xscache.coupledL2.prefetch.compoundBop

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import utility.XSPerfAccumulate

/** A demand offers one base address. RR consumes mature entries, then Student releases them in order. */
class SharedDelayQueue(params: CompoundBOPParameters, addrBits: Int)(implicit p: Parameters) extends Module {
  private val depth = params.dQEntries
  private val ptrBits = math.max(1, log2Ceil(depth))
  private val countBits = log2Ceil(depth + 1)
  private val latencyBits = log2Ceil(params.dQLatency + 1)
  val io = IO(new Bundle {
    val in = Flipped(Valid(UInt(addrBits.W)))
    val rr = Decoupled(UInt(addrBits.W))
    val student = Decoupled(UInt(addrBits.W))
    val occupancy = Output(UInt(countBits.W))
  })

  val entries = Reg(Vec(depth, UInt(addrBits.W)))
  val remaining = RegInit(VecInit(Seq.fill(depth)(0.U(latencyBits.W))))
  val tail = RegInit(0.U(ptrBits.W))
  val rrPtr = RegInit(0.U(ptrBits.W))
  val studentPtr = RegInit(0.U(ptrBits.W))
  // Starting at studentPtr, the first rrDoneCount live entries have reached RR. The remaining
  // count - rrDoneCount entries start at rrPtr and still owe an RR write. Both groups occupy slots.
  val count = RegInit(0.U(countBits.W))
  val rrDoneCount = RegInit(0.U(countBits.W))
  def advance(ptr: UInt): UInt = Mux(ptr === (depth - 1).U, 0.U, ptr + 1.U)
  def at[T <: Data](v: Vec[T], ptr: UInt): T = if (depth == 1) v(0) else v(ptr)

  // Use occupancy at the start of the cycle. A slot released from a full queue is reusable next cycle.
  val full = count === depth.U
  val enqueue = io.in.valid && !full
  val dropFull = io.in.valid && full
  io.rr.valid := rrDoneCount < count && at(remaining, rrPtr) === 0.U
  io.rr.bits := at(entries, rrPtr)
  io.student.valid := rrDoneCount =/= 0.U
  io.student.bits := at(entries, studentPtr)
  io.occupancy := count

  for (r <- remaining) { when(r =/= 0.U) { r := r - 1.U } }
  when(enqueue) {
    at(entries, tail) := io.in.bits
    at(remaining, tail) := params.dQLatency.U
    tail := advance(tail)
  }
  when(io.rr.fire) { rrPtr := advance(rrPtr) }
  when(io.student.fire) { studentPtr := advance(studentPtr) }
  count := count + enqueue - io.student.fire
  rrDoneCount := rrDoneCount + io.rr.fire - io.student.fire

  // The two counts distinguish a full lap from an empty span, even at depth one.
  def fromHead(distance: UInt): UInt = {
    val sum = studentPtr +& distance
    Mux(sum >= depth.U, sum - depth.U, sum)
  }
  assert(rrDoneCount <= count && count <= depth.U)
  assert(rrPtr === fromHead(rrDoneCount) && tail === fromHead(count))
  assert(!io.student.fire || rrDoneCount =/= 0.U)
  assert(!io.rr.fire || rrDoneCount < count)
  assert(io.in.valid === (enqueue ^ dropFull))
  XSPerfAccumulate("dq_offer", io.in.valid)
  XSPerfAccumulate("dq_enqueues", enqueue)
  XSPerfAccumulate("dq_drop_full", dropFull)
  XSPerfAccumulate("dq_full", full)
  XSPerfAccumulate("dq_occupancy", count)
  XSPerfAccumulate("dq_rr_write", io.rr.fire)
  XSPerfAccumulate("dq_rr_wait", io.rr.valid && !io.rr.ready)
  XSPerfAccumulate("dq_release", io.student.fire)
  XSPerfAccumulate("dq_delayed_wait", io.student.valid && !io.student.ready)
}
