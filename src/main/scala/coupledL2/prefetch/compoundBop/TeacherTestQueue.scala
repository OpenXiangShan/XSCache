// Copyright (c) 2026 Institute of Computing Technology, Chinese Academy of Sciences
// XiangShan is licensed under Mulan PSL v2. See LICENSE for more details.

package xscache.coupledL2.prefetch.compoundBop

import chisel3._
import chisel3.util._

/** The information that must survive until an RR lookup returns.
  *
  * Domain is derived from ptr, and the physical response port already identifies the issue lane. A round and phase
  * cannot advance until this queue and all RR responses are drained, so carrying those identities per test would only
  * duplicate state already held by the Teacher.
  */
class CompoundRRLookup(params: CompoundBOPParameters, addrBits: Int) extends Bundle {
  val addr = UInt(addrBits.W)
  val ptr = UInt(math.max(1, log2Ceil(params.offsetCount)).W)
}

class CompoundRRResult(params: CompoundBOPParameters, addrBits: Int) extends Bundle {
  val lookup = new CompoundRRLookup(params, addrBits)
  val hit = Bool()
}

class TeacherTestBatch(params: CompoundBOPParameters, addrBits: Int) extends Bundle {
  val count = UInt(math.max(1, log2Ceil(params.maxTestNum + 1)).W)
  val tests = Vec(params.maxTestNum, new CompoundRRLookup(params, addrBits))
}

/** A small ordered FIFO with atomic multi-enqueue and prefix multi-dequeue.
  *
  * When empty, the incoming batch is visible at the dequeue ports in the same cycle. Any prefix accepted by RR bypasses
  * storage, while the remaining suffix is saved. Once the FIFO contains an older test, only stored tests are visible;
  * new tests append behind them. Enqueue readiness includes entries removed in the same cycle.
  */
class TeacherTestQueue(params: CompoundBOPParameters, addrBits: Int) extends Module {
  private val depth = params.teacherTestQueueEntries
  private val width = params.maxTestNum
  private val countBits = math.max(1, log2Ceil(depth + 1))
  private val batchCountBits = math.max(1, log2Ceil(width + 1))

  require(depth >= width, "Teacher test queue must hold one complete test batch")

  val io = IO(new Bundle {
    val enq = Flipped(Decoupled(new TeacherTestBatch(params, addrBits)))
    val deq = Output(Vec(width, Valid(new CompoundRRLookup(params, addrBits))))
    val popCount = Input(UInt(batchCountBits.W))
    val count = Output(UInt(countBits.W))
  })

  val entries = Reg(Vec(depth, new CompoundRRLookup(params, addrBits)))
  val count = RegInit(0.U(countBits.W))
  val bypass = count === 0.U

  for (lane <- 0 until width) {
    val storedValid = lane.U < count
    val bypassValid = io.enq.valid && lane.U < io.enq.bits.count
    io.deq(lane).valid := Mux(bypass, bypassValid, storedValid)
    io.deq(lane).bits := Mux(bypass, io.enq.bits.tests(lane), entries(lane))
  }

  val storedPopCount = Mux(bypass, 0.U, io.popCount)
  val bypassPopCount = Mux(bypass, io.popCount, 0.U)
  val remainingStored = count - storedPopCount
  val incomingCount = Mux(io.enq.valid, io.enq.bits.count, 0.U)
  val requiredEntries = remainingStored +& incomingCount - bypassPopCount
  io.enq.ready := requiredEntries <= depth.U
  io.count := count

  val storedEnqCount = Mux(io.enq.fire, io.enq.bits.count - bypassPopCount, 0.U)
  val nextCount = remainingStored +& storedEnqCount
  val nextEntries = Wire(Vec(depth, new CompoundRRLookup(params, addrBits)))

  for (slot <- 0 until depth) {
    // Keep the carry bit for the range check. A narrow literal such as slot 1 would otherwise wrap on addition.
    val shiftedIndex = slot.U(countBits.W) +& storedPopCount
    val shiftedEntry = if (depth == 1) entries(0) else entries(shiftedIndex(log2Ceil(depth) - 1, 0))
    nextEntries(slot) := Mux(shiftedIndex < count, shiftedEntry, 0.U.asTypeOf(entries(slot)))
    for (batchSlot <- 0 until width) {
      val appendThisSlot = io.enq.fire && batchSlot.U < storedEnqCount &&
        slot.U === remainingStored + batchSlot.U
      val source = if (width == 1) {
        io.enq.bits.tests(0)
      } else {
        val sourceIndex = (bypassPopCount +& batchSlot.U)(log2Ceil(width) - 1, 0)
        io.enq.bits.tests(sourceIndex)
      }
      when(appendThisSlot) {
        nextEntries(slot) := source
      }
    }
  }

  when(storedPopCount =/= 0.U || io.enq.fire) {
    entries := nextEntries
    count := nextCount
  }

  val offeredCount = Mux(bypass, incomingCount, Mux(count > width.U, width.U, count))
  assert(io.popCount <= offeredCount, "Teacher test queue can only remove its offered prefix")
  when(io.enq.valid) {
    assert(io.enq.bits.count <= width.U, "Teacher test batch exceeds maxTestNum")
  }
  assert(count <= depth.U, "Teacher test queue overflowed")
  when(io.enq.fire) {
    assert(io.enq.bits.count =/= 0.U, "A committed train must allocate at least one test")
  }
}
