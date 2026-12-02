// Copyright (c) 2026 Institute of Computing Technology, Chinese Academy of Sciences
// XiangShan is licensed under Mulan PSL v2. See LICENSE for more details.

package xscache.coupledL2.prefetch.compoundBop

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import utility.{Constantin, XSPerfAccumulate}
import xscache.coupledL2.L2ToL1TlbIO
import xscache.coupledL2.prefetch.{PrefetchModule, PrefetchReq, PrefetchTrain}

/** Demand learning and candidate issue are pipelined. Only a round tail waits for the Teacher decision. */
class CompoundBOP(cp: CompoundBOPParameters)(implicit p: Parameters) extends PrefetchModule {
  require(vaddrBitsOpt.nonEmpty, "CompoundBOP requires virtual training addresses")
  require(offsetBits == 6, "CompoundBOP pairs_low9 requires 64-byte cache lines")
  println(cp.describe)

  val io = IO(new Bundle {
    val enable = Input(Vec(2, Bool()))
    val fdbkDegree = Input(UInt(degreeBits.W))
    val train = Flipped(Decoupled(new PrefetchTrain))
    val tlb_req = new L2ToL1TlbIO(nRespDups = 1)
    val req = Decoupled(new PrefetchReq)
  })
  private val cstEnable = Constantin.createRecord("compound_bop_enable" + cacheParams.hartId.toString, initValue = 1)
  val trainBuffer = Module(new Queue(new PrefetchTrain, cp.trainBufferEntries, flow = true))
  trainBuffer.io.enq <> io.train
  val teacher = Module(new TeacherScoreTable(cp, fullVAddrBits, offsetBits))
  val rr =
    Module(new BankedRecentRequestTable(cp, fullVAddrBits, offsetBits, cacheParams.hasMbist, cacheParams.hasSramCtl))
  val student = Module(new StudentCoverageLearner(cp))
  val delayQueue = Module(new SharedDelayQueue(cp, fullVAddrBits))
  val buffers = Module(new CompoundPrefetchBuffers(cp))
  rr.io.r <> teacher.io.testReq
  teacher.io.testResp := rr.io.resp
  io.tlb_req <> buffers.io.tlb_req
  io.req <> buffers.io.out_req

  rr.io.w <> delayQueue.io.rr
  student.io.delayed <> delayQueue.io.student
  val demand = trainBuffer.io.deq
  val trainAddr = Cat(demand.bits.vaddr.get, 0.U(offsetBits.W))
  teacher.io.req.bits := trainAddr
  student.io.train.bits := trainAddr
  // Both learners must see the same demand exactly once. Offer it to each only when its peer can take it.
  // The DQ gets one copy on commit. A full DQ can discard that copy while both learners keep going.
  teacher.io.req.valid := demand.valid && student.io.train.ready
  student.io.train.valid := demand.valid && teacher.io.req.ready
  demand.ready := teacher.io.req.ready && student.io.train.ready
  val trainCommit = demand.fire
  delayQueue.io.in.valid := trainCommit
  delayQueue.io.in.bits := trainAddr

  student.io.phaseEnd.valid := teacher.io.phaseDone
  for (d <- 0 until 2) {
    student.io.phaseEnd.bits.winners(d).valid := teacher.io.winners(d).valid
    student.io.phaseEnd.bits.winners(d).bits := teacher.io.winners(d).offset
  }
  student.io.phaseEnd.bits.fallback.valid := teacher.io.fallback.valid
  student.io.phaseEnd.bits.fallback.offset := teacher.io.fallback.offset
  student.io.phaseEnd.bits.fallback.domain := teacher.io.fallback.domain
  student.io.phaseEnd.bits.fallback.role := 0.U
  teacher.io.clear := student.io.phaseDone

  val baseAddr = RegEnable(trainAddr, trainCommit)
  val basePPN = RegEnable(demand.bits.addr(fullAddressBits - 1, pageOffsetBits), trainCommit)
  val needT = RegEnable(demand.bits.needT, trainCommit)
  val source = RegEnable(demand.bits.source, trainCommit)
  val gates = RegEnable(student.io.issueAllowed, trainCommit)
  val enables = RegEnable(VecInit(io.enable.map(_ && cstEnable.orR && io.fdbkDegree.orR)), trainCommit)
  val s1_selected = RegEnable(student.io.selected, trainCommit)
  val s1_normal = RegNext(trainCommit && !teacher.io.roundEnd, false.B)
  val tailPending = RegInit(false.B)
  val issueTail = tailPending && !teacher.io.roundDrain && !teacher.io.phaseDone
  // The last lookup can end the phase. Hold that demand in s1 until the Teacher knows the result.
  // On reopening, s1 issues the held demand while s0 can accept the next one on the same edge.
  when(teacher.io.roundEnd || issueTail) { tailPending := teacher.io.roundEnd }
  val boundary = RegNext(teacher.io.clear, false.B)
  val issue = s1_normal || issueTail
  // Only a phase-ending demand uses the newly selected offsets. Its gates, enables and addresses
  // still belong to the cycle in which that demand committed.
  val roleOffsets = Mux(boundary, student.io.selected, s1_selected)
  val selectedAllowed = VecInit(roleOffsets.map(s => s.valid && gates(s.domain)))
  for (d <- 0 until 2) {
    val selected = Wire(new CompoundSelectedOffset(cp))
    selected := Mux(roleOffsets(0).domain === d.U && selectedAllowed(0), roleOffsets(0), roleOffsets(1))
    val eligible = (0 until 2).map(i => selectedAllowed(i) && roleOffsets(i).domain === d.U).reduce(_ || _)
    val offsetBytes = (selected.offset.pad(fullVAddrBits + 2) << offsetBits)
    val sum = Cat(0.U(2.W), baseAddr).asSInt +& offsetBytes
    val target = sum.asUInt(fullVAddrBits - 1, 0)
    val inRange = sum >= 0.S && (sum.asUInt >> fullVAddrBits) === 0.U
    val samePage = target(fullVAddrBits - 1, pageOffsetBits) === baseAddr(fullVAddrBits - 1, pageOffsetBits)
    val req = buffers.io.in_req(d)
    req.valid := issue && enables(d) && eligible && inRange &&
      (cp.crossPage.B || samePage)
    req.bits.full_vaddr := target
    req.bits.needT := needT
    req.bits.source := source
    req.bits.domain := (d == 1).B
    req.bits.extra := selected.role.asBool && selectedAllowed(0)
    req.bits.issueOffset := selected.offset
    // Translation preserves the page offset. Within the training page, its saved PA supplies the PPN.
    req.bits.samePagePaddrValid := samePage
    req.bits.samePagePaddr := Cat(basePPN, target(pageOffsetBits - 1, 0))
    req.bits.contextTag := basePPN
    XSPerfAccumulate(s"compound_domain_${d}_candidate", req.valid)
    XSPerfAccumulate(s"compound_domain_${d}_alloc", buffers.io.candidateAlloc(d))
    XSPerfAccumulate(
      s"compound_domain_${d}_gate_block",
      issue && roleOffsets.map(s => s.valid && s.domain === d.U).reduce(_ || _) && !gates(d)
    )
    XSPerfAccumulate(
      s"compound_domain_${d}_address_drop",
      issue && eligible && (!inRange || (!cp.crossPage.B && !samePage))
    )
  }

  assert(teacher.io.req.fire === trainCommit, "Teacher must commit exactly with the demand")
  assert(student.io.train.fire === trainCommit, "Student must query exactly with the demand")
  assert(delayQueue.io.in.valid === trainCommit)
  assert(!s1_normal || !tailPending)
  assert(!tailPending || !trainCommit || issueTail, "Cannot overwrite a pending round tail")
  assert(!boundary || issueTail, "Phase boundary must issue exactly once on reopening")
  when(teacher.io.clear) {
    assert(tailPending && teacher.io.idle && teacher.io.phaseDone && !trainCommit)
  }
  XSPerfAccumulate("compound_train_accept", io.train.fire)
  XSPerfAccumulate("compound_train_commit", trainCommit)
  XSPerfAccumulate("compound_train_buffer_full_cycles", !trainBuffer.io.enq.ready)
  XSPerfAccumulate("compound_commit_back_to_back", trainCommit && RegNext(trainCommit, false.B))
  XSPerfAccumulate("compound_phase_drain_cycles", teacher.io.phaseDone)
  // Attribute a waiting demand once, in fence / Student / RR order.
  val fence = teacher.io.roundDrain || teacher.io.phaseDone
  XSPerfAccumulate("compound_train_wait_fence", demand.valid && fence)
  XSPerfAccumulate("compound_train_wait_student", demand.valid && !fence && !student.io.train.ready)
  XSPerfAccumulate("compound_train_wait_rr", demand.valid && !fence && student.io.train.ready && !teacher.io.req.ready)
  XSPerfAccumulate("compound_tlb_fire", io.tlb_req.req.fire)
  XSPerfAccumulate("compound_prefetch_fire", io.req.fire)
  for (d <- 0 until 2; role <- 0 until 2) {
    XSPerfAccumulate(
      s"compound_prefetch_domain_${d}_role_$role",
      io.req.fire && buffers.io.out_domain === (d == 1).B && buffers.io.out_extra === (role == 1).B
    )
  }
}
