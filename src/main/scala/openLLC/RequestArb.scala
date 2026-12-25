/** *************************************************************************************
 * Copyright (c) 2020-2021 Institute of Computing Technology, Chinese Academy of Sciences
 * Copyright (c) 2020-2021 Peng Cheng Laboratory
 *
 * XiangShan is licensed under Mulan PSL v2.
 * You can use this software according to the terms and conditions of the Mulan PSL v2.
 * You may obtain a copy of Mulan PSL v2 at:
 * http://license.coscl.org.cn/MulanPSL2
 *
 * THIS SOFTWARE IS PROVIDED ON AN "AS IS" BASIS, WITHOUT WARRANTIES OF ANY KIND,
 * EITHER EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO NON-INFRINGEMENT,
 * MERCHANTABILITY OR FIT FOR A PARTICULAR PURPOSE.
 *
 * See the Mulan PSL v2 for more details.
 * *************************************************************************************
 */

package xscache.openLLC

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import scala.math.min
import utility.XSPerfAccumulate
import xscache.chi.HasCHIOpcodes

class RequestArb(entries: Int = 8)(implicit p: Parameters) extends LLCModule with HasClientInfo with HasCHIOpcodes {
  val io = IO(new Bundle() {
    /* receive incoming tasks from s1 */
    val busTask_s1 = Flipped(DecoupledIO(new Task()))
    val refillTask_s1 = Flipped(DecoupledIO(new Task()))
    val installTask_s1 = Flipped(DecoupledIO(new Task()))
    val candidates = Input(Vec(entries, new BlockInfo))
    val faults = Flipped(Vec(2, Valid(new LineFault)))
    val busEligible = Output(Vec(entries, Bool()))
    val refillEligible = Output(Vec(mshrs.refill, Bool()))
    val installEligible = Output(Vec(mshrs.response, Bool()))
    val installRead_s2 = Valid(new AtomicOwner)

    /* read local/client directory */
    val dirRead_s1 = DecoupledIO(new DirRead())

    /* send task to mainPipe */
    val taskToPipe_s2 = ValidIO(new Task())

    /* send refillBuf read request */
    val refillBufRead_s2 = ValidIO(new RefillBufRead())

    /* handle set conflict, capacity conflict and coherency conflict */
    val pipeInfo = Input(new PipeStatus())
    val refillInfo = Flipped(Vec(mshrs.refill, ValidIO(new BlockInfo())))
    val respInfo = Flipped(Vec(mshrs.response, ValidIO(new ResponseInfo())))
    val snpInfo = Flipped(Vec(mshrs.snoop, ValidIO(new BlockInfo())))
    val memInfo = Flipped(Vec(mshrs.memory, ValidIO(new MemInfo())))
  })

  def isDemandReadOpcode(opcode: UInt): Bool = opcode === ReadNotSharedDirty || opcode === ReadUnique
  def isStashOnceSharedOpcode(opcode: UInt): Bool = opcode === StashOnceShared
  def matchBusTaskBlockAddr(valid: Bool, tag: UInt, set: UInt, opcode: UInt)(opcodeMatch: UInt => Bool): Bool =
    valid && opcodeMatch(opcode) && Cat(tag, set) === busTaskBlockAddr_s1

  val pipeInfo   = io.pipeInfo
  val refillInfo = io.refillInfo
  val respInfo   = io.respInfo
  val snpInfo    = io.snpInfo
  val memInfo    = io.memInfo

  val task_s1 = Wire(Valid(new Task()))
  val task_s2 = Wire(Valid(new Task()))

  /* Stage 1 */
  def minSetBits = min(setBits, clientSetBits)

  val tag_s1   = task_s1.bits.tag
  val set_s1   = task_s1.bits.set
  def sameLine(left: BlockInfo, right: BlockInfo): Bool =
    Cat(left.tag, left.set) === Cat(right.tag, right.set)

  def pipeConflict(candidate: BlockInfo): Bool = {
    VecInit((0 until 5).map { stage =>
      val addressConflict = if (stage < 3) {
        pipeInfo.sets(stage)(minSetBits - 1, 0) === candidate.set(minSetBits - 1, 0)
      } else {
        Cat(pipeInfo.tags(stage), pipeInfo.sets(stage)) === Cat(candidate.tag, candidate.set)
      }
      pipeInfo.valids(stage) && (addressConflict || pipeInfo.reqIDs(stage) === candidate.reqID)
    }).asUInt.orR
  }

  def busyWrite(candidate: BlockInfo, refill: Boolean): Bool = {
    val opcode = candidate.opcode
    val clean = opcode === CleanInvalid || opcode === CleanShared || opcode === WriteCleanFull
    val read = isDemandReadOpcode(opcode) || isStashOnceSharedOpcode(opcode)
    memInfo.map { access =>
      access.valid && sameLine(candidate, access.bits) && access.bits.opcode === WriteNoSnpFull &&
        (refill.B || Atomic.isRequest(opcode) || clean || (read && !access.bits.w_datRsp))
    }.reduce(_ || _)
  }

  def isolated(candidate: BlockInfo): Bool = io.faults.map { record =>
    record.valid && Cat(record.bits.task.tag, record.bits.task.set) === Cat(candidate.tag, candidate.set)
  }.reduce(_ || _)

  def independentConflict(candidate: BlockInfo): Bool = {
    def overlaps(info: BlockInfo): Bool = sameLine(candidate, info) || candidate.reqID === info.reqID
    isolated(candidate) || pipeConflict(candidate) || busyWrite(candidate, refill = false) ||
      refillInfo.map(item => item.valid && overlaps(item.bits)).reduce(_ || _) ||
      respInfo.map(item => item.valid && overlaps(item.bits)).reduce(_ || _) ||
      snpInfo.map(item => item.valid && overlaps(item.bits)).reduce(_ || _) ||
      memInfo.map(item => item.valid && item.bits.reqID === candidate.reqID).reduce(_ || _)
  }

  // Since the stages within the MainPipe are non-blocking, when the sum of the requests being processed
  // in the buffer and the potential requests that might occupy the buffer in the MainPipe exceeds the 
  // total number of buffer entries, new requests need to be blocked from entering the MainPipe.
  val inflight_refill    = PopCount(refillInfo.map(e => e.valid))
  val inflight_snoop     = PopCount(snpInfo.map(e => e.valid))
  val inflight_response  = PopCount(respInfo.map(e => e.valid))
  val inflight_memAccess = PopCount(memInfo.map(e => e.valid))
  val potential_refill, potential_snoop = PopCount(Seq(pipeInfo.s2_valid, pipeInfo.s3_valid, pipeInfo.s4_valid))
  val potential_response, potential_memAccess = PopCount(pipeInfo.valids)

  val roomForRefill = (inflight_refill +& potential_refill) < mshrs.refill.U
  val roomForRequest = (inflight_response +& potential_response) < mshrs.response.U &&
    (inflight_snoop +& potential_snoop) < mshrs.snoop.U
  val roomForWrite = (inflight_memAccess +& potential_memAccess) < mshrs.memory.U

  val allocatedCAS = PopCount(respInfo.map(item => item.valid && Atomic.isCompare(item.bits.opcode)))
  val reservedCAS = PopCount((0 until 3).map(stage =>
    pipeInfo.valids(stage) && pipeInfo.lookups(stage) && Atomic.isCompare(pipeInfo.opcodes(stage))))
  val usedCAS = allocatedCAS +& reservedCAS
  assert(usedCAS <= casEntries.U, "Overcommitted CAS slots")

  io.candidates.zip(io.busEligible).foreach { case (candidate, eligible) =>
    val needsCAS = Atomic.isCompare(candidate.opcode)
    val resources = Atomic.isRequest(candidate.opcode) || (roomForRefill && roomForWrite)
    eligible := roomForRequest && resources && !independentConflict(candidate) && (!needsCAS || usedCAS < casEntries.U)
  }

  def eligibleWays(set: UInt): UInt = {
    val busy = respInfo.map { item =>
      Mux(item.valid && item.bits.wayValid && item.bits.set === set,
        UIntToOH(item.bits.way, cacheParams.ways), 0.U(cacheParams.ways.W))
    }.reduce(_ | _)
    val isolatedWays = io.faults.map { record =>
      val task = record.bits.task
      Mux(record.valid && task.wayValid && task.set === set, UIntToOH(task.way, cacheParams.ways), 0.U)
    }.reduce(_ | _)
    ~(busy | isolatedWays)
  }

  refillInfo.zip(io.refillEligible).foreach { case (item, eligible) =>
    val candidate = item.bits
    val atomicConflict = respInfo.map { owner =>
      owner.valid && Atomic.isRequest(owner.bits.opcode) && sameLine(owner.bits, candidate)
    }.reduce(_ || _)
    eligible := !isolated(candidate) && !pipeConflict(candidate) && !atomicConflict &&
      !busyWrite(candidate, refill = true) && roomForWrite && eligibleWays(candidate.set).orR
  }
  respInfo.zip(io.installEligible).foreach { case (item, eligible) =>
    val candidate = item.bits
    eligible := !pipeConflict(candidate) &&
      (candidate.wayValid || (roomForWrite && eligibleWays(candidate.set).orR))
  }

  val select = Module(new RRArbiter(new Task, 3))
  select.io.in(0) <> io.busTask_s1
  select.io.in(1) <> io.refillTask_s1
  select.io.in(2) <> io.installTask_s1
  select.io.out.ready := io.dirRead_s1.ready
  task_s1.valid := select.io.out.fire
  task_s1.bits := select.io.out.bits

  def addrConnect(lset: UInt, ltag: UInt, rset: UInt, rtag: UInt) = {
    assert(lset.getWidth + ltag.getWidth == rset.getWidth + rtag.getWidth)
    val addr = Cat(rtag, rset)
    lset := addr.tail(ltag.getWidth)
    ltag := addr.head(ltag.getWidth)
  }

  // Meta read request
  io.dirRead_s1.valid := task_s1.valid
  val rports = Seq(io.dirRead_s1.bits.self, io.dirRead_s1.bits.clients)
  rports.foreach { p =>
    addrConnect(p.set, p.tag, set_s1, tag_s1)
    p.replacerInfo.opcode := task_s1.bits.chiOpcode
    p.replacerInfo.refill := task_s1.bits.refillTask
  }

  io.dirRead_s1.bits.self.eligible := eligibleWays(set_s1)
  io.dirRead_s1.bits.clients.eligible := Fill(clientWays, true.B)
  io.dirRead_s1.bits.self.replacerInfo.refill := task_s1.bits.refillTask || task_s1.bits.amoInstall

  /* Stage 2 */
  task_s2.valid := RegNext(task_s1.valid, false.B)
  task_s2.bits := RegEnable(task_s1.bits, task_s1.valid)

  io.taskToPipe_s2 := task_s2

  io.refillBufRead_s2.valid := task_s2.valid && task_s2.bits.refillTask
  io.refillBufRead_s2.bits.id := task_s2.bits.bufID
  io.installRead_s2.valid := task_s2.valid && task_s2.bits.amoInstall
  io.installRead_s2.bits := task_s2.bits.owner

  /* Performance counters */
  val busTaskBlockAddr_s1 = Cat(io.busTask_s1.bits.tag, io.busTask_s1.bits.set)

  val busDemandReadFire_s1 = io.busTask_s1.fire && !io.busTask_s1.bits.refillTask &&
    isDemandReadOpcode(io.busTask_s1.bits.chiOpcode)
  val sameAddrStashRefill_s1 = Cat(refillInfo.map(e =>
    matchBusTaskBlockAddr(e.valid, e.bits.tag, e.bits.set, e.bits.opcode)(isStashOnceSharedOpcode)
  )).orR
  val sameAddrStashRefillPipe_s1 = Cat((0 until 5).map(i =>
    matchBusTaskBlockAddr(
      pipeInfo.valids(i) && pipeInfo.refillTasks(i),
      pipeInfo.tags(i),
      pipeInfo.sets(i),
      pipeInfo.opcodes(i)
    )(isStashOnceSharedOpcode)
  )).orR

  val l3PrefetchHitInRefill = busDemandReadFire_s1 && sameAddrStashRefill_s1
  val l3PrefetchHitInPipe = busDemandReadFire_s1 && !sameAddrStashRefill_s1 && sameAddrStashRefillPipe_s1
  val l3PrefetchHitInFlight = l3PrefetchHitInRefill || l3PrefetchHitInPipe

  val busStashOnceSharedFire_s1 = io.busTask_s1.fire && !io.busTask_s1.bits.refillTask &&
    io.busTask_s1.bits.chiOpcode === StashOnceShared
  val sameAddrDemandReadRefill_s1 = Cat(refillInfo.map(e =>
    matchBusTaskBlockAddr(e.valid, e.bits.tag, e.bits.set, e.bits.opcode)(isDemandReadOpcode)
  )).orR
  val sameAddrDemandReadResponse_s1 = Cat(respInfo.map(e =>
    matchBusTaskBlockAddr(e.valid, e.bits.tag, e.bits.set, e.bits.opcode)(isDemandReadOpcode)
  )).orR
  val sameAddrDemandReadPipe_s1 = Cat((0 until 5).map(i =>
    matchBusTaskBlockAddr(
      pipeInfo.valids(i),
      pipeInfo.tags(i),
      pipeInfo.sets(i),
      pipeInfo.opcodes(i)
    )(isDemandReadOpcode)
  )).orR

  val l3PrefetchLateInRefill = busStashOnceSharedFire_s1 && sameAddrDemandReadRefill_s1
  val l3PrefetchLateInResponse = busStashOnceSharedFire_s1 && !sameAddrDemandReadRefill_s1 &&
    sameAddrDemandReadResponse_s1
  val l3PrefetchLateInPipe = busStashOnceSharedFire_s1 && !sameAddrDemandReadRefill_s1 &&
    !sameAddrDemandReadResponse_s1 && sameAddrDemandReadPipe_s1
  val l3PrefetchLate = l3PrefetchLateInRefill || l3PrefetchLateInResponse || l3PrefetchLateInPipe

  // Used to analyze low-yield prefetch hits
  XSPerfAccumulate("l3prefetchHitInRefill", l3PrefetchHitInRefill)
  XSPerfAccumulate("l3prefetchHitInPipe", l3PrefetchHitInPipe)
  XSPerfAccumulate("l3prefetchHitInFlight", l3PrefetchHitInFlight)

  // Used to analyze scenarios where the stash arrives later than the corresponding demand
  XSPerfAccumulate("l3prefetchLateInRefill", l3PrefetchLateInRefill)
  XSPerfAccumulate("l3prefetchLateInResponse", l3PrefetchLateInResponse)
  XSPerfAccumulate("l3prefetchLateInPipe", l3PrefetchLateInPipe)
  XSPerfAccumulate("l3prefetchLate", l3PrefetchLate)
}
