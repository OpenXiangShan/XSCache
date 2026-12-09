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

class RequestArb(implicit p: Parameters) extends LLCModule with HasClientInfo with HasCHIOpcodes {
  val io = IO(new Bundle() {
    /* receive incoming tasks from s1 */
    val busTask_s1 = Flipped(DecoupledIO(new Task()))
    val refillTask_s1 = Flipped(DecoupledIO(new Task()))
    val sinkTPMeta = Option.when(cacheParams.enableTPMeta)(Flipped(Decoupled(new LLCTPMetaRequest)))

    /* read local/client directory */
    val dirRead_s1 = DecoupledIO(new DirRead())

    /* send task to mainPipe */
    val taskToPipe_s2 = ValidIO(new Task())
    val tpMetaToPipe_s2 = Option.when(cacheParams.enableTPMeta)(Valid(new LLCTPMetaRequest))
    val tpMetaInPipe = Option.when(cacheParams.enableTPMeta)(Flipped(Vec(3, Valid(UInt(setBits.W)))))
    val tpMetaInstallSet = Option.when(cacheParams.shareTPMeta)(Flipped(Valid(UInt(setBits.W))))
    val tpMetaPotentialMemAccess = Option.when(cacheParams.shareTPMeta)(Input(UInt(log2Ceil(6).W)))
    val tpMetaRefillEvictionSpace = Option.when(cacheParams.shareTPMeta)(Input(Bool()))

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
  val reqID_s1 = task_s1.bits.reqID

  val isReadNotSharedDirty_s1 = !task_s1.bits.refillTask && task_s1.bits.chiOpcode === ReadNotSharedDirty
  val isReadUnique_s1 = !task_s1.bits.refillTask && task_s1.bits.chiOpcode === ReadUnique
  val isStashOnceShared_s1 = !task_s1.bits.refillTask && task_s1.bits.chiOpcode === StashOnceShared
  val isCleanInvalid_s1 = !task_s1.bits.refillTask && task_s1.bits.chiOpcode === CleanInvalid
  val isCleanShared_s1 = !task_s1.bits.refillTask && task_s1.bits.chiOpcode === CleanShared
  val isWriteCleanFull_s1 = !task_s1.bits.refillTask && task_s1.bits.chiOpcode === WriteCleanFull

  val isRead_s1  = isReadNotSharedDirty_s1 || isReadUnique_s1 || isStashOnceShared_s1
  val isClean_s1 = isCleanInvalid_s1 || isCleanShared_s1 || isWriteCleanFull_s1

  // To prevent data hazards caused by read-after-write conflicts in the directory,
  // blocking is required when the set of s1 is the same as that of s2 or s3
  val sameSet_s2 = pipeInfo.s2_valid && pipeInfo.s2_set(minSetBits - 1, 0) === set_s1(minSetBits - 1, 0)
  val sameSet_s3 = pipeInfo.s3_valid && pipeInfo.s3_set(minSetBits - 1, 0) === set_s1(minSetBits - 1, 0)
  // Snoop tasks caused by replacements may be issued at S4 stage,
  // so blocking is required when the set of S1 matches S4.
  val sameSet_s4  = pipeInfo.s4_valid && pipeInfo.s4_set(minSetBits - 1, 0) === set_s1(minSetBits - 1, 0)
  val sameAddr_s5 = pipeInfo.s5_valid && Cat(pipeInfo.s5_tag, pipeInfo.s5_set) === Cat(tag_s1, set_s1)
  val sameAddr_s6 = pipeInfo.s6_valid && Cat(pipeInfo.s6_tag, pipeInfo.s6_set) === Cat(tag_s1, set_s1)

  val sameReqID_s2 = pipeInfo.s2_valid && pipeInfo.s2_reqID === reqID_s1
  val sameReqID_s3 = pipeInfo.s3_valid && pipeInfo.s3_reqID === reqID_s1
  val sameReqID_s4 = pipeInfo.s4_valid && pipeInfo.s4_reqID === reqID_s1
  val sameReqID_s5 = pipeInfo.s5_valid && pipeInfo.s5_reqID === reqID_s1
  val sameReqID_s6 = pipeInfo.s6_valid && pipeInfo.s6_reqID === reqID_s1

  // Since the stages within the MainPipe are non-blocking, when the sum of the requests being processed
  // in the buffer and the potential requests that might occupy the buffer in the MainPipe exceeds the 
  // total number of buffer entries, new requests need to be blocked from entering the MainPipe.
  val inflight_refill    = PopCount(refillInfo.map(e => e.valid))
  val inflight_snoop     = PopCount(snpInfo.map(e => e.valid))
  val inflight_response  = PopCount(respInfo.map(e => e.valid))
  val inflight_memAccess = PopCount(memInfo.map(e => e.valid))
  val potential_refill, potential_snoop = PopCount(Seq(pipeInfo.s2_valid, pipeInfo.s3_valid, pipeInfo.s4_valid))
  val potential_response = PopCount(pipeInfo.valids)
  val potential_memAccess = potential_response +& io.tpMetaPotentialMemAccess.getOrElse(0.U)

  val blockByMainPipe = sameSet_s2 || sameSet_s3 || sameSet_s4 || sameAddr_s5 || sameAddr_s6 ||
    sameReqID_s2 || sameReqID_s3 || sameReqID_s4 || sameReqID_s5 || sameReqID_s6
  val blockByRefill = !task_s1.bits.refillTask && (
    Cat(refillInfo.map(e => e.valid && Cat(e.bits.tag, e.bits.set) === Cat(tag_s1, set_s1))).orR ||
    Cat(refillInfo.map(e => e.valid && e.bits.reqID === reqID_s1)).orR ||
    (inflight_refill +& potential_refill) >= mshrs.refill.U
  )
  val blockByResp = !task_s1.bits.refillTask && (
    Cat(respInfo.map(e => e.valid && Cat(e.bits.tag, e.bits.set) === Cat(tag_s1, set_s1))).orR ||
    Cat(respInfo.map(e => e.valid && e.bits.reqID === reqID_s1)).orR ||
    (inflight_response +& potential_response) >= mshrs.response.U
  )
  val blockBySnp = !task_s1.bits.refillTask && (
    Cat(snpInfo.map(e => e.valid && e.bits.reqID === reqID_s1)).orR ||
    (inflight_snoop +& potential_snoop) >= mshrs.snoop.U
  )
  val blockByMem = Cat(memInfo.map(e =>
    e.valid && Cat(e.bits.tag, e.bits.set) === Cat(tag_s1, set_s1) &&
      e.bits.opcode === WriteNoSnpFull &&
      (task_s1.bits.refillTask || isClean_s1 || !e.bits.w_datRsp && isRead_s1)
  )).orR ||
    Cat(memInfo.map(e => e.valid && e.bits.reqID === reqID_s1 && !task_s1.bits.refillTask)).orR ||
    (inflight_memAccess +& potential_memAccess) >= mshrs.memory.U

  private def metaSetBusy(set: UInt): Bool = io.tpMetaInPipe.map { entries =>
    entries.map(entry => entry.valid && entry.bits === set).reduce(_ || _)
  }.getOrElse(false.B)
  private val selectTPMeta_s1 = io.sinkTPMeta.map { request =>
    val set = request.bits.set
    val sameSet = (pipeInfo.s2_valid && pipeInfo.s2_set === set) ||
      (pipeInfo.s3_valid && pipeInfo.s3_set === set) || (pipeInfo.s4_valid && pipeInfo.s4_set === set)
    val canReplaceDirty = !request.bits.write || request.bits.releasedVictim.map(_.valid).getOrElse(false.B) ||
      (inflight_memAccess +& potential_memAccess) < mshrs.memory.U
    val refillCanEnter = io.refillTask_s1.valid && !io.tpMetaInstallSet.map(held =>
      held.valid && held.bits === io.refillTask_s1.bits.set
    ).getOrElse(false.B) && io.tpMetaRefillEvictionSpace.getOrElse(true.B)
    request.valid && !refillCanEnter && !sameSet && !metaSetBusy(set) &&
      (!cacheParams.shareTPMeta.B || canReplaceDirty)
  }.getOrElse(false.B)
  private val installSetHeld = io.tpMetaInstallSet.map(held =>
    held.valid && held.bits === set_s1).getOrElse(false.B)
  private val noticeBlocked = task_s1.bits.refillTask && !io.tpMetaRefillEvictionSpace.getOrElse(true.B)
  val blockEntrance = blockByMainPipe || blockByRefill || blockByResp || blockByMem ||
    metaSetBusy(set_s1) || installSetHeld || noticeBlocked

  task_s1.valid := io.dirRead_s1.ready && (io.busTask_s1.valid || io.refillTask_s1.valid) &&
    !blockEntrance && !selectTPMeta_s1
  task_s1.bits := Mux(io.refillTask_s1.valid, io.refillTask_s1.bits, io.busTask_s1.bits)

  io.busTask_s1.ready := io.dirRead_s1.ready && !io.refillTask_s1.valid && !blockEntrance && !selectTPMeta_s1
  io.refillTask_s1.ready := io.dirRead_s1.ready && !blockEntrance
  io.sinkTPMeta.foreach(_.ready := selectTPMeta_s1 && io.dirRead_s1.ready)

  def addrConnect(lset: UInt, ltag: UInt, rset: UInt, rtag: UInt) = {
    assert(lset.getWidth + ltag.getWidth == rset.getWidth + rtag.getWidth)
    val addr = Cat(rtag, rset)
    lset := addr.tail(ltag.getWidth)
    ltag := addr.head(ltag.getWidth)
  }

  // Meta read request
  io.dirRead_s1.valid := task_s1.valid || (selectTPMeta_s1 && io.dirRead_s1.ready)
  val dirSet_s1 = io.sinkTPMeta.map(request =>
    Mux(selectTPMeta_s1, request.bits.set, set_s1)).getOrElse(set_s1)
  val dirTag_s1 = Mux(selectTPMeta_s1, 0.U, tag_s1)
  val rports = Seq(io.dirRead_s1.bits.self, io.dirRead_s1.bits.clients)
  rports.foreach { p =>
    addrConnect(p.set, p.tag, dirSet_s1, dirTag_s1)
    p.replacerInfo.opcode := Mux(selectTPMeta_s1, 0.U, task_s1.bits.chiOpcode)
    p.replacerInfo.refill := !selectTPMeta_s1 && task_s1.bits.refillTask
  }
  io.sinkTPMeta.zip(io.tpMetaToPipe_s2).foreach { case (request, sideband) =>
    val owner = io.dirRead_s1.bits.self.tpMetaOwner.get
    owner.valid := selectTPMeta_s1
    owner.bits := request.bits.owner
    io.dirRead_s1.bits.self.tpMetaVictimWay.zip(request.bits.releasedVictim).foreach { case (way, victim) =>
      way.valid := selectTPMeta_s1 && victim.valid
      way.bits := victim.bits.way
    }
    sideband.valid := RegNext(request.fire, false.B)
    sideband.bits := RegEnable(request.bits, request.fire)
    when(request.fire) { assert(io.dirRead_s1.fire && !task_s1.valid) }
    XSPerfAccumulate("tp_meta_directory_grant", request.fire)
    XSPerfAccumulate("tp_meta_wait_directory", request.valid && !request.ready)
    XSPerfAccumulate("tp_meta_blocks_demand", request.fire && io.busTask_s1.valid && !blockEntrance)
  }

  /* Stage 2 */
  task_s2.valid := RegNext(task_s1.valid, false.B)
  task_s2.bits := RegEnable(task_s1.bits, task_s1.valid)

  io.taskToPipe_s2 := task_s2

  io.refillBufRead_s2.valid := task_s2.valid && task_s2.bits.refillTask
  io.refillBufRead_s2.bits.id := task_s2.bits.bufID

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
