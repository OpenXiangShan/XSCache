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
import utility.{FastArbiter}
import xscache.chi._
import xscache.chi.CHICohStates._

class ResponseState(implicit p: Parameters) extends LLCBundle {
  val s_comp = Bool()
  val s_urgentRead = Bool()
  val w_datRsp = Bool()
  val w_snpRsp = Bool()
  val w_compack = Bool()
  val w_comp = Bool()
}

class ResponseRequest(withData: Boolean)(implicit p: Parameters) extends LLCBundle {
  val state = new ResponseState()
  val task  = new Task()
  val data  = if (withData) Some(new DSBlock()) else None
  val is_miss = Bool()
}

class ResponseEntry(implicit p: Parameters) extends TaskEntry {
  val state = new ResponseState()
  val atomic = new AtomicState
  val data = new DSBlock()
  def isAtomic: Bool = valid && task.amoLookup
  val beatValids = Vec(beatSize, Bool())
  val is_miss = Bool()
}

class ResponseInfo(implicit p: Parameters) extends BlockInfo {
  val wayValid = Bool()
  val way = UInt(wayBits.W)
  val w_snpRsp = Bool()
  val w_compdata = Bool()
  val w_compack = Bool()
  val is_miss = Bool()
}

class ResponseUnit(implicit p: Parameters) extends LLCModule with HasCHIOpcodes with AtomicCollect with AtomicExecute {
  val io = IO(new Bundle() {
    /* Comp(DBIDResp/Data) request from MainPipe */
    val fromMainPipe = new Bundle() {
      val alloc_s4 = Flipped(ValidIO(new ResponseRequest(withData = false)))
      val alloc_s6 = Flipped(ValidIO(new ResponseRequest(withData = true)))
    }

    val fault = Decoupled(new LineFault)
    val allocOwner = Output(new AtomicOwner)
    val feedback = Flipped(new AtomicFeedback)
    val install = Decoupled(new Task)
    val installEligible = Input(Vec(mshrs.response, Bool()))
    val installRead = Flipped(Valid(new AtomicOwner))
    val installData = Output(new DSBlock)

    /* response from downstream memory */
    val snRxdat = Flipped(ValidIO(new RespWithData()))
    val snRxrsp = Flipped(ValidIO(new Resp()))

    /* fake CompData response from MemUnit */
    val bypassData = Flipped(Vec(beatSize, ValidIO(new RespWithData())))

    /* snoop response data from upper-level cache */
    val rnRxdat = Flipped(ValidIO(new RespWithData()))
  
    /* CompAck/SnpResp from upstream RXRSP channel */
    val rnRxrsp = Flipped(ValidIO(new Resp()))

    /* generate responses sent to the Request Node. */
    val txrsp = DecoupledIO(new Task()) // Comp(DBIDResp)
    val txdat = DecoupledIO(new TaskWithData()) // CompData

    /* Response buffers info */
    val respInfo = Vec(mshrs.response, ValidIO(new ResponseInfo()))

    /* instruct MemUnit to immediately send a read request */
    val urgentRead = DecoupledIO(new Task())
  })

  val alloc_s6   = io.fromMainPipe.alloc_s6
  val alloc_s4   = io.fromMainPipe.alloc_s4
  val memData    = io.snRxdat
  val memResp    = io.snRxrsp
  val snpData    = io.rnRxdat
  val bypassData = io.bypassData
  val txrsp      = io.txrsp
  val txdat      = io.txdat
  val urgentRead = io.urgentRead

  /* Data Structure */
  val buffer = RegInit(VecInit(Seq.fill(mshrs.response)(0.U.asTypeOf(new ResponseEntry()))))
  val txrspArb = Module(new FastArbiter(new Task(), mshrs.response))
  val txdatArb = Module(new FastArbiter(new TaskWithData(), mshrs.response))

  /* Alloc */
  val freeVec_s6 = VecInit(buffer.map(!_.valid))
  val idOH_s6    = PriorityEncoderOH(freeVec_s6)
  val freeVec_s4 = 
    Mux(
      alloc_s6.valid,
      VecInit(freeVec_s6.zip(idOH_s6).map{ case (x, y) => x && ~y }).asUInt,
      freeVec_s6.asUInt
    )
  val idOH_s4      = PriorityEncoderOH(freeVec_s4)
  val insertIdx_s6 = OHToUInt(idOH_s6)
  val insertIdx_s4 = OHToUInt(idOH_s4)

  val full_s6  = !(Cat(freeVec_s6).orR)
  val full_s4  = !freeVec_s4.orR
  val canAlloc_s6 = alloc_s6.valid && !full_s6
  val canAlloc_s4 = alloc_s4.valid && !full_s4

  // Task_s6 can only be CompData
  val atomicAlloc = canAlloc_s4 && alloc_s4.bits.task.amoLookup
  val generations = RegInit(VecInit(Seq.fill(mshrs.response)(false.B)))
  io.allocOwner.index := insertIdx_s4
  io.allocOwner.generation := !generations(insertIdx_s4)

  when(canAlloc_s6) {
    val entry = buffer(insertIdx_s6)
    entry.valid := true.B
    entry.state := alloc_s6.bits.state
    entry.task := alloc_s6.bits.task
    entry.data := alloc_s6.bits.data.get
    entry.beatValids := VecInit(Seq.fill(beatSize)(true.B))
    entry.is_miss := alloc_s6.bits.is_miss
  }

  when(canAlloc_s4) {
    val entry = buffer(insertIdx_s4)
    entry.valid := true.B
    entry.state := alloc_s4.bits.state
    entry.task := alloc_s4.bits.task
    entry.beatValids := VecInit(Seq.fill(beatSize)(false.B))
    entry.is_miss := alloc_s4.bits.is_miss
    when(atomicAlloc) {
      generations(insertIdx_s4) := io.allocOwner.generation
      entry.task.owner := io.allocOwner
      entry.atomic := 0.U.asTypeOf(new AtomicState)
      entry.atomic.localPending := !alloc_s4.bits.is_miss
    }
  }

  assert(!(full_s6 && alloc_s6.valid || full_s4 && alloc_s4.valid) , "ResponseBuf overflow")

  val slots = RegInit(VecInit(Seq.fill(casEntries)(0.U.asTypeOf(new CompareSlot))))
  val freeSlots = VecInit(slots.map(slot => !slot.valid))
  val slotIdx = if (casEntries == 1) 0.U else PriorityEncoder(freeSlots)
  when(atomicAlloc && Atomic.isCompare(alloc_s4.bits.task.chiOpcode)) {
    assert(freeSlots.asUInt.orR, "Unreserved AtomicCompare")
    slots(slotIdx).valid := true.B
    slots(slotIdx).owner := io.allocOwner
    buffer(insertIdx_s4).atomic.casIdx := slotIdx
  }
  slots.zipWithIndex.foreach { case (slot, index) =>
    val entry = buffer(slot.owner.index)
    when(slot.valid) {
      assert(entry.isAtomic && Atomic.isCompare(entry.task.chiOpcode) &&
        entry.task.owner.asUInt === slot.owner.asUInt && entry.atomic.casIdx === index.U, "Stale CAS slot")
    }
  }

  buffer.foreach { entry =>
    when(entry.isAtomic && Atomic.isCompare(entry.task.chiOpcode)) {
      val slot = slots(entry.atomic.casIdx)
      assert(slot.valid && slot.owner.asUInt === entry.task.owner.asUInt, "CAS owner lost its slot")
    }
  }

  /* Update state */
  def regularMatch(entry: ResponseEntry, txnID: UInt): Bool =
    entry.valid && !entry.isAtomic && entry.task.reqID === txnID

  def handleMemResp(response: Valid[RespWithData], isBypass: Boolean): Unit = {
    when(response.valid) {
      val update_vec = buffer.map(e =>
        regularMatch(e, response.bits.txnID) && response.bits.opcode === CompData
      )
      assert(PopCount(update_vec) < 2.U, "Response task repeated")
      val canUpdate = Cat(update_vec).orR
      val update_id = PriorityEncoder(update_vec)
      when(canUpdate) {
        val entry = buffer(update_id)
        val beatId = response.bits.dataID >> log2Ceil(beatBytes / 16)
        entry.state.w_datRsp := { if (!isBypass) PopCount(entry.beatValids) === (beatSize - 1).U else true.B }
        entry.beatValids(beatId) := true.B
        entry.data.data(beatId) := response.bits.data
      }
    }
  }

  def handleMemResp(response: Valid[Resp]): Unit = {
    when(response.valid) {
      val update_vec = buffer.map(e =>
        regularMatch(e, response.bits.txnID) && (response.bits.opcode === CompDBIDResp ||
        response.bits.opcode === Comp)
      )
      assert(PopCount(update_vec) < 2.U, "Response task repeated")
      val canUpdate = Cat(update_vec).orR
      val update_id = PriorityEncoder(update_vec)
      when(canUpdate) {
        val entry = buffer(update_id)
        entry.state.w_comp := true.B
      }
    }
  }

  def handleSnpResp(snpRsp: Valid[Resp], snpData: Valid[RespWithData]): Unit = {
    when(snpData.valid) {
      val update_vec = buffer.map(e =>
        regularMatch(e, snpData.bits.txnID) && !e.task.replSnp && snpData.bits.opcode === SnpRespData
      )
      assert(PopCount(update_vec) < 2.U, "Response task repeated")
      val canUpdate = Cat(update_vec).orR
      val update_id = PriorityEncoder(update_vec)
      when(canUpdate) {
        val entry = buffer(update_id)
        val beatId = snpData.bits.dataID >> log2Ceil(beatBytes / 16)
        val newBeatValids = entry.beatValids.asUInt | UIntToOH(beatId)
        val src_idOH = UIntToOH(snpData.bits.srcID)(numRNs - 1, 0)
        val newSnpVec = VecInit((entry.task.snpVec.asUInt & ~src_idOH).asBools)
        val isReadUnique = entry.task.chiOpcode === ReadUnique
        val isCleanInvalid = entry.task.chiOpcode === CleanInvalid
        val isCleanShared = entry.task.chiOpcode === CleanShared
        entry.beatValids := VecInit(newBeatValids.asBools)
        entry.task.snpVec := newSnpVec
        entry.state.w_datRsp := newBeatValids.andR
        entry.state.w_snpRsp := !Cat(newSnpVec).orR
        entry.data.data(beatId) := snpData.bits.data
        when(snpData.bits.resp(2)) {
          when(isReadUnique) {
            entry.task.resp := setPD(entry.task.resp)
          }.elsewhen(isCleanInvalid || isCleanShared) {
            entry.state.w_comp := false.B
          }
        }
      }
    }

    when(snpRsp.valid) {
      val update_vec = buffer.map(e =>
        regularMatch(e, snpRsp.bits.txnID) && !e.state.w_snpRsp && snpRsp.bits.opcode === SnpResp
      )
      assert(PopCount(update_vec) < 2.U, "Response task repeated")
      val canUpdate = Cat(update_vec).orR
      val update_id = PriorityEncoder(update_vec)
      when(canUpdate) {
        val entry = buffer(update_id)
        val src_idOH = UIntToOH(snpRsp.bits.srcID)(numRNs - 1, 0)
        val newSnpVec = VecInit((entry.task.snpVec.asUInt & ~src_idOH).asBools)
        entry.task.snpVec := newSnpVec
        entry.state.w_snpRsp := !Cat(newSnpVec).orR
        entry.state.s_urgentRead := Cat(newSnpVec).orR || entry.beatValids.asUInt.orR || entry.state.w_datRsp
      }
    }

    when(snpData.valid && snpRsp.valid) {
      when(snpData.bits.opcode === SnpRespData && snpRsp.bits.opcode === SnpResp) {
        when(snpData.bits.txnID === snpRsp.bits.txnID) {
          val update_vec = buffer.map(e => regularMatch(e, snpRsp.bits.txnID) && !e.state.w_snpRsp)
          assert(PopCount(update_vec) < 2.U, "Response task repeated")
          val update_id = PriorityEncoder(update_vec)
          val entry = buffer(update_id)
          val canUpdate = Cat(update_vec).orR
          when(canUpdate) {
            val src_idOH_dat = UIntToOH(snpData.bits.srcID)(numRNs - 1, 0)
            val src_idOH_rsp = UIntToOH(snpRsp.bits.srcID)(numRNs - 1, 0)
            val newSnpVec = VecInit((entry.task.snpVec.asUInt & ~src_idOH_dat & ~src_idOH_rsp).asBools)
            entry.task.snpVec := newSnpVec
            entry.state.w_snpRsp := !Cat(newSnpVec).orR
          }
        }
      }
    }
  }

  def handleCompAck(ack: Valid[Resp]): Unit = {
    when(ack.valid) {
      val update_vec = buffer.map(e =>
        regularMatch(e, ack.bits.txnID) && e.state.w_datRsp && e.state.s_comp && !e.state.w_compack &&
        ack.bits.opcode === CompAck
      )
      assert(PopCount(update_vec) < 2.U, "Response task repeated")
      val canUpdate = Cat(update_vec).orR
      val update_id = PriorityEncoder(update_vec)
      when(canUpdate) {
        val entry = buffer(update_id)
        entry.state.w_compack := true.B
      }
    }
  }

  receiveOperand()
  buffer.foreach(collectLine)
  when(io.feedback.lookup.valid) {
    val owner = io.feedback.lookup.bits.owner
    val entry = buffer(owner.index)
    assert(entry.isAtomic && entry.task.owner.asUInt === owner.asUInt && entry.atomic.localPending)
  }
  handleMemResp(memData, isBypass = false)
  handleMemResp(memResp)
  handleSnpResp(io.rnRxrsp, snpData)
  handleCompAck(io.rnRxrsp)
  for (i <- 0 until beatSize) {
    handleMemResp(bypassData(i), isBypass = true)
  }

  /* Issue */
  val isRead = buffer.map(e => e.task.chiOpcode === ReadUnique || e.task.chiOpcode === ReadNotSharedDirty)
  val datBlocked = RegNext(txdat.valid && !txdat.ready, false.B)
  val datHeld = RegEnable(txdatArb.io.chosen, txdat.valid && !txdat.ready)
  txdatArb.io.in.zip(buffer).zipWithIndex.foreach { case ((in, e), index) =>
    val regular = e.state.w_datRsp && e.state.w_snpRsp && e.state.s_urgentRead && isRead(index)
    val returning = e.atomic.phase === AtomicPhase.complete && !Atomic.isStore(e.task.chiOpcode)
    in.valid := e.valid && !e.state.s_comp && (!datBlocked || datHeld === index.U) &&
      Mux(e.isAtomic, returning, regular)
    in.bits.task := e.task
    in.bits.data := e.data
  }
  txdatArb.io.out.ready := txdat.ready
  txdat.valid := txdatArb.io.out.valid
  txdat.bits := txdatArb.io.out.bits
  txdat.bits.task.chiOpcode := CompData
  val datEntry = buffer(txdatArb.io.chosen)
  when(datEntry.isAtomic) {
    val task = datEntry.task
    val oldValue = Mux(Atomic.isCompare(task.chiOpcode), slots(datEntry.atomic.casIdx).data(127, 0),
      datEntry.atomic.amoData)
    txdat.bits.task.srcID := task.homeNID
    txdat.bits.task.resp := I
    txdat.bits.task.narrow := true.B
    txdat.bits.task.size := Atomic.width(task.chiOpcode, task.size)
    txdat.bits.data := Atomic.place(Mux(task.respErr(1), 0.U, oldValue), task.off, blockBytes * 8).asTypeOf(new DSBlock)
  }
  when(txdat.fire) {
    val entry = buffer(txdatArb.io.chosen)
    entry.state.s_comp := true.B
  }

  val rspBlocked = RegNext(txrsp.valid && !txrsp.ready, false.B)
  val rspHeld = RegEnable(txrspArb.io.chosen, txrsp.valid && !txrsp.ready)
  txrspArb.io.in.zip(buffer).zipWithIndex.foreach { case ((in, e), index) =>
    val regular = e.state.w_datRsp && e.state.w_snpRsp && e.state.w_comp && e.state.s_urgentRead && !isRead(index)
    val grantOrStore = !e.atomic.granted ||
      (Atomic.isStore(e.task.chiOpcode) && e.atomic.phase === AtomicPhase.complete)
    in.valid := e.valid && !e.state.s_comp && (!rspBlocked || rspHeld === index.U) &&
      Mux(e.isAtomic, grantOrStore, regular)
    in.bits := e.task
  }
  txrspArb.io.out.ready := txrsp.ready
  txrsp.valid := txrspArb.io.out.valid
  txrsp.bits := txrspArb.io.out.bits
  txrsp.bits.chiOpcode := Mux(
    txrspArb.io.out.bits.chiOpcode === WriteBackFull || txrspArb.io.out.bits.chiOpcode === WriteCleanFull ||
    afterIssueEbOrElse(txrspArb.io.out.bits.chiOpcode === WriteEvictOrEvict, false.B) && buffer(txrspArb.io.chosen).is_miss,
    CompDBIDResp,
    Comp
  )
  val rspEntry = buffer(txrspArb.io.chosen)
  val granting = rspEntry.isAtomic && !rspEntry.atomic.granted
  when(rspEntry.isAtomic) {
    txrsp.bits.chiOpcode := Mux(granting, DBIDResp, Comp)
    txrsp.bits.srcID := rspEntry.task.homeNID
    txrsp.bits.resp := I
    txrsp.bits.respErr := Mux(granting, RespErrEncodings.OK, rspEntry.task.respErr)
  }
  when(txrsp.fire) {
    when(granting) {
      rspEntry.atomic.granted := true.B
    }.otherwise {
      rspEntry.state.s_comp := true.B
    }
  }

  // if none of the snoops return the required data,
  // then a ReadNoSnp needs to be sent to memory
  def drained(entry: ResponseEntry): Bool = !entry.atomic.localPending && !entry.task.snpVec.asUInt.orR &&
    (!entry.atomic.readIssued || entry.beatValids.asUInt.andR)

  if (cacheParams.enableAtomic) {
    issueAtomic()
    scheduleInstall()
  } else {
    io.install.valid := false.B
    io.install.bits := 0.U.asTypeOf(new Task)
    io.installData := 0.U.asTypeOf(new DSBlock)
  }

  val urgentArb = Module(new RRArbiter(UInt(respBits.W), mshrs.response))
  buffer.zipWithIndex.foreach { case (entry, index) =>
    val state = entry.atomic
    val needBase = state.phase === AtomicPhase.collect && drained(entry) && !state.readIssued &&
      !state.validMask.andR && !state.lineError
    urgentArb.io.in(index).valid := entry.valid && Mux(entry.isAtomic, needBase, !entry.state.s_urgentRead)
    urgentArb.io.in(index).bits := index.U
  }
  urgentArb.io.out.ready := urgentRead.ready
  val urgentIdx = urgentArb.io.out.bits
  val readUrgently = urgentArb.io.out.valid
  val urgentTask = Wire(new Task())
  when(urgentRead.fire) {
    val entry = buffer(urgentIdx)
    entry.state.s_urgentRead := true.B
    when(entry.isAtomic) {
      entry.atomic.readIssued := true.B
    }
  }
  urgentTask := buffer(urgentIdx).task
  urgentTask.chiOpcode := ReadNoSnp
  urgentTask.txnID := buffer(urgentIdx).task.reqID
  urgentTask.size := log2Ceil(blockBytes).U
  urgentTask.off := 0.U
  urgentTask.tgtID := slaveNodeID
  urgentTask.allowRetry := true.B
  urgentTask.pCrdType := 0.U
  urgentTask.order := OrderEncodings.None
  urgentTask.memAttr := MemAttr()
  urgentTask.snpAttr := false.B
  urgentTask.expCompAck := false.B

  urgentRead.valid := readUrgently
  urgentRead.bits := urgentTask

  val damaged = VecInit(buffer.map(entry => entry.isAtomic && entry.atomic.phase === AtomicPhase.quarantine))
  val damagedEntry = buffer(PriorityEncoder(damaged))
  io.fault.valid := damaged.asUInt.orR
  io.fault.bits.task := damagedEntry.task
  io.fault.bits.data := damagedEntry.data
  io.fault.bits.validBytes := damagedEntry.atomic.validMask
  io.fault.bits.dirtyBytes := Mux(damagedEntry.atomic.dirtySource.orR, damagedEntry.atomic.dirtyMask,
    Fill(blockBytes, damagedEntry.task.amoDirty))
  io.fault.bits.writeback := false.B
  when(io.fault.fire) {
    damagedEntry.atomic.phase := AtomicPhase.complete
  }

  /* Dealloc */
  val will_free_vec = buffer.map { entry =>
    val state = entry.state
    val regular = state.w_datRsp && state.w_compack && state.w_snpRsp && state.w_comp && state.s_urgentRead
    entry.valid && state.s_comp && Mux(entry.isAtomic, entry.atomic.phase === AtomicPhase.complete, regular)
  }
  buffer.zip(will_free_vec).foreach { case (e, v) =>
    when(v) {
      when(e.isAtomic && Atomic.isCompare(e.task.chiOpcode)) {
        val slot = slots(e.atomic.casIdx)
        assert(slot.valid && slot.owner.asUInt === e.task.owner.asUInt)
        slot.valid := false.B
      }
      e.valid := false.B
      e.state.w_datRsp := false.B
    }
  }

  /* block info */
  io.respInfo.zipWithIndex.foreach { case (m, i) =>
    val will_free = will_free_vec(i)
    m.valid := buffer(i).valid && !will_free
    m.bits.tag := buffer(i).task.tag
    m.bits.set := buffer(i).task.set
    m.bits.opcode := buffer(i).task.chiOpcode
    m.bits.reqID := buffer(i).task.reqID
    m.bits.w_compdata := buffer(i).state.w_datRsp
    m.bits.w_snpRsp := buffer(i).state.w_snpRsp
    m.bits.w_compack := buffer(i).state.w_compack || io.rnRxrsp.valid && io.rnRxrsp.bits.opcode === CompAck &&
      io.rnRxrsp.bits.txnID === buffer(i).task.reqID
    m.bits.is_miss := buffer(i).is_miss
    m.bits.wayValid := buffer(i).isAtomic && buffer(i).task.wayValid
    m.bits.way := buffer(i).task.way
  }

  /* Performance Counter */
  if (cacheParams.enableAtomic) {
    utility.XSPerfAccumulate("l3AtomicFill", urgentRead.fire && buffer(urgentIdx).isAtomic)
    utility.XSPerfAccumulate("l3AtomicInstallRetry", io.feedback.check.valid && io.feedback.check.bits.retry)
    utility.XSPerfAccumulate("l3AtomicCASFullCycles", !freeSlots.asUInt.orR)
    utility.XSPerfAccumulate("l3AtomicDataStallCycles", txdat.valid && datEntry.isAtomic && !txdat.ready)
    utility.XSPerfAccumulate("l3AtomicCompData", txdat.fire && datEntry.isAtomic)
    utility.XSPerfAccumulate("l3AtomicStoreComp", txrsp.fire && rspEntry.isAtomic && !granting)
  }
  if(cacheParams.enablePerf) {
    val bufferTimer = RegInit(VecInit(Seq.fill(mshrs.response)(0.U(16.W))))
    buffer.zip(bufferTimer).zipWithIndex.map { case ((e, t), i) =>
        when(e.valid) { t := t + 1.U }
        when(RegNext(e.valid, false.B) && !e.valid) { t := 0.U }
        assert(t < timeoutThreshold.U, "ResponseBuf Leak(id: %d)", i.U)
    }
  }

}
