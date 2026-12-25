package xscache.openLLC

import chisel3._
import chisel3.util._

trait AtomicCollect { this: ResponseUnit =>
  def receiveOperand(): Unit = {
    val dat = snpData.bits
    val matches = buffer.map { entry =>
      entry.isAtomic && entry.task.reqID === dat.txnID && entry.task.srcID === dat.srcID &&
        entry.task.homeNID === dat.tgtID && entry.atomic.phase === AtomicPhase.collect &&
        entry.atomic.granted && !entry.atomic.operandValid
    }
    when(snpData.valid && dat.opcode === NonCopyBackWrData) {
      assert(PopCount(matches) === 1.U, "No unique DBID for atomic data")
      when(PopCount(matches) === 1.U) {
        val entry = buffer(OHToUInt(matches))
        val task = entry.task
        val lane = task.off(4, 0)
        val width = Atomic.width(task.chiOpcode, task.size)
        val operand = Atomic.extract(dat.data.data, lane, width)
        val layout = dat.be === Atomic.byteEn(lane, task.size) && dat.dataID === Cat(task.off(5), false.B) &&
          dat.ccID === task.off(5, 4)
        entry.atomic.operandValid := true.B
        entry.atomic.operandError := dat.corrupt || !layout
        when(Atomic.isCompare(task.chiOpcode)) {
          val slot = slots(entry.atomic.casIdx)
          assert(slot.valid && slot.owner.asUInt === task.owner.asUInt)
          val swap = Atomic.extract(dat.data.data, lane ^ UIntToOH(width, 5), width)
          slot.data := Cat(swap, operand)
        }.otherwise {
          entry.atomic.amoData := operand(63, 0)
        }
      }
    }
  }

  def collectLine(entry: ResponseEntry): Unit = {
    val task = entry.task
    val state = entry.atomic
    val active = entry.isAtomic && state.phase === AtomicPhase.collect
    val dat = snpData.bits
    val rsp = io.rnRxrsp.bits
    val fromData = UIntToOH(dat.srcID, numRNs)
    val fromRsp = UIntToOH(rsp.srcID, numRNs)
    val pending = task.snpVec.asUInt
    val snoop = active && snpData.valid && dat.txnID === task.reqID &&
      (dat.opcode === SnpRespData || dat.opcode === SnpRespDataPtl)
    val ack = active && io.rnRxrsp.valid && rsp.txnID === task.reqID && rsp.opcode === SnpResp
    val prior = Mux1H(fromData, state.received)
    val beat = UIntToOH(dat.dataID(1), beatSize)
    val received = prior | beat
    val passDirty = dat.resp(2)
    val dirtyConflict = state.dirtySource.orR && state.dirtySource =/= fromData
    val useClean = entry.is_miss && (!state.baseSource.orR || state.baseSource === fromData)
    val dataAccepted = snoop && dat.srcID < numRNs.U && (pending & fromData).orR &&
      !(prior & beat).orR && !dat.dataID(0) && dat.tgtID === task.homeNID
    val rspAccepted = ack && rsp.srcID < numRNs.U && (pending & fromRsp).orR &&
      !Mux1H(fromRsp, state.received).orR && rsp.tgtID === task.homeNID

    when(snoop) {
      assert(dataAccepted, "Unexpected atomic snoop beat")
      assert(!passDirty || !dirtyConflict, "Multiple dirty snoop owners")
      assert(dat.resp(1, 0) === 0.U && Mux(dat.opcode === SnpRespDataPtl, passDirty, dat.be.andR))
    }
    when(ack) {
      assert(rspAccepted && rsp.resp === 0.U, "Unexpected atomic SnpResp")
      assert(!snoop || dat.srcID =/= rsp.srcID, "Duplicate snoop completion")
    }
    when(dataAccepted) {
      state.received(OHToUInt(fromData)) := received
      when(passDirty) {
        state.dirtySource := fromData
        task.amoDirty := true.B
      }.elsewhen(useClean) {
        state.baseSource := fromData
      }
    }
    when(dataAccepted || rspAccepted) {
      val doneData = Mux(dataAccepted && received.andR, fromData, 0.U)
      val doneRsp = Mux(rspAccepted, fromRsp, 0.U)
      task.snpVec := VecInit((pending & ~(doneData | doneRsp)).asBools)
    }
    val local = io.feedback.lookup
    val localHit = active && local.valid && local.bits.owner.asUInt === task.owner.asUInt
    val memory = memData.bits
    val memoryMatch = active && memData.valid && memory.txnID === task.reqID
    val memoryHit = memoryMatch && state.readIssued && memory.opcode === CompData &&
      memory.tgtID === task.homeNID && memory.srcID === slaveNodeID &&
      !memory.dataID(0) && !entry.beatValids(memory.dataID(1))
    when(memoryMatch) {
      assert(memoryHit, "Unexpected atomic child response")
    }
    val bypassHit = active && state.readIssued && bypassData.head.valid &&
      bypassData.head.bits.txnID === task.reqID
    when(localHit) {
      assert(state.localPending && !entry.is_miss)
      state.localPending := false.B
    }
    when(memoryHit && memory.corrupt) { state.lineError := true.B }
    when(bypassHit) {
      assert(bypassData.map(_.valid).reduce(_ && _))
      task.amoDirty := true.B
    }
    val written = Wire(Vec(beatSize, UInt(beatBytes.W)))
    val reliable = Wire(Vec(beatSize, UInt(beatBytes.W)))
    val dirty = Wire(Vec(beatSize, UInt(beatBytes.W)))
    for (index <- 0 until beatSize) {
      val snoopBeat = dataAccepted && beat(index)
      val memoryBeat = memoryHit && memory.dataID(1) === index.U
      val hasBase = localHit || memoryBeat || bypassHit
      val base = Mux(localHit, local.bits.data.data(index).data,
        Mux(bypassHit, bypassData(index).bits.data.data, memory.data.data))
      val keep = state.dirtyMask((index + 1) * beatBytes - 1, index * beatBytes)
      val fromRN = Mux(snoopBeat && (passDirty || useClean), dat.be, 0.U)
      dirty(index) := Mux(passDirty, fromRN, 0.U)
      written(index) := (Fill(beatBytes, hasBase) | fromRN) & ~keep
      val badBase = Mux(memoryBeat && memory.corrupt, ~fromRN, 0.U)
      val badSnoop = Mux(dat.corrupt, fromRN, 0.U)
      reliable(index) := written(index) & ~(badBase | badSnoop)
      when(written(index).orR) {
        val select = FillInterleaved(8, fromRN)
        val mask = FillInterleaved(8, written(index))
        val data = (dat.data.data & select) | (base & ~select)
        val word = entry.data.data(index)
        word.data := (data & mask) | (word.data & ~mask)
      }
      when(memoryBeat || bypassHit) { entry.beatValids(index) := true.B }
    }
    when(dataAccepted || localHit || memoryHit || bypassHit) {
      state.validMask := (state.validMask & ~written.asUInt) | reliable.asUInt
      state.dirtyMask := state.dirtyMask | dirty.asUInt
    }
    when((dataAccepted && (dat.corrupt || (passDirty && dirtyConflict))) || (rspAccepted && rsp.respErr(1))) {
      state.lineError := true.B
    }
  }
}
