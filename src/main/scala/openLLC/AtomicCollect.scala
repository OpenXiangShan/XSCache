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
}
