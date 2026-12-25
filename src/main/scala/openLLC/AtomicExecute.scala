package xscache.openLLC

import chisel3._
import chisel3.util._

trait AtomicExecute { this: ResponseUnit =>
  def issueAtomic(): Unit = {
    val issue = Module(new RRArbiter(UInt(respBits.W), mshrs.response))
    val alu = Module(new AtomicALU)
    buffer.zipWithIndex.foreach { case (entry, index) =>
      val state = entry.atomic
      val collected = entry.isAtomic && state.phase === AtomicPhase.collect && state.operandValid &&
        drained(entry) && state.validMask.andR
      issue.io.in(index).valid := collected && !state.operandError && !state.lineError
      issue.io.in(index).bits := index.U
      when(entry.isAtomic && state.phase === AtomicPhase.collect && state.operandValid && drained(entry) &&
        (state.lineError || (state.operandError && state.validMask.andR))) {
        entry.task.respErr := xscache.chi.RespErrEncodings.NDERR
        when(!state.lineError) {
          state.phase := AtomicPhase.readyInstall
        }.elsewhen(entry.task.amoDirty || entry.task.wayValid) {
          state.phase := AtomicPhase.quarantine
        }.otherwise {
          state.phase := AtomicPhase.complete
        }
      }
    }
  }
}
