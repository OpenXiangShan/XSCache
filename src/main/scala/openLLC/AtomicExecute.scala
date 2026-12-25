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
    val selected = buffer(issue.io.out.bits)
    val request = alu.io.in.bits
    val task = selected.task
    val operands = slots(selected.atomic.casIdx).data
    val width = Atomic.width(task.chiOpcode, task.size)
    request.owner := task.owner
    request.opcode := task.chiOpcode
    request.logBytes := width
    request.endian := task.endian
    request.old := Atomic.extract(selected.data.asUInt, task.off, width)
    request.operand := Mux(Atomic.isCompare(task.chiOpcode), operands(127, 0), selected.atomic.amoData)
    request.swap := operands(255, 128)
    alu.io.in.valid := issue.io.out.valid
    issue.io.out.ready := alu.io.in.ready
    when(alu.io.in.fire) {
      selected.atomic.phase := AtomicPhase.executing
    }

    val result = alu.io.out.bits
    val sink = buffer(result.owner.index)
    val sinkTask = sink.task
    val sinkWidth = Atomic.width(sinkTask.chiOpcode, sinkTask.size)
    alu.io.out.ready := true.B
    when(alu.io.out.fire) {
      assert(sink.isAtomic && sinkTask.owner.asUInt === result.owner.asUInt &&
        sink.atomic.phase === AtomicPhase.executing, "Stale atomic result")
      when(result.didWrite) {
        sink.data := Atomic.merge(sink.data.asUInt, result.next, sinkTask.off, sinkWidth).asTypeOf(new DSBlock)
        sinkTask.amoDirty := true.B
      }
      when(Atomic.isCompare(sinkTask.chiOpcode)) {
        val slot = slots(sink.atomic.casIdx)
        assert(slot.valid && slot.owner.asUInt === result.owner.asUInt)
        slot.data := result.old
      }.otherwise {
        sink.atomic.amoData := result.old(63, 0)
      }
      sink.atomic.phase := AtomicPhase.readyInstall
    }
  }

  def scheduleInstall(): Unit = {
    val installArb = Module(new RRArbiter(new Task, mshrs.response))
    buffer.zipWithIndex.foreach { case (entry, index) =>
      val port = installArb.io.in(index)
      port.valid := entry.isAtomic && entry.atomic.phase === AtomicPhase.readyInstall && io.installEligible(index)
      port.bits := entry.task
      port.bits.amoInstall := true.B
      when(port.fire) {
        entry.atomic.phase := AtomicPhase.installing
      }
    }
    io.install <> installArb.io.out

    def installing(owner: AtomicOwner, valid: Bool): ResponseEntry = {
      val entry = buffer(owner.index)
      when(valid) {
        assert(entry.isAtomic && entry.task.owner.asUInt === owner.asUInt &&
          entry.atomic.phase === AtomicPhase.installing, "Stale atomic install event")
      }
      entry
    }
    io.installData := installing(io.installRead.bits, io.installRead.valid).data
    val check = io.feedback.check
    val checked = installing(check.bits.owner, check.valid)
    when(check.valid) {
      when(check.bits.retry) {
        checked.atomic.phase := AtomicPhase.readyInstall
      }.otherwise {
        checked.task.wayValid := true.B
        checked.task.way := check.bits.way
      }
    }
    Seq(io.feedback.installed, io.feedback.evicted).foreach { done =>
      val entry = installing(done.bits, done.valid)
      when(done.valid) {
        assert(entry.task.wayValid)
        entry.atomic.phase := AtomicPhase.complete
      }
    }
  }
}
