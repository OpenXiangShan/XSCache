package xscache.prism

import chisel3._
import chisel3.util._

object PrismPartitionPhase {
  val prepare = 0.U(2.W)
  val reclaim = 1.U(2.W)
  val publish = 2.U(2.W)
}

class PrismPartitionCommand extends Bundle {
  val sequence = UInt(64.W)
  val phase = UInt(2.W)
  val oldEpoch = UInt(8.W)
  val epoch = UInt(8.W)
  val allocation = new PrismAllocation
  val enable = Bool()
}

class PrismPartitionAck extends Bundle {
  val sequence = UInt(64.W)
  val phase = UInt(2.W)
  val epoch = UInt(8.W)
  val error = Bool()
}

class PrismPartition extends Module {
  val io = IO(new Bundle {
    val request = Flipped(Decoupled(new Bundle {
      val allocation = new PrismAllocation
      val enable = Bool()
    }))
    val command = Vec(4, Decoupled(new PrismPartitionCommand))
    val response = Flipped(Vec(4, Decoupled(new PrismPartitionAck)))
    val commit = Valid(new PrismPartitionCommand)
    val complete = Decoupled(Bool())
    val epoch = Output(UInt(8.W))
    val allocation = Output(new PrismAllocation)
    val enabled = Output(Bool())
    val busy = Output(Bool())
    val metadataIdle = Input(Bool())
  })
  val idle :: phase :: respond :: Nil = Enum(3)
  val state = RegInit(idle)
  val command = Reg(new PrismPartitionCommand)
  val initial = Wire(new PrismAllocation)
  initial.markovWays := 8.U
  initial.patWays := 0.U
  val allocation = RegInit(initial)
  val epoch = RegInit(0.U(8.W))
  val enabled = RegInit(true.B)
  val sent = RegInit(0.U(4.W))
  val received = RegInit(0.U(4.W))
  val error = RegInit(false.B)
  val sequence = RegInit(0.U(64.W))
  val sentNow = VecInit(io.command.map(_.fire)).asUInt
  val receivedNow = Wire(Vec(4, Bool()))

  io.request.ready := state === idle && (epoch =/= 255.U || io.metadataIdle)
  io.complete.valid := state === respond
  io.complete.bits := !error
  io.epoch := epoch
  io.allocation := allocation
  io.enabled := enabled
  io.busy := state =/= idle
  io.commit.valid := false.B
  io.commit.bits := command
  for (bank <- 0 until 4) {
    io.command(bank).valid := state === phase && !sent(bank)
    io.command(bank).bits := command
    io.response(bank).ready := true.B
    receivedNow(bank) := state === phase && io.response(bank).fire &&
      (sent(bank) || sentNow(bank)) && !received(bank) &&
      io.response(bank).bits.sequence === command.sequence &&
      io.response(bank).bits.phase === command.phase && io.response(bank).bits.epoch === command.epoch
    when(receivedNow(bank) && io.response(bank).bits.error) { error := true.B }
  }
  when(io.request.fire) {
    assert(io.request.bits.allocation.markovWays === 1.U || io.request.bits.allocation.markovWays === 8.U)
    assert(io.request.bits.allocation.patWays <= 2.U)
    command.phase := PrismPartitionPhase.prepare
    command.sequence := sequence + 1.U
    sequence := sequence + 1.U
    command.oldEpoch := epoch
    command.epoch := epoch + 1.U
    command.allocation := io.request.bits.allocation
    command.enable := io.request.bits.enable
    sent := 0.U
    received := 0.U
    error := false.B
    val unchanged = io.request.bits.allocation.asUInt === allocation.asUInt && io.request.bits.enable === enabled
    state := Mux(unchanged, respond, phase)
  }
  when(state === phase) {
    sent := sent | sentNow
    received := received | receivedNow.asUInt
    when((received | receivedNow.asUInt).andR) {
      val newError = error || VecInit(io.response.zip(receivedNow).map { case (port, fire) =>
        fire && port.bits.error
      }).asUInt.orR
      when(newError) {
        state := respond
      }.elsewhen(command.phase === PrismPartitionPhase.publish) {
        io.commit.valid := true.B
        allocation := command.allocation
        enabled := command.enable
        epoch := command.epoch
        state := respond
      }.otherwise {
        command.phase := command.phase + 1.U
        sent := 0.U
        received := 0.U
      }
    }
  }
  when(io.complete.fire) { state := idle }
}
