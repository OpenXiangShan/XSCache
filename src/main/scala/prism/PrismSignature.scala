package xscache.prism

import chisel3._
import chisel3.util._
import xscache.coupledL2.utils.SRAMTemplate

class PrismSample extends Bundle {
  val block = UInt(42.W)
  val signature = UInt(14.W)
  val valid = Bool()
  val reused = Bool()
  val age = UInt(4.W)
}

class PrismSignatureCommand extends Bundle {
  val trigger = UInt(42.W)
  val pc = UInt(64.W)
}

/** Preview SHiP updates and commit them only after the metadata write is accepted. */
class PrismSignature extends Module {
  val io = IO(new Bundle {
    val prepare = Flipped(Decoupled(new PrismSignatureCommand))
    val rrpv = Decoupled(UInt(2.W))
    val commit = Flipped(Decoupled(Bool()))
    val initialized = Output(Bool())
  })

  val sampler = Seq.fill(12)(Module(new SRAMTemplate(new PrismSample, 256,
    singlePort = true, shouldReset = true)))
  val shct = Module(new SRAMTemplate(UInt(3.W), 16384, singlePort = true, shouldReset = true))
  val idle :: readSampler :: selectSampler :: readOld :: readCurrent :: reply :: commit :: Nil = Enum(7)
  val state = RegInit(idle)
  val initialized = RegInit(false.B)
  val anyCommitted = RegInit(false.B)
  val command = Reg(new PrismSignatureCommand)
  val currentSignature = Reg(UInt(14.W))
  val oldSignature = Reg(UInt(14.W))
  val updatedConfidence = Reg(UInt(3.W))
  val sampleHit = Reg(Bool())
  val sampleReused = Reg(Bool())
  val sampled = Reg(Bool())
  val row = Reg(Vec(12, new PrismSample))
  val suggestion = Reg(UInt(2.W))
  val matches = VecInit(row.map(entry => entry.valid && entry.block === command.trigger))
  val hit = matches.asUInt.orR
  val oldestAge = row.map(_.age).reduce((left, right) => Mux(left < right, left, right))
  val victim = PriorityEncoder(VecInit(row.map(_.age === oldestAge)))
  val selected = Mux(hit, PriorityEncoder(matches), victim)
  val ages = PrismAge.touch(row.map(_.age), selected)
  val confidence = shct.io.r.resp.data(0)
  val nextConfidence = Mux(sampleHit, Mux(confidence.orR, confidence - 1.U, 0.U),
    Mux(!sampleReused && confidence =/= 7.U, confidence + 1.U, confidence))
  val ready = shct.io.r.req.ready && sampler.map(_.io.r.req.ready).reduce(_ && _)

  when(ready) { initialized := true.B }
  io.initialized := initialized
  io.prepare.ready := state === idle && initialized && ready
  io.rrpv.valid := state === reply
  io.rrpv.bits := suggestion
  io.commit.ready := state === commit
  shct.io.r(false.B, currentSignature)
  shct.io.w(false.B, updatedConfidence, oldSignature, 1.U)
  for (way <- 0 until 12) {
    sampler(way).io.r(io.prepare.fire && io.prepare.bits.trigger(6, 0) === 0.U,
      io.prepare.bits.trigger(14, 7))
    sampler(way).io.w(false.B, row(way), command.trigger(14, 7), 1.U)
  }

  when(io.prepare.fire) {
    command := io.prepare.bits
    val signature = io.prepare.bits.pc(31, 0) % 16381.U
    currentSignature := signature
    sampled := io.prepare.bits.trigger(6, 0) === 0.U
    when(io.prepare.bits.trigger(6, 0) === 0.U) {
      state := readSampler
    }.otherwise {
      shct.io.r(true.B, signature)
      state := readCurrent
    }
  }
  when(state === readSampler) {
    row := VecInit(sampler.map(_.io.r.resp.data(0)))
    state := selectSampler
  }
  when(state === selectSampler) {
    oldSignature := row(selected).signature
    sampleHit := hit
    sampleReused := row(selected).reused
    shct.io.r(true.B, row(selected).signature)
    for (way <- 0 until 12) {
      when(anyCommitted) { row(way).age := ages(way) }
    }
    row(selected).valid := true.B
    row(selected).block := command.trigger
    row(selected).reused := hit
    when(!hit) { row(selected).signature := currentSignature }
    state := readOld
  }
  when(state === readOld) {
    updatedConfidence := nextConfidence
    when(oldSignature === currentSignature) {
      suggestion := Mux(nextConfidence === 7.U, 3.U, 2.U)
      state := reply
    }.otherwise {
      shct.io.r(true.B, currentSignature)
      state := readCurrent
    }
  }
  when(state === readCurrent) {
    suggestion := Mux(confidence === 7.U, 3.U, 2.U)
    state := reply
  }
  when(io.rrpv.fire) { state := commit }
  when(io.commit.fire) {
    when(io.commit.bits && sampled) {
      shct.io.w(true.B, updatedConfidence, oldSignature, 1.U)
      for (way <- 0 until 12) sampler(way).io.w(true.B, row(way), command.trigger(14, 7), 1.U)
      anyCommitted := true.B
    }
    state := idle
  }
}
