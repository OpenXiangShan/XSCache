package xscache.prism

import chisel3._
import chisel3.util._
import xscache.coupledL2.utils.SRAMTemplate

object PrismHash {
  def apply(value: UInt): UInt = value ^ (value >> 7) ^ (value >> 13) ^ (value >> 21)
}

object PrismFilterOp {
  val lookup = 0.U(2.W)
  val remember = 1.U(2.W)
  val invalidate = 2.U(2.W)
}

class PrismFilterCommand extends Bundle {
  val block = UInt(42.W)
  val target = UInt(42.W)
  val operation = UInt(2.W)
  val sequence = UInt(64.W)
}

class PrismFilterResult extends Bundle {
  val hit = Bool()
  val target = UInt(42.W)
  val sequence = UInt(64.W)
  val committed = Bool()
}

/** The small frontier cache has valid bits outside SRAM for immediate overflow invalidation. */
class PrismFilter extends Module {
  val io = IO(new Bundle {
    val command = Flipped(Decoupled(new PrismFilterCommand))
    val result = Decoupled(new PrismFilterResult)
    val clearThrough = Flipped(Valid(UInt(64.W)))
  })

  val data = Module(new SRAMTemplate(UInt(60.W), 32, 8, singlePort = true))
  val valid = RegInit(0.U.asTypeOf(Vec(32, UInt(8.W))))
  val fifo = RegInit(0.U.asTypeOf(Vec(32, UInt(3.W))))
  val haveCutoff = RegInit(false.B)
  val cutoff = Reg(UInt(64.W))
  val idle :: read :: modify :: respond :: Nil = Enum(4)
  val state = RegInit(idle)
  val command = Reg(new PrismFilterCommand)
  val row = Reg(Vec(8, UInt(60.W)))
  val response = Reg(new PrismFilterResult)
  val key = PrismHash(command.block)(17, 0)
  val set = key(4, 0)
  val validWays = Mux(io.clearThrough.valid, 0.U(8.W), valid(set))
  val matches = VecInit(row.zipWithIndex.map { case (entry, index) =>
    validWays(index) && entry(17, 0) === key
  })
  val hit = matches.asUInt.orR
  val index = Mux(hit, PriorityEncoder(matches),
    Mux(validWays.andR, fifo(set), PriorityEncoder(~validWays)))
  val newCutoff = !haveCutoff || (io.clearThrough.bits - cutoff).asSInt > 0.S
  val effectiveCutoff = Mux(io.clearThrough.valid && newCutoff, io.clearThrough.bits, cutoff)
  val permitted = !(haveCutoff || io.clearThrough.valid) ||
    (command.sequence - effectiveCutoff).asSInt > 0.S

  io.command.ready := state === idle && !io.clearThrough.valid
  io.result.valid := state === respond
  io.result.bits := response
  data.io.r(io.command.fire, PrismHash(io.command.bits.block)(4, 0))
  data.io.w(false.B, 0.U(60.W), set, 0.U(8.W))

  when(io.clearThrough.valid) {
    valid := 0.U.asTypeOf(valid)
    haveCutoff := true.B
    when(newCutoff) { cutoff := io.clearThrough.bits }
  }
  when(io.command.fire) {
    assert(io.command.bits.operation <= PrismFilterOp.invalidate)
    command := io.command.bits
    state := read
  }
  when(state === read) {
    row := data.io.r.resp.data
    state := modify
  }
  when(state === modify) {
    response.sequence := command.sequence
    response.hit := hit && permitted && !io.clearThrough.valid
    response.target := Mux(hit && permitted && !io.clearThrough.valid, row(index)(59, 18), 0.U)
    response.committed := permitted
    when(permitted && command.operation === PrismFilterOp.remember) {
      val wayMask = UIntToOH(index, 8)
      data.io.w(true.B, Cat(command.target, key), set, wayMask)
      valid(set) := validWays | wayMask
      when(!hit && validWays.andR) { fifo(set) := fifo(set) + 1.U }
    }
    when(permitted && command.operation === PrismFilterOp.invalidate) {
      valid(set) := Mux(io.clearThrough.valid, 0.U, valid(set) & ~matches.asUInt)
    }
    state := respond
  }
  when(io.result.fire) { state := idle }
}
