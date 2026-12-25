package xscache.openLLC

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import xscache.chi.HasCHIOpcodes

class AtomicInput(implicit p: Parameters) extends LLCBundle {
  val owner = new AtomicOwner
  val opcode = UInt(OPCODE_WIDTH.W)
  val logBytes = UInt(SIZE_WIDTH.W)
  val endian = Bool()
  val oldValue = UInt(128.W)
  val operand = UInt(128.W)
  val swap = UInt(128.W)

  def old: UInt = oldValue
}

class AtomicResult(implicit p: Parameters) extends LLCBundle {
  val owner = new AtomicOwner
  val oldValue = UInt(128.W)
  val next = UInt(128.W)
  val didWrite = Bool()

  def old: UInt = oldValue
}

object AtomicArithmetic {
  def apply(req: AtomicInput): UInt = {
    val mask = Atomic.valueMask(req.logBytes)(63, 0)
    def convert(value: UInt): UInt = {
      val reversed = VecInit(Seq(1, 2, 4, 8).map { bytes =>
        Cat((0 until bytes).map(index => value(8 * index + 7, 8 * index))).pad(64)
      })
      Mux(req.endian, reversed(req.logBytes(1, 0)), value(63, 0)) & mask
    }
    val oldValue = convert(req.oldValue)
    val operand = convert(req.operand)
    val signBit = mask ^ (mask >> 1)
    val signedLess = (oldValue ^ signBit) < (operand ^ signBit)
    val unsignedLess = oldValue < operand
    val result = VecInit(Seq(
      oldValue + operand, oldValue & ~operand, oldValue ^ operand, oldValue | operand,
      Mux(signedLess, operand, oldValue), Mux(signedLess, oldValue, operand),
      Mux(unsignedLess, operand, oldValue), Mux(unsignedLess, oldValue, operand)
    ))(req.opcode(2, 0))
    convert(result)
  }
}

class AtomicALU(implicit p: Parameters) extends LLCModule with HasCHIOpcodes {
  val io = IO(new Bundle {
    val in = Flipped(Decoupled(new AtomicInput))
    val out = Decoupled(new AtomicResult)
  })

  val req = io.in.bits
  val result = Reg(new AtomicResult)
  val valid = RegInit(false.B)
  io.in.ready := !valid || io.out.ready
  io.out.valid := valid
  io.out.bits := result

  when(io.in.ready) {
    valid := io.in.valid
  }
  when(io.in.fire) {
    val mask = Atomic.valueMask(req.logBytes)
    val compare = req.opcode === AtomicCompare
    val equal = ((req.oldValue ^ req.operand) & mask) === 0.U
    val updated = Mux(compare, Mux(equal, req.swap, req.oldValue),
      Mux(req.opcode === AtomicSwap, req.operand, AtomicArithmetic(req)))
    result.owner := req.owner
    result.oldValue := req.oldValue & mask
    result.next := updated & mask
    result.didWrite := !compare || equal
  }
}
