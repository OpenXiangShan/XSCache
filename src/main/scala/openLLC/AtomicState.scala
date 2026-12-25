package xscache.openLLC

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters

object AtomicPhase extends ChiselEnum {
  val collect, executing, readyInstall, installing, complete, quarantine = Value
}

class AtomicState(implicit p: Parameters) extends LLCBundle {
  val phase = AtomicPhase()
  val granted = Bool()
  val operandValid = Bool()
  val amoData = UInt(64.W)
  val casIdx = UInt(casBits.W)
  val localPending = Bool()
}
