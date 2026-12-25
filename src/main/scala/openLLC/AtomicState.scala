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
  val received = Vec(numRNs, UInt(beatSize.W))
  val baseSource = UInt(numRNs.W)
  val dirtySource = UInt(numRNs.W)
  val dirtyMask = UInt(blockBytes.W)
  val validMask = UInt(blockBytes.W)
  val readIssued = Bool()
  val operandError = Bool()
  val lineError = Bool()
}

class AtomicFeedback(implicit p: Parameters) extends LLCBundle {
  val lookup = Valid(new Bundle {
    val owner = new AtomicOwner
    val data = new DSBlock
  })
  val check = Valid(new Bundle {
    val owner = new AtomicOwner
    val retry = Bool()
    val way = UInt(wayBits.W)
  })
  val installed = Valid(new AtomicOwner)
  val evicted = Valid(new AtomicOwner)
}

class CompareSlot(implicit p: Parameters) extends LLCBundle {
  val valid = Bool()
  val owner = new AtomicOwner
  val data = UInt(256.W)
}
