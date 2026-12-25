package xscache.coupledL2

import chisel3._
import chisel3.util._
import freechips.rocketchip.tilelink.{TLAtomics, TLMessages}
import org.chipsalliance.cde.config.Parameters

class AtomicFeedback(implicit p: Parameters) extends L2Bundle {
  val candidate = Valid(UInt(mshrBits.W))
  val candidateError = Bool()
  val internal = Valid(UInt(mshrBits.W))
  val reply = Valid(UInt(mshrBits.W))
  val sent = Valid(UInt(mshrBits.W))
}

object L2Atomic {
  def none = 0.U(4.W)
  def lr   = 1.U(4.W)
  def sc   = 2.U(4.W)
  def add  = 3.U(4.W)
  def and  = 4.U(4.W)
  def xor  = 5.U(4.W)
  def or   = 6.U(4.W)
  def max  = 7.U(4.W)
  def min  = 8.U(4.W)
  def maxu = 9.U(4.W)
  def minu = 10.U(4.W)
  def swap = 11.U(4.W)
  def cas  = 12.U(4.W)

  def decode(opcode: UInt, param: UInt, exclusive: Bool): UInt = {
    val arithmetic = MuxLookup(param, none)(Seq(
      TLAtomics.ADD  -> add,
      TLAtomics.MIN  -> min,
      TLAtomics.MAX  -> max,
      TLAtomics.MINU -> minu,
      TLAtomics.MAXU -> maxu
    ))
    val logical = MuxLookup(param, none)(Seq(
      TLAtomics.XOR  -> xor,
      TLAtomics.OR   -> or,
      TLAtomics.AND  -> and,
      TLAtomics.SWAP -> Mux(exclusive, cas, swap)
    ))
    MuxLookup(opcode, none)(Seq(
      TLMessages.ArithmeticData -> arithmetic,
      TLMessages.LogicalData    -> logical,
      TLMessages.Get            -> Mux(exclusive, lr, none),
      TLMessages.PutFullData    -> Mux(exclusive, sc, none)
    ))
  }
}

object AtomicAction {
  def idle       = 0.U(3.W)
  def read       = 1.U(3.W)
  def commit     = 2.U(3.W)
  def invalidate = 3.U(3.W)
  def send       = 5.U(3.W)
  def result     = 6.U(3.W)
}

class AtomicTask(amo: Boolean = true, exclusive: Boolean = true) extends Bundle {
  val kind = UInt(4.W)
  val action = UInt(3.W)
  val scSuccess = Bool()

  def isRead = amo.B && action === AtomicAction.read
  def isCommit = (amo || exclusive).B && action === AtomicAction.commit
  def isCleanup = amo.B && action === AtomicAction.invalidate
  def isSend = amo.B && action === AtomicAction.send
  def isResult = amo.B && action === AtomicAction.result
  def isInternal = isRead || isCleanup

  def valid = (amo || exclusive).B && kind =/= L2Atomic.none
  def isLR = exclusive.B && kind === L2Atomic.lr
  def isSC = exclusive.B && kind === L2Atomic.sc
  def isAmo = amo.B && kind >= L2Atomic.add
  def hasOperand = isAmo || isSC
}
