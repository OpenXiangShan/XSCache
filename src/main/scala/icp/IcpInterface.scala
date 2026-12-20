package xscache.icp

import chisel3._
import chisel3.util._
import freechips.rocketchip.util.{BundleField, ControlKey}

object IcpPcTag {
  def apply(pc: UInt): UInt = {
    require(pc.getWidth == 64)
    val upper = (4 until 64 by 6).map(low => pc(math.min(low + 5, 63), low).pad(6)).reduce(_ ^ _)
    Cat(upper, pc(3, 0))
  }
}

class IcpOrigin extends Bundle {
  val pc = UInt(64.W)
  val pcValid = Bool()
  val offset = UInt(6.W)
  val lgSize = UInt(2.W)
  val sizeValid = Bool()
  val demand = Bool()
  val basic = Bool()
  val context = UInt(8.W)
  val transaction = UInt(8.W)
  val icp = Bool()
  val destination = UInt(2.W)
  val requestId = UInt(12.W)
  val virtualAddress = UInt(64.W)

  def stale(control: IcpCacheControl): Bool = icp && (!control.enable || control.flush ||
    context =/= control.context || transaction =/= control.transaction)

  def target: IcpFillTarget = {
    val result = Wire(new IcpFillTarget)
    result.valid := pcValid && (demand || basic)
    result.pcTag := IcpPcTag(pc)
    result.offset := offset
    result.lgSize := lgSize
    result.sizeValid := sizeValid
    result.demand := demand
    result
  }
}

case object IcpOriginKey extends ControlKey[IcpOrigin]("icp_origin")
case class IcpOriginField() extends BundleField[IcpOrigin](IcpOriginKey, Output(new IcpOrigin),
  value => value := 0.U.asTypeOf(value))

class IcpCacheControl extends Bundle {
  val enable = Bool()
  val context = UInt(8.W)
  val transaction = UInt(8.W)
  val flush = Bool()
  val timestamp = UInt(32.W)
}

class IcpCacheAccess extends Bundle {
  val pc = UInt(64.W)
  val level = Bool()
  val offset = UInt(6.W)
  val lgSize = UInt(2.W)
  val miss = Bool()
  val firstBasicHit = Bool()
  val context = UInt(8.W)
  val transaction = UInt(8.W)
  val timestamp = UInt(32.W)
}

object IcpCompletionEvent {
  val cancelled = 0.U(2.W)
  val present = 1.U(2.W)
  val filled = 2.U(2.W)
  val dropped = 3.U(2.W)
}

class IcpCompletion extends Bundle {
  val requestId = UInt(12.W)
  val context = UInt(8.W)
  val transaction = UInt(8.W)
  val event = UInt(2.W)
}

object IcpCompletion {
  def apply(origin: IcpOrigin, event: UInt): IcpCompletion = {
    val result = Wire(new IcpCompletion)
    result.requestId := origin.requestId
    result.context := origin.context
    result.transaction := origin.transaction
    result.event := event
    result
  }
}

/** The cache retains line data and returns only values selected by an accepted extraction. */
class IcpCachePort(accessPorts: Int, completionPorts: Int = 0) extends Bundle {
  val control = Input(new IcpCacheControl)
  val access = Output(Vec(accessPorts, Valid(new IcpCacheAccess)))
  val completed = Output(Vec(completionPorts, Valid(new IcpCompletion)))
  val descriptor = Decoupled(new IcpFillDescriptor)
  val extract = Flipped(Decoupled(new IcpExtract))
  val value = Decoupled(new IcpExtractedValue)
}
