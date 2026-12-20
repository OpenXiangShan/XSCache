package xscache.icp

import chisel3._
import org.chipsalliance.cde.config.Parameters
import xscache.chi.HasCHIMsgParameters

/** Travels beside the actual CHI request through the same arbitration and buffering. */
class IcpLinkRecord(implicit val p: Parameters) extends Bundle with HasCHIMsgParameters {
  val origin = new IcpOrigin
  val address = UInt(ADDR_WIDTH.W)
  val transaction = UInt(TXNID_WIDTH.W)
  val source = UInt(SRCID_WIDTH.W)
}

object IcpChiFlit {
  def unpack[T <: Bundle](flit: UInt, prototype: T): T = {
    val decoded = Wire(prototype)
    var low = 0
    decoded.getElements.reverse.foreach { field =>
      val width = field.getWidth
      if (width > 0) {
        field := flit(low + width - 1, low).asTypeOf(field.cloneType)
        low += width
      }
    }
    decoded
  }
}
