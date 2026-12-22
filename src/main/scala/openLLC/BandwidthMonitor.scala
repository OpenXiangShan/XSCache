package xscache.openLLC

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import xscache.chi._

class BandwidthOrigin(implicit p: Parameters) extends LLCBundle {
  val txnID = UInt(TXNID_WIDTH.W)
  val ssqosid = UInt(10.W)
}
