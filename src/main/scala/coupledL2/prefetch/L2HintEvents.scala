package xscache.coupledL2.prefetch

import chisel3._
import utility.MemReqSource

/** A qualified pulse per source. Keep directory and request source encodings
  * distinct, particularly for the older L2-local temporal prefetcher.
  */
class L2HintEvent extends Bundle {
  val scan = Bool()
  val tpl2 = Bool()
}

object L2HintEvent {
  def tracked(src: UInt): Bool = src === PfSource.LLDPScan.id.U || src === PfSource.TPL2.id.U

  def resident(valid: Bool, src: UInt): L2HintEvent = {
    val event = Wire(new L2HintEvent)
    event.scan := valid && src === PfSource.LLDPScan.id.U
    event.tpl2 := valid && src === PfSource.TPL2.id.U
    event
  }

  def request(valid: Bool, src: UInt): L2HintEvent = {
    val event = Wire(new L2HintEvent)
    event.scan := valid && src === MemReqSource.Prefetch2L2LLDPScan.id.U
    event.tpl2 := valid && src === MemReqSource.Prefetch2L2TPL2.id.U
    event
  }
}

class L2HintPipeEvents extends Bundle {
  val timely = new L2HintEvent
  val unused = new L2HintEvent
  val duplicate = new L2HintEvent
}

class L2HintSliceEvents extends Bundle {
  val pipe = new L2HintPipeEvents
  // An earlier request can hit the directory in the same cycle as a new
  // duplicate is discarded by RequestBuffer, even within one slice.
  val bufferDuplicate = new L2HintEvent
}
