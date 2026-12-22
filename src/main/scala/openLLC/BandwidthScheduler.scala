package xscache.openLLC

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters

object BandwidthRoundRobin {
  def pick(requests: UInt, start: UInt): UInt = {
    val upper = requests & (Fill(requests.getWidth, true.B) << start)(requests.getWidth - 1, 0)
    PriorityEncoderOH(Mux(upper.orR, upper, requests))
  }

  def next(index: UInt, size: Int): UInt = Mux(index === (size - 1).U, 0.U, index + 1.U)
}
