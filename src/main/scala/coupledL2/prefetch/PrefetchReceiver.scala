/** *************************************************************************************
 * Copyright (c) 2020-2021 Institute of Computing Technology, Chinese Academy of Sciences
 * Copyright (c) 2020-2021 Peng Cheng Laboratory
 *
 * XiangShan is licensed under Mulan PSL v2.
 * You can use this software according to the terms and conditions of the Mulan PSL v2.
 * You may obtain a copy of Mulan PSL v2 at:
 * http://license.coscl.org.cn/MulanPSL2
 *
 * THIS SOFTWARE IS PROVIDED ON AN "AS IS" BASIS, WITHOUT WARRANTIES OF ANY KIND,
 * EITHER EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO NON-INFRINGEMENT,
 * MERCHANTABILITY OR FIT FOR A PARTICULAR PURPOSE.
 *
 * See the Mulan PSL v2 for more details.
 * *************************************************************************************
 */

package xscache.coupledL2.prefetch

import org.chipsalliance.cde.config.Parameters
import chisel3._
import chisel3.util._
import freechips.rocketchip.tilelink._
import xscache.coupledL2._
import utility._

// TODO: PrefetchReceiver is temporarily used since L1&L2 do not support Hint.
// TODO: Delete this after Hint is accomplished.

case class PrefetchReceiverParams(n: Int = 32) extends PrefetchParameters {
  override val hasPrefetchBit:  Boolean = true
  override val hasPrefetchSrc:  Boolean = true
  override val inflightEntries: Int = n
}

class PrefetchReceiver()(implicit p: Parameters) extends PrefetchModule {
  val io = IO(new Bundle {
    val enable = Input(Bool())
    val icpControl = Option.when(cacheParams.icp)(Input(new xscache.icp.IcpCacheControl))
    val icpCompleted = Option.when(cacheParams.icp)(Output(Valid(new xscache.icp.IcpCompletion)))
    val recv_addr = Flipped(ValidIO(new Bundle() {
      val icpOrigin = Option.when(cacheParams.icp)(new xscache.icp.IcpOrigin)
      val addr = UInt(64.W)
      val pfSource = UInt(MemReqSource.reqSourceBits.W)
    }))
    val req = DecoupledIO(new PrefetchReq)
   })

  // 0 / 1: whether to enable
  private val cstEnable = Constantin.createRecord("pfRcv_enable"+cacheParams.hartId.toString, initValue = 1)
  val enable = io.enable && cstEnable.orR

  val stale = io.icpControl.map(control => io.recv_addr.bits.icpOrigin.get.stale(control)).getOrElse(false.B)
  io.req.valid := enable && io.recv_addr.valid && !stale
  io.icpCompleted.foreach { completed =>
    import xscache.icp.{IcpCompletion, IcpCompletionEvent}
    val origin = io.recv_addr.bits.icpOrigin.get
    completed.valid := io.recv_addr.valid && origin.icp && (stale || !enable || !io.req.ready)
    completed.bits := IcpCompletion(origin, Mux(stale, IcpCompletionEvent.cancelled,
      IcpCompletionEvent.dropped))
  }
  if (cacheParams.icp) {
    XSPerfAccumulate("icp_cancel_receiver", io.recv_addr.valid && stale)
    XSPerfAccumulate("icp_receiver_disabled", io.recv_addr.valid &&
      io.recv_addr.bits.icpOrigin.get.icp && !stale && !enable)
  }
  io.req.bits.tag := parseFullAddress(io.recv_addr.bits.addr)._1
  io.req.bits.set := parseFullAddress(io.recv_addr.bits.addr)._2
  io.req.bits.vaddr.foreach(_ := 0.U)
  io.req.bits.needT := false.B
  io.req.bits.source := 0.U // TODO: ensure source 0 is dcache
  io.req.bits.pfSource := io.recv_addr.bits.pfSource
  io.req.bits.cdpPfDepth.foreach(_ := 0.U)
  io.req.bits.icpOrigin.foreach(_ := io.recv_addr.bits.icpOrigin.get)
  io.recv_addr.bits.icpOrigin.foreach { origin =>
    io.req.bits.vaddr.foreach { address =>
      when(origin.pcValid) {
        address := origin.virtualAddress
      }
    }
  }

}
