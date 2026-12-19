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

package xscache.coupledL2

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import xscache.chi.{Decoupled2LCredit, DecoupledPortIO, HasCHIOpcodes, LCredit2Decoupled, LinkState, LinkStates, PortIO}
import xscache.prism.PrismLinkRecord

class LinkMonitor(implicit p: Parameters) extends L2Module with HasCHIOpcodes {
  val io = IO(new Bundle() {
    val in = Flipped(new DecoupledPortIO())
    val out = new PortIO
    val nodeID = Input(UInt(NODEID_WIDTH.W))
    val exitco = Option.when(cacheParams.enableL2Flush)(Input(Bool()))
    val prismIn = cacheParams.prism.map(_ => Input(new PrismLinkRecord))
    val prismOut = cacheParams.prism.map(_ => Output(Valid(new PrismLinkRecord)))
  })

  val txState = RegInit(LinkStates.STOP)
  val rxState = RegInit(LinkStates.STOP)

  Seq(txState, rxState).zip(MixedVecInit(Seq(io.out.tx, io.out.rx))).foreach { case (state, link) =>
    state := MuxLookup(Cat(link.linkactivereq, link.linkactiveack), LinkStates.STOP)(Seq(
      Cat(true.B, false.B) -> LinkStates.ACTIVATE,
      Cat(true.B, true.B) -> LinkStates.RUN,
      Cat(false.B, true.B) -> LinkStates.DEACTIVATE,
      Cat(false.B, false.B) -> LinkStates.STOP
    ))
  }

  val rxsnpDeact, rxrspDeact, rxdatDeact = Wire(Bool())
  val rxDeact = rxsnpDeact && rxrspDeact && rxdatDeact
  if (cacheParams.prism.nonEmpty) {
    val request = Module(new Decoupled2LCredit(new xscache.chi.CHIREQ, Some(8),
      cacheParams.enableCHIAsyncBridge.getOrElse(false), (new PrismLinkRecord).getWidth))
    request.io.in <> setSrcID(io.in.tx.req, io.nodeID)
    request.io.state := LinkState(txState)
    request.io.sidebandIn.get := io.prismIn.get.asUInt
    io.out.tx.req <> request.io.out
    io.prismOut.get.valid := RegNext(io.in.tx.req.fire, false.B)
    io.prismOut.get.bits := request.io.sidebandOut.get.asTypeOf(new PrismLinkRecord)
    when(io.prismOut.get.valid) {
      val flit = xscache.prism.PrismChiFlit.unpack(io.out.tx.req.flit, new xscache.chi.CHIREQ)
      assert(io.out.tx.req.flitv)
      assert(io.prismOut.get.bits.address === flit.addr)
      assert(io.prismOut.get.bits.transaction === flit.txnID)
      assert(io.prismOut.get.bits.source === flit.srcID)
    }
  } else {
    Decoupled2LCredit(setSrcID(io.in.tx.req, io.nodeID), io.out.tx.req, LinkState(txState), Some("txreq"), Some(8), enableOverCredit = cacheParams.enableCHIAsyncBridge.getOrElse(false))
  }
  Decoupled2LCredit(setSrcID(io.in.tx.rsp, io.nodeID), io.out.tx.rsp, LinkState(txState), Some("txrsp"), Some(8), enableOverCredit = cacheParams.enableCHIAsyncBridge.getOrElse(false))
  Decoupled2LCredit(setSrcID(io.in.tx.dat, io.nodeID), io.out.tx.dat, LinkState(txState), Some("txdat"), Some(8), enableOverCredit = cacheParams.enableCHIAsyncBridge.getOrElse(false))
  LCredit2Decoupled(io.out.rx.snp, io.in.rx.snp, LinkState(rxState), rxsnpDeact, Some("rxsnp"))
  LCredit2Decoupled(io.out.rx.rsp, io.in.rx.rsp, LinkState(rxState), rxrspDeact, Some("rxrsp"), 15, false)
  LCredit2Decoupled(io.out.rx.dat, io.in.rx.dat, LinkState(rxState), rxdatDeact, Some("rxdat"), 15, false)

  val exitco = io.exitco.getOrElse(false.B)
  val exitcoDone = !io.out.syscoreq && !io.out.syscoack && RegNext(true.B, init = false.B)

  io.out.tx.linkactivereq := RegNext(!exitcoDone, init = false.B)
  io.out.rx.linkactiveack := RegNext(RegNext(io.out.rx.linkactivereq) || !rxDeact, init = false.B)

  io.out.syscoreq := RegNext(!exitco, init = false.B)
  io.out.txsactive := RegNext(!exitcoDone, init = false.B)

  val retryAckCnt = RegInit(0.U(64.W))
  val pCrdGrantCnt = RegInit(0.U(64.W))
  val noAllowRetryCnt = RegInit(0.U(64.W))

  when(io.in.rx.rsp.fire && io.in.rx.rsp.bits.opcode === RetryAck) {
    retryAckCnt := retryAckCnt + 1.U
  }
  when(io.in.rx.rsp.fire && io.in.rx.rsp.bits.opcode === PCrdGrant) {
    pCrdGrantCnt := pCrdGrantCnt + 1.U
  }
  when(io.in.tx.req.fire && !io.in.tx.req.bits.allowRetry) {
    noAllowRetryCnt := noAllowRetryCnt + 1.U
  }

  dontTouch(io.out)
  dontTouch(retryAckCnt)
  dontTouch(pCrdGrantCnt)
  dontTouch(noAllowRetryCnt)

  def setSrcID[T <: Bundle](in: DecoupledIO[T], srcID: UInt = 0.U): DecoupledIO[T] = {
    val out = Wire(in.cloneType)
    out <> in
    out.bits.elements.filter(_._1 == "srcID").head._2 := srcID
    out
  }
}
