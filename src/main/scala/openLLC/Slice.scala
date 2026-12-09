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

package xscache.openLLC

import chisel3._
import chisel3.util._
import freechips.rocketchip.amba.axi4._
import freechips.rocketchip.diplomacy._
import org.chipsalliance.cde.config.Parameters
import utility.XSPerfAccumulate
import xscache.chi._

class Slice()(implicit p: Parameters) extends LLCModule {
  val io = IO(new Bundle() {
    val in = Flipped(new DecoupledPortIO)
    val out = new DecoupledNoSnpPortIO
    val snpMask = Output(Vec(numRNs, Bool()))
    val msStatus = topDownOpt.map(_ => Vec(mshrs.response, ValidIO(new ResponseInfo())))
    val l3Miss = Output(Bool())
    val tpMeta = Option.when(cacheParams.enableTPMeta)(new LLCTPMetaPort)
  })

  val txUp = io.in.rx
  val rxUp = io.in.tx
  val txDown = io.out.tx
  val rxDown = io.out.rx

  /* UpStream CHI-related modules */
  val txrspUp = Module(new TXRSP())
  val txdatUp = Module(new TXDAT())
  val txsnpUp = Module(new TXSNP())

  val rxreqUp = Module(new RXREQ())
  val rxrspUp = Module(new RXRSP())
  val rxdatUp = Module(new RXDAT())

  /* DownStream CHI-related modules */
  val txreqDown = Module(new TXREQ())
  val txdatDown = Module(new TXDAT())

  val rxrspDown = Module(new RXRSP())
  val rxdatDown = Module(new RXDAT())

  /* Data path and control path */
  val directory = Module(new Directory())
  val dataStorage = Module(new DataStorage())

  val reqBuf = Module(new RequestBuffer())
  val reqArb = Module(new RequestArb())
  val mainPipe = Module(new MainPipe())
  val refillUnit = Module(new RefillUnit())
  val memUnit = Module(new MemUnit())
  val responseUnit = Module(new ResponseUnit())
  val snpUnit = Module(new SnoopUnit())
  
  /* Connect upwards channels */
  rxreqUp.io.req <> rxUp.req
  rxrspUp.io.in <> rxUp.rsp
  rxdatUp.io.in <> rxUp.dat
  txUp.dat <> txdatUp.io.dat
  txUp.rsp <> txrspUp.io.rsp
  txUp.snp <> txsnpUp.io.snp

  /* Connect downwards channels */
  txDown.req <> txreqDown.io.req
  txDown.dat <> txdatDown.io.dat
  rxrspDown.io.in <> rxDown.rsp
  rxdatDown.io.in <> rxDown.dat

  txsnpUp.io.task <> snpUnit.io.out
  txrspUp.io.task <> responseUnit.io.txrsp
  txdatUp.io.task <> responseUnit.io.txdat
  txreqDown.io.task <> memUnit.io.txreq
  txdatDown.io.task <> memUnit.io.txdat
  txreqDown.io.task <> memUnit.io.txreq

  reqBuf.io.in <> rxreqUp.io.task

  reqArb.io.busTask_s1 <> reqBuf.io.out
  reqArb.io.refillTask_s1 <> refillUnit.io.task
  reqArb.io.pipeInfo <> mainPipe.io.pipeInfo
  reqArb.io.refillInfo <> refillUnit.io.refillInfo
  reqArb.io.respInfo <> responseUnit.io.respInfo
  reqArb.io.snpInfo <> snpUnit.io.snpInfo
  reqArb.io.memInfo <> memUnit.io.memInfo
  io.tpMeta.foreach { port =>
    val busy = RegInit(false.B)
    val request = reqArb.io.sinkTPMeta.get
    request.valid := port.request.valid && !busy
    request.bits := port.request.bits
    port.request.ready := request.ready && !busy
    reqArb.io.tpMetaInPipe.get := mainPipe.io.tpMetaInPipe.get
    mainPipe.io.tpMetaFromArb_s2.get := reqArb.io.tpMetaToPipe_s2.get
    port.result <> mainPipe.io.tpMetaResult.get
    when(request.fire) { busy := true.B }
    when(port.result.fire) { busy := false.B }

    port.refillEviction.foreach { notice =>
      val accepted = RegEnable(port.request.bits, port.request.fire)
      val victim = mainPipe.io.tpMetaVictim.get
      val releasedVictim = RegEnable(victim.bits, victim.valid)
      val retry = RegInit(false.B)
      when(memUnit.io.tpMetaWritebackDone.get) {
        assert(busy && accepted.write && !retry)
        retry := true.B
      }
      when(request.fire && retry) { retry := false.B }
      when(retry) {
        request.bits := accepted
        request.bits.releasedVictim.get.valid := true.B
        request.bits.releasedVictim.get.bits := releasedVictim
      }
      val hold = reqArb.io.tpMetaInstallSet.get
      hold.valid := busy && accepted.write
      hold.bits := accepted.set
      reqArb.io.tpMetaPotentialMemAccess.get := mainPipe.io.tpMetaPotentialMemAccess.get

      val pending = Module(new Queue(chiselTypeOf(notice.bits), tpMetaRefillNoticeDepth))
      val refill_s2 = RegNext(reqArb.io.refillTask_s1.fire, false.B)
      val refill_s3 = RegNext(refill_s2, false.B)
      val occupied = pending.io.count +& refill_s2 +& refill_s3
      reqArb.io.tpMetaRefillEvictionSpace.get := occupied < tpMetaRefillNoticeDepth.U
      pending.io.enq.valid := mainPipe.io.tpMetaRefillEviction.get.valid
      pending.io.enq.bits := mainPipe.io.tpMetaRefillEviction.get.bits
      when(pending.io.enq.valid) { assert(pending.io.enq.ready && refill_s3) }
      notice <> pending.io.deq

      // An install can reuse a reset hart's slot and generation. Deliver any
      // older refill notice for its set before letting the install enter.
      val (enqueueIndex, _) = Counter(pending.io.enq.fire, tpMetaRefillNoticeDepth)
      val (dequeueIndex, _) = Counter(notice.fire, tpMetaRefillNoticeDepth)
      val pendingSets = Reg(Vec(tpMetaRefillNoticeDepth, UInt(setBits.W)))
      val pendingValid = RegInit(VecInit.fill(tpMetaRefillNoticeDepth)(false.B))
      when(notice.fire) { pendingValid(dequeueIndex) := false.B }
      when(pending.io.enq.fire) {
        pendingSets(enqueueIndex) := pending.io.enq.bits.location
        pendingValid(enqueueIndex) := true.B
      }
      val sameSetNotice = pendingSets.zip(pendingValid).map { case (set, valid) =>
        valid && set === port.request.bits.set
      }.reduce(_ || _)
      val waitForNotice = port.request.bits.write && sameSetNotice
      request.valid := retry || (port.request.valid && !busy && !waitForNotice)
      port.request.ready := request.ready && !busy && !waitForNotice
      XSPerfAccumulate("tp_meta_install_wait_refill_notice", port.request.valid && !busy && waitForNotice)
    }
  }

  mainPipe.io.taskFromArb_s2 <> reqArb.io.taskToPipe_s2
  mainPipe.io.dirResp_s3 <> directory.io.resp.bits
  mainPipe.io.refillBufResp_s4 := RegEnable(
    refillUnit.io.data,
    0.U.asTypeOf(new DSBlock()),
    RegNext(refillUnit.io.read.valid, false.B)
  )
  mainPipe.io.rdataFromDS_s6 <> dataStorage.io.rdata

  directory.io.read <> reqArb.io.dirRead_s1
  directory.io.write <> mainPipe.io.dirWReq_s3

  dataStorage.io.read <> mainPipe.io.toDS_s4.read
  dataStorage.io.write <> mainPipe.io.toDS_s4.write
  dataStorage.io.wdata <> mainPipe.io.toDS_s4.wdata

  refillUnit.io.read <> reqArb.io.refillBufRead_s2
  refillUnit.io.respData <> rxdatUp.io.out
  refillUnit.io.snRespData <> rxdatDown.io.out
  refillUnit.io.bypassData <> memUnit.io.bypassData
  refillUnit.io.resp <> rxrspUp.io.out
  refillUnit.io.alloc <> mainPipe.io.refillReq_s4

  memUnit.io.fromMainPipe <> mainPipe.io.toMemUnit
  memUnit.io.urgentRead <> responseUnit.io.urgentRead
  memUnit.io.rnRxdat <> rxdatUp.io.out
  memUnit.io.rnRxrsp <> rxrspUp.io.out
  memUnit.io.snRxrsp <> rxrspDown.io.out
  memUnit.io.respInfo <> responseUnit.io.respInfo

  responseUnit.io.fromMainPipe <> mainPipe.io.toResponseUnit
  responseUnit.io.bypassData <> memUnit.io.bypassData
  responseUnit.io.rnRxdat <> rxdatUp.io.out
  responseUnit.io.rnRxrsp <> rxrspUp.io.out
  responseUnit.io.snRxdat <> rxdatDown.io.out
  responseUnit.io.snRxrsp <> rxrspDown.io.out

  snpUnit.io.in <> mainPipe.io.snoopTask_s4
  snpUnit.io.respInfo <> responseUnit.io.respInfo
  snpUnit.io.ack <> rxrspUp.io.out

  io.snpMask := txsnpUp.io.snpMask

  topDownOpt.foreach {_ =>
    io.msStatus.get.zip(responseUnit.io.respInfo).foreach {
      case (sink, src) =>
        sink := src
    }
  }

  io.l3Miss := Cat(responseUnit.io.respInfo.map { r =>
    r.valid && r.bits.is_miss
  }).orR
}
