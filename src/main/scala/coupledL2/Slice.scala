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
import utility.mbist.MbistPipeline
import org.chipsalliance.cde.config.Parameters
import xscache.coupledL2._
import xscache.coupledL2.prefetch.{
  BusContentionBundle, CDPDetectTask, DemandRefillBundle, PfSource, PrefetchStatDelta, ReplaceBundle
}
import utility.MemReqSource
import xscache.chi.{DecoupledPortIO, HasCHIMsgParameters}

class OuterBundle(implicit p: Parameters) extends DecoupledPortIO with BaseOuterBundle

private[coupledL2] class SetBankObservation(implicit p: Parameters) extends L2Bundle {
  val dirResult = Valid(new DirResult)
  val pfSent = Valid(UInt(MemReqSource.reqSourceBits.W))
  val pfStatInMSHR = new PfStatInMSHRBundle
  val replaceRecord = prefetchOpt.map(_ => Valid(new ReplaceBundle))
  val dataRefill = prefetchOpt.map(_ => Valid(new DemandRefillBundle))
  val busContention = prefetchOpt.map(_ => Valid(new BusContentionBundle))
  val pfMonitorStat = prefetchOpt.map(_ => new PrefetchStatDelta)
}

private[coupledL2] class MSHRBufferPipeIO(implicit p: Parameters) extends L2Bundle {
  val refillRead = ValidIO(new MSHRBufRead)
  val refillResp = Flipped(new MSHRBufResp)
  val refillWrite = ValidIO(new MSHRBufWrite)
  val releaseRead = ValidIO(new MSHRBufRead)
  val releaseResp = Flipped(new MSHRBufResp)
  val releaseWrites = Vec(3, ValidIO(new MSHRBufWrite))
}

abstract class CHISlice(implicit p: Parameters) extends BaseSlice[OuterBundle] with HasCHIMsgParameters {
  val io = IO(new BaseSliceIO[OuterBundle] {
    override val out: OuterBundle = new OuterBundle
  })
  val io_pCrd = IO(Vec(if (setBankId.isDefined) 0 else mshrsAll, new PCrdQueryBundle))

  val io_cdp_triggers = Option.when(hasCDP)(IO(Vec(if (setBankId.isDefined) 1 else setBankPipeCount,
    ValidIO(new CDPDetectTask(dataBits = blockBits)))))
  val txDatLast = Option.when(cacheParams.enableDualSetBankPipe)(IO(Output(Bool())))
  private[coupledL2] val extraObservation = Option.when(
    cacheParams.enableDualSetBankPipe && setBankId.isEmpty && prefetchOrTopDownOpt.nonEmpty
  )(IO(Output(new SetBankObservation)))
}

class Slice()(implicit p: Parameters) extends CHISlice {
  requireLocalSetBank()
  private[coupledL2] val flushIdle = Option.when(localSetBankFlush)(IO(Output(Bool())))
  private[coupledL2] val sharedMSHR = Option.when(setBankId.isDefined)(IO(Flipped(new MSHRPipeIO(setBankPipeCount))))
  private[coupledL2] val sharedBuffers = Option.when(setBankId.isDefined)(IO(new MSHRBufferPipeIO))

  /* Upwards TileLink-related modules */
  val sinkA = Module(new SinkA)
  val sinkC = Module(new SinkC)
  val grantBuf = Module(new GrantBuffer)

  /* Downwards CHI-related modules */
  val txreq = Module(new TXREQ())
  val txdat = Module(new TXDAT())
  val txrsp = Module(new TXRSP())
  val rxsnp = Module(new RXSNP())

  /* Data path and control path */
  val directory = Module(new Directory())
  private[coupledL2] val drrip = directory.drrip.map { port =>
    val policy = IO(chiselTypeOf(port))
    policy <> port
    policy
  }
  val dataStorage = Module(new DataStorage())
  val reqArb = Module(new RequestArb())
  val mainPipe = Module(new MainPipe())
  val reqBuf = Module(new RequestBuffer())
  private val localMSHR = Option.when(setBankId.isEmpty)(Module(new MSHRCtl()))
  private val mshr = sharedMSHR.getOrElse(localMSHR.get.io.lanes.head)
  private val buffers = sharedBuffers.getOrElse(Wire(new MSHRBufferPipeIO))
  private val mbistPl = MbistPipeline.PlaceMbistPipeline(2, "L2Slice", p(L2ParamKey).hasMbist)
  sinkC.io.msInfo := mshr.msInfo

  grantBuf.io.d_task <> mainPipe.io.toSourceD
  grantBuf.io.fromReqArb.status_s1 := reqArb.io.status_s1
  grantBuf.io.pipeStatusVec := reqArb.io.status_vec ++ mainPipe.io.status_vec_toD

  val status_vec_toTX = reqArb.io.status_vec_toTX ++ mainPipe.io.status_vec_toTX
  txreq.io.pipeReq <> mainPipe.io.toTXREQ
  txreq.io.mshrReq <> mshr.toTXREQ
  txreq.io.pipeReqPending_s1 := reqArb.io.txReqPending_s1
  txreq.io.pipeStatusVec := status_vec_toTX.tail
  txreq.io.sliceId := io.sliceId

  txdat.io.in <> mainPipe.io.toTXDAT
  txdat.io.pipeStatusVec := status_vec_toTX

  txrsp.io.pipeRsp <> mainPipe.io.toTXRSP
  txrsp.io.mshrRsp <> mshr.toTXRSP
  txrsp.io.pipeStatusVec := status_vec_toTX

  rxsnp.io.msInfo := mshr.msInfo

  directory.io.read <> reqArb.io.dirRead_s1
  directory.io.metaWReq := mainPipe.io.metaWReq
  directory.io.tagWReq := mainPipe.io.tagWReq
  directory.io.msInfo := mshr.msInfo

  dataStorage.io.en := mainPipe.io.toDS.en_s3
  dataStorage.io.req := mainPipe.io.toDS.req_s3
  dataStorage.io.wdata := mainPipe.io.toDS.wdata_s3

  reqArb.io.ATag := reqBuf.io.ATag
  reqArb.io.ASet := reqBuf.io.ASet
  reqArb.io.sinkA <> reqBuf.io.out
  reqArb.io.sinkB <> rxsnp.io.task
  reqArb.io.sinkC <> sinkC.io.task
  reqArb.io.mshrTask <> mshr.mshrTask
  reqArb.io.fromMSHRCtl := mshr.toReqArb
  reqArb.io.fromMainPipe := mainPipe.io.toReqArb
  reqArb.io.fromGrantBuffer := grantBuf.io.toReqArb
  reqArb.io.fromTXDAT := txdat.io.toReqArb
  reqArb.io.fromTXRSP := txrsp.io.toReqArb
  reqArb.io.fromTXREQ := txreq.io.toReqArb
  reqArb.io.msInfo := mshr.msInfo

  reqBuf.io.in <> sinkA.io.task
  reqBuf.io.mshrInfo := mshr.msInfo
  reqBuf.io.mainPipeBlock := mainPipe.io.toReqBuf
  reqBuf.io.pfThrottleByMSHR := mshr.pfThrottle
  reqBuf.io.s1Entrance := reqArb.io.s1Entrance
  reqBuf.io.taskFromArb_s2 := reqArb.io.taskToPipe_s2

  mainPipe.io.taskFromArb_s2 := reqArb.io.taskToPipe_s2
  mainPipe.io.mshrHintQInfo := reqArb.io.mshrHintQInfo
  mainPipe.io.sinkCHintQInfo := reqArb.io.sinkCHintQInfo
  reqArb.io.hint_s1QueueFull := mainPipe.io.hint_s1QueueFull
  mainPipe.io.fromReqArb.status_s1 := reqArb.io.status_s1
  mainPipe.io.bufResp := sinkC.io.bufResp
  mainPipe.io.dirResp_s3 := directory.io.resp.bits
  mainPipe.io.replResp := directory.io.replResp
  mainPipe.io.metaOnHit_s3 := directory.io.metaOnHit
  mainPipe.io.errOnSnp_s3 := directory.io.errOnSnp
  mainPipe.io.dirWayOH_s3 := directory.io.wayOH
  mainPipe.io.dirReplWayOH_s3 := directory.io.replWayOH
  mainPipe.io.cmoHitInvalid := directory.io.cmoHitInvalid
  mainPipe.io.retryFastFwd_s2 := directory.io.retryFastFwd
  mainPipe.io.fromMSHRCtl.mshr_alloc_ptr := mshr.allocPtr
  mainPipe.io.refillBufResp_s3.valid := RegNext(buffers.refillRead.valid, false.B)
  mainPipe.io.refillBufResp_s3.bits := buffers.refillResp.data
  mainPipe.io.releaseBufResp_s3.valid := RegNext(buffers.releaseRead.valid, false.B)
  mainPipe.io.releaseBufResp_s3.bits := buffers.releaseResp.data
  mainPipe.io.toDS.rdata_s5 := dataStorage.io.rdata
  mainPipe.io.toDS.error_s5 := dataStorage.io.error
  // mainPipe.io.grantBufferHint := grantBuf.io.l1Hint
  // mainPipe.io.globalCounter := grantBuf.io.globalCounter

  mshr.alloc := mainPipe.io.toMSHRCtl.mshr_alloc_s3
  mshr.grantStatus := grantBuf.io.grantStatus
  mshr.sinkC := sinkC.io.resp
  mshr.nestedwb := mainPipe.io.nestedwb
  mshr.replResp := directory.io.replResp
  mshr.aMergeTask := reqBuf.io.aMergeTask
  mshr.pipeStatusVec.foreach { status =>
    status(0) := reqArb.io.status_vec(1)
    status(1) := mainPipe.io.status_vec_toD(0)
  }
  mshr.reserveS1.foreach(_ := reqArb.io.sinkA.fire || reqArb.io.sinkB.fire)
  mshr.heldMSHR.foreach(_ := reqArb.io.heldMSHR.get)

  /* Read and write release buffer */
  buffers.releaseRead := reqArb.io.releaseBufRead_s2
  val nestedWriteReleaseBuf,
    sinkCWriteReleaseBuf,
    mpWriteReleaseBuf = Wire(Valid(new MSHRBufWrite()))
  nestedWriteReleaseBuf.valid := mshr.nestedwbDataId.valid
  nestedWriteReleaseBuf.bits.data := mainPipe.io.nestedwbData
  nestedWriteReleaseBuf.bits.id := mshr.nestedwbDataId.bits
  nestedWriteReleaseBuf.bits.beatMask := Fill(beatSize, true.B)
  sinkCWriteReleaseBuf match { case x =>
    x := sinkC.io.releaseBufWrite
    x.bits.id := mshr.releaseBufWriteId
  }
  mpWriteReleaseBuf := mainPipe.io.releaseBufWrite
  buffers.releaseWrites := VecInit(Seq(
    nestedWriteReleaseBuf,
    sinkCWriteReleaseBuf,
    mpWriteReleaseBuf
  ))

  /* Read and write refill buffer */
  buffers.refillRead := reqArb.io.refillBufRead_s2
  buffers.refillWrite := sinkC.io.refillBufWrite

  localMSHR match {
    case Some(controller) =>
      val rxdat = Module(new RXDAT)
      val rxrsp = Module(new RXRSP)
      rxdat.io.out <> io.out.rx.dat
      rxrsp.io.out <> io.out.rx.rsp
      controller.io.resps.rxdat := rxdat.io.in
      controller.io.resps.rxrsp := rxrsp.io.in
      io_pCrd <> controller.io.pCrd
      val refillBuf = Module(new MSHRBuffer(wPorts = 2))
      val releaseBuf = Module(new MSHRBuffer(wPorts = 3))
      refillBuf.io.r.head := buffers.refillRead
      refillBuf.io.w := VecInit(Seq(rxdat.io.refillBufWrite, buffers.refillWrite))
      buffers.refillResp := refillBuf.io.resp.head
      releaseBuf.io.r.head := buffers.releaseRead
      releaseBuf.io.w := buffers.releaseWrites
      buffers.releaseResp := releaseBuf.io.resp.head
    case None =>
      io.out.rx.dat.ready := false.B
      io.out.rx.rsp.ready := false.B
  }

  io.prefetch.foreach { p =>
    p.train <> mainPipe.io.prefetchTrain.get
    sinkA.io.prefetchReq.get <> p.req
    p.resp <> grantBuf.io.prefetchResp.get
    p.tlb_req.req.ready := true.B
    p.tlb_req.resp.valid := false.B
    p.tlb_req.resp.bits := DontCare
    p.tlb_req.pmp_resp := DontCare
    p.recv_addr := 0.U.asTypeOf(p.recv_addr)
  }

  /* IO Connection */
  io.l1Hint <> mainPipe.io.l1Hint
  io.pfMonitorStat.foreach { stat =>
    val pfSourceCount = PfSource.PfSourceCount.id
    val zeroVec = VecInit(Seq.fill(pfSourceCount)(0.U(2.W)))

    val dirResult = directory.io.resp.bits
    val dirPfHit = directory.io.resp.valid &&
      !directory.io.replResp.valid &&
      dirResult.replacerInfo.channel === 1.U &&
      MemReqSource.isCPUReq(dirResult.replacerInfo.reqSource) &&
      dirResult.hit &&
      dirResult.meta.prefetch.getOrElse(false.B)
    val dirPfSrc = dirResult.meta.prefetchSrc.getOrElse(PfSource.NoWhere.id.U)
    val dirHitInc = VecInit((0 until pfSourceCount).map { i =>
      Mux(dirPfHit && dirPfSrc === i.U, 1.U(2.W), 0.U(2.W))
    })

    val mshrPfHit = reqBuf.io.pfStatInMSHR.hitPf
    val mshrPfSrc = PfSource.fromMemReqSource(reqBuf.io.pfStatInMSHR.hitPfReqSrc)
    val mshrHitInc = VecInit((0 until pfSourceCount).map { i =>
      Mux(mshrPfHit && mshrPfSrc === i.U, 1.U(2.W), 0.U(2.W))
    })

    val sentInc = io.prefetch.map { p =>
      val sentPfSrc = PfSource.fromMemReqSource(p.req.bits.pfSource)
      VecInit((0 until pfSourceCount).map { i =>
        Mux(p.req.fire && sentPfSrc === i.U, 1.U(2.W), 0.U(2.W))
      })
    }.getOrElse(zeroVec)

    stat.pfSentVec := sentInc
    stat.pfHitVec := VecInit((0 until pfSourceCount).map(i => dirHitInc(i) +& mshrHitInc(i)))
  }
  prefetchOpt.foreach {
    _ =>
      io.replaceRecord.get := mainPipe.io.replaceRecord.get
      io.dataRefill.get := mshr.dataRefill.get
      io.busContention.get := mshr.busContention.get
  }
  prefetchOrTopDownOpt.foreach {
    _ =>
      io.dirResult.get.valid := directory.io.resp.valid && !directory.io.replResp.valid // exclude MSHR-Grant read-dir
      io.dirResult.get.bits := directory.io.resp.bits
      io.pfStatInMSHR.get := reqBuf.io.pfStatInMSHR
      io.pfSent.get.valid := io.prefetch.fold(false.B)(_.req.fire)
      io.pfSent.get.bits := io.prefetch.fold(MemReqSource.NoWhere.id.U)(p => p.req.bits.pfSource)
  }
  io.msStatus.foreach(_ := localMSHR.get.io.msStatus.get)
  io.msAlloc.foreach(_ := localMSHR.get.io.msAlloc.get)
  io.l2Miss := localMSHR.fold(false.B)(_.io.l2Miss)

  /* Connect upwards channels */
  val inBuf = cacheParams.innerBuf
  sinkA.io.a <> inBuf.a(io.in.a)
  io.in.b <> inBuf.b(mshr.toSourceB)
  sinkC.io.c <> inBuf.c(io.in.c)
  io.in.d <> inBuf.d(grantBuf.io.d)
  grantBuf.io.e <> inBuf.e(io.in.e)
  io.error.valid := RegNext(mainPipe.io.error.valid, false.B)
  io.error.bits := RegNext(mainPipe.io.error.bits)

  /* Connect downwards channels */
  io.out.tx.req <> txreq.io.out
  io.out.tx.dat <> txdat.io.out
  io.out.tx.rsp <> txrsp.io.out
  txDatLast.foreach(_ := txdat.io.last.get)
  rxsnp.io.rxsnp <> io.out.rx.snp

  /* Connect l2 flush All channel */ 
  sinkA.io.cmoAll.foreach {cmoAll => cmoAll.cmoLineDone := mainPipe.io.cmoLineDone.getOrElse(false.B)}
  sinkA.io.cmoAll.foreach {cmoAll => cmoAll.mshrValid := VecInit(mshr.msInfo.map(m => m.valid)).reduce(_|_)}
  sinkA.io.cmoAll.foreach {cmoAll => cmoAll.l2Flush := io.l2Flush.getOrElse(false.B)}
  mainPipe.io.cmoAllBlock.foreach {_ := sinkA.io.cmoAll.map(_.cmoAllBlock).getOrElse(false.B)}

  io.l2FlushDone.foreach {_ := RegNext(sinkA.io.cmoAll.map(_.l2FlushDone).getOrElse(false.B))}
  flushIdle.foreach { idle =>
    idle := !reqBuf.io.flushPending.get && !sinkA.io.a.valid && !sinkC.io.c.valid && !sinkC.io.task.valid &&
      !rxsnp.io.pending.get && !status_vec_toTX.map(_.valid).reduce(_ || _) &&
      !mshr.msInfo.map(_.valid).reduce(_ || _) && !grantBuf.io.grantStatus.map(_.valid).reduce(_ || _) &&
      !grantBuf.io.d.valid && !mshr.toSourceB.valid && !txreq.io.out.valid && !txrsp.io.out.valid &&
      !txdat.io.pending.get
  }

  /* CDP Prefetcher Detect Trigger */
  if (hasCDP) {
    io_cdp_triggers.get.head := mainPipe.io.cdp_trigger.get
  }

  /* ===== Hardware Performance Monitor ===== */
  val perfEvents = localMSHR.toSeq.flatMap(_.getPerfEvents) ++ mainPipe.getPerfEvents
  generatePerfEvent()
}
