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
import xscache.chi._
import xscache.prism._
import utility.XSPerfAccumulate

class Slice()(implicit p: Parameters) extends LLCModule with HasClientInfo {
  val io = IO(new Bundle() {
    val in = Flipped(new DecoupledPortIO)
    val out = new DecoupledNoSnpPortIO
    val snpMask = Output(Vec(numRNs, Bool()))
    val msStatus = topDownOpt.map(_ => Vec(mshrs.response, ValidIO(new ResponseInfo())))
    val l3Miss = Output(Bool())
    val prism = cacheParams.prism.map(_ => new PrismBankPort)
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
  val prismBank = cacheParams.prism.map(_ => Module(new PrismMetaBank))
  val prismPartition = cacheParams.prism.map(_ => Module(new PrismBankPartition))
  val dataStorage = Option.when(prismBank.isEmpty)(Module(new DataStorage()))

  val reqBuf = Module(new RequestBuffer())
  val reqArb = Module(new RequestArb())
  val mainPipe = Module(new MainPipe())
  val refillUnit = Module(new RefillUnit())
  val memUnit = Module(new MemUnit())
  val responseUnit = Module(new ResponseUnit())
  val snpUnit = Module(new SnoopUnit())
  
  /* Connect upwards channels */
  rxreqUp.io.req <> rxUp.req
  rxreqUp.io.prismOrigin.zip(io.prism).foreach { case (origin, port) => origin := port.origin }
  io.prism.foreach { port =>
    port.load := mainPipe.io.prismLoad.get
    port.hit := mainPipe.io.prismHit.get
  }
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

  mainPipe.io.taskFromArb_s2 <> reqArb.io.taskToPipe_s2
  mainPipe.io.dirResp_s3 <> directory.io.resp.bits
  mainPipe.io.refillBufResp_s4 := RegEnable(
    refillUnit.io.data,
    0.U.asTypeOf(new DSBlock()),
    RegNext(refillUnit.io.read.valid, false.B)
  )
  dataStorage.foreach { storage =>
    mainPipe.io.rdataFromDS_s6 := storage.io.rdata
    directory.io.read <> reqArb.io.dirRead_s1
    storage.io.read := mainPipe.io.toDS_s4.read
    storage.io.write := mainPipe.io.toDS_s4.write
    storage.io.wdata := mainPipe.io.toDS_s4.wdata
  }
  directory.io.write <> mainPipe.io.dirWReq_s3

  prismBank.zip(io.prism).foreach { case (storage, port) =>
    val partition = prismPartition.get
    val writeback = Module(new PrismWriteback)
    val commands = Module(new Queue(new PrismMetaCommand, 2))
    val results = Module(new Queue(new PrismMetaResult, 2))
    partition.io.command <> port.partition
    partition.io.commit := port.commit
    port.partitionResult <> partition.io.response
    partition.io.bank := port.bank
    partition.io.directoryReady := directory.io.initialized.get && storage.io.initialized
    port.initialized := directory.io.initialized.get && storage.io.initialized
    partition.io.metadataIdle := !storage.io.busy && !commands.io.deq.valid && !results.io.deq.valid
    partition.io.pipelineEmpty := !mainPipe.io.pipeInfo.valids.asUInt.orR
    val set = partition.io.lockSet.bits
    val pipeConflict = mainPipe.io.pipeInfo.valids.zip(mainPipe.io.pipeInfo.sets).map {
      case (valid, activeSet) => valid && activeSet === set
    }
    val bufferConflict = (refillUnit.io.refillInfo.toSeq ++ responseUnit.io.respInfo.toSeq ++
      snpUnit.io.snpInfo.toSeq ++ memUnit.io.memInfo.toSeq).map(entry => entry.valid && entry.bits.set === set)
    partition.io.setBusy := (pipeConflict ++ bufferConflict).reduce(_ || _)

    commands.io.enq.valid := port.metadata.valid && partition.io.metadataAllowed
    commands.io.enq.bits := port.metadata.bits
    port.metadata.ready := commands.io.enq.ready && partition.io.metadataAllowed
    val rejected = commands.io.deq.valid && (commands.io.deq.bits.epoch =/= partition.io.epoch ||
      (commands.io.deq.bits.pat && partition.io.allocation.patWays === 0.U))
    val returnRejected = rejected && !storage.io.result.valid
    val executeMetadata = partition.io.metadataAllowed || partition.io.drainMetadata
    storage.io.command.valid := commands.io.deq.valid && !rejected && executeMetadata
    storage.io.command.bits := commands.io.deq.bits
    commands.io.deq.ready := Mux(rejected, results.io.enq.ready && !storage.io.result.valid,
      storage.io.command.ready && executeMetadata)
    results.io.enq.valid := returnRejected || storage.io.result.valid
    results.io.enq.bits := storage.io.result.bits
    when(returnRejected) {
      results.io.enq.bits := 0.U.asTypeOf(new PrismMetaResult)
      results.io.enq.bits.identify(commands.io.deq.bits)
      results.io.enq.bits.status := Mux(commands.io.deq.bits.epoch =/= partition.io.epoch,
        PrismMetaStatus.epochRejected, PrismMetaStatus.patDisabled)
    }
    storage.io.result.ready := results.io.enq.ready
    port.metadataResult <> results.io.deq
    storage.io.markovWays := partition.io.allocation.markovWays
    storage.io.patWays := partition.io.allocation.patWays
    storage.io.clear <> partition.io.clearMetadata
    partition.io.metadataCleared := storage.io.clearDone

    val maintenance = partition.io.read
    directory.io.read.valid := maintenance.valid || reqArb.io.dirRead_s1.valid
    directory.io.read.bits := reqArb.io.dirRead_s1.bits
    reqArb.io.dirRead_s1.ready := directory.io.read.ready && !maintenance.valid
    maintenance.ready := directory.io.read.ready
    when(maintenance.valid) {
      val line = Cat(maintenance.bits.tag, maintenance.bits.set)
      directory.io.read.bits := 0.U.asTypeOf(new DirRead)
      directory.io.read.bits.self.tag := maintenance.bits.tag
      directory.io.read.bits.self.set := maintenance.bits.set
      directory.io.read.bits.clients.tag := line >> clientSetBits
      directory.io.read.bits.clients.set := line(clientSetBits - 1, 0)
    }
    directory.io.prism.get.readMask := partition.io.readMask
    directory.io.prism.get.allocateMask := partition.io.allocateMask
    directory.io.prism.get.inspect := maintenance.valid
    directory.io.prism.get.inspectWay := maintenance.bits.way
    partition.io.readResult.valid := RegNext(RegNext(maintenance.fire, false.B), false.B)
    partition.io.readResult.bits := directory.io.resp.bits

    val clearSelf = partition.io.clearSelf
    clearSelf.ready := directory.io.initialized.get &&
      !mainPipe.io.dirWReq_s3.selfMetaWReq.valid && !mainPipe.io.dirWReq_s3.selfTagWReq.valid
    when(clearSelf.fire) {
      directory.io.write.selfMetaWReq.valid := true.B
      directory.io.write.selfMetaWReq.bits.set := clearSelf.bits.set
      directory.io.write.selfMetaWReq.bits.wayOH := UIntToOH(clearSelf.bits.way, cacheParams.ways)
      directory.io.write.selfMetaWReq.bits.wmeta := SelfMetaEntry()
    }
    when(clearSelf.valid && !clearSelf.ready) {
      assert(directory.io.write.asUInt === mainPipe.io.dirWReq_s3.asUInt,
        "PRISM directory maintenance must preserve an ordinary write while waiting")
    }

    storage.io.normalRead := mainPipe.io.toDS_s4.read
    storage.io.normalWrite := mainPipe.io.toDS_s4.write
    storage.io.normalWriteData := mainPipe.io.toDS_s4.wdata
    mainPipe.io.rdataFromDS_s6 := storage.io.normalReadData
    partition.io.readData.ready := !mainPipe.io.toDS_s4.read.valid
    when(partition.io.readData.valid && partition.io.readData.ready) {
      storage.io.normalRead.valid := true.B
      storage.io.normalRead.bits := partition.io.readData.bits
    }
    partition.io.readDataResult.valid := RegNext(RegNext(partition.io.readData.fire, false.B), false.B)
    partition.io.readDataResult.bits := storage.io.normalReadData
    writeback.io.victim <> partition.io.writeback
    partition.io.writebackDone <> writeback.io.complete
    writeback.io.bank := port.bank
    writeback.io.nodeID := port.nodeID
    writeback.io.response.valid := rxDown.rsp.fire
    writeback.io.response.bits := rxDown.rsp.bits
    writeback.io.externalData := port.externalData
    writeback.io.externalRequest := port.externalRequest
    port.activeDbid := writeback.io.activeDbid
    memUnit.io.prismWriteback.get.request <> writeback.io.request
    memUnit.io.prismWriteback.get.data <> writeback.io.data

    val waiting = storage.io.wantsRead || storage.io.wantsWrite
    val granted = storage.io.metadataRead || storage.io.metadataWrite
    val waited = RegInit(0.U(5.W))
    val reservationDue = RegInit(false.B)
    val reservationPipeline = RegInit(0.U(3.W))
    val reserveOne = reservationDue && waiting && !granted && !partition.io.lockSet.valid
    reservationDue := false.B
    reservationPipeline := Cat(reservationPipeline(1, 0), reserveOne)
    when(!waiting || granted) {
      waited := 0.U
      reservationPipeline := 0.U
    }.elsewhen(!reservationDue && !reservationPipeline.orR && !partition.io.lockSet.valid) {
      waited := waited + 1.U
      when(waited === 15.U) {
        reservationDue := true.B
        waited := 0.U
      }
    }
    when(reservationPipeline(2) && waiting && !partition.io.lockSet.valid) {
      assert(!mainPipe.io.toDS_s4.read.valid && !mainPipe.io.toDS_s4.write.valid,
        "PRISM single S1 reservation must create the corresponding S4 data-port opportunity")
      assert(granted, "PRISM reserved metadata operation must use its data-port opportunity")
    }
    reqArb.io.prism.get.pauseNew := partition.io.pauseNew
    reqArb.io.prism.get.reserveOne := reserveOne
    reqArb.io.prism.get.locked := partition.io.lockSet
    reqArb.io.prism.get.allowRefill := partition.io.allowRefill
    port.metadataIdle := partition.io.controlIdle && !storage.io.busy &&
      !commands.io.deq.valid && !results.io.deq.valid && !reservationDue && !reservationPipeline.orR &&
      !port.metadata.valid
    XSPerfAccumulate("prism_metadata_read", storage.io.metadataRead)
    XSPerfAccumulate("prism_metadata_write", storage.io.metadataWrite)
    XSPerfAccumulate("prism_metadata_wait", waiting && !storage.io.metadataRead && !storage.io.metadataWrite)
    XSPerfAccumulate("prism_metadata_reserve_s1", reserveOne)
    XSPerfAccumulate("prism_reclaim_writeback", writeback.io.victim.fire)
    p(PrismDiagnosticKey).foreach { settings =>
      val reference = port.reference.get
      val trace = new PrismTrace(true)
      val seenReference = RegInit(false.B)
      when(reference.valid) { seenReference := true.B }
      val snapshot = Cat(port.initialized, partition.io.enabled, partition.io.frozen,
        partition.io.readMask, partition.io.allocateMask, partition.io.epoch, partition.io.allocation.asUInt)
      val previousSnapshot = RegNext(snapshot)
      trace("bank_state", reference.valid && (!seenReference || snapshot =/= previousSnapshot),
        "bank" -> port.bank, "reference" -> reference.cycle, "retired" -> reference.retired,
        "initialized" -> port.initialized, "enabled" -> partition.io.enabled,
        "frozen" -> partition.io.frozen, "epoch" -> partition.io.epoch,
        "markov" -> partition.io.allocation.markovWays, "pat" -> partition.io.allocation.patWays,
        "readMask" -> partition.io.readMask, "allocateMask" -> partition.io.allocateMask)
      trace("bank_commit", port.commit.valid, "bank" -> port.bank,
        "reference" -> reference.cycle, "retired" -> reference.retired,
        "sequence" -> port.commit.bits.sequence, "epoch" -> port.commit.bits.epoch,
        "markov" -> port.commit.bits.allocation.markovWays, "pat" -> port.commit.bits.allocation.patWays,
        "enabled" -> port.commit.bits.enable)

      val normalRead = mainPipe.io.toDS_s4.read.valid
      val normalWrite = mainPipe.io.toDS_s4.write.valid
      val normalData = normalRead || normalWrite
      val acceptedS1 = reqArb.io.dirRead_s1.fire
      val acceptedS2 = RegNext(acceptedS1, false.B)
      val acceptedS3 = RegNext(acceptedS2, false.B)
      val acceptedS4 = RegNext(acceptedS3, false.B)
      val metaWriteS4 = RegNext(mainPipe.io.dirWReq_s3.selfMetaWReq.valid, false.B)
      val dataOneAgo = RegNext(normalData, false.B)
      val dataTwoAgo = RegNext(dataOneAgo, false.B)
      when(directory.io.initialized.get) {
        assert(!(normalData && dataTwoAgo), "PRISM ordinary DS activity must leave a two-cycle-later bubble")
        when(normalData) { assert(metaWriteS4 && acceptedS4) }
        when(mainPipe.io.dirWReq_s3.selfMetaWReq.valid) { assert(!acceptedS1) }
      }
      assert(!(storage.io.wantsRead && storage.io.wantsWrite))
      when(partition.io.readData.fire) { assert(!waiting) }
      val readDenied = storage.io.wantsRead && !storage.io.metadataRead
      val writeDenied = storage.io.wantsWrite && !storage.io.metadataWrite
      val readWait = RegInit(0.U(2.W))
      val writeWait = RegInit(0.U(2.W))
      readWait := Mux(readDenied, readWait + 1.U, 0.U)
      writeWait := Mux(writeDenied, writeWait + 1.U, 0.U)
      assert(!readDenied || readWait < 2.U, "PRISM metadata read must obtain a natural grant within two cycles")
      assert(!writeDenied || writeWait < 2.U, "PRISM metadata write must obtain a natural grant within two cycles")
      assert(waited <= 2.U && !reservationDue && !reservationPipeline.orR && !reserveOne)
      val active = RegEnable(storage.io.command.bits, storage.io.command.fire)
      val wasDenied = RegNext(waiting && !granted, false.B)
      val deniedIdentity = RegEnable(active.asUInt, waiting && !granted)
      val deniedRead = RegEnable(storage.io.wantsRead, waiting && !granted)
      when(wasDenied) {
        assert(waiting && active.asUInt === deniedIdentity && storage.io.wantsRead === deniedRead)
      }
      trace("llc_metadata_port", waiting, "bank" -> port.bank,
        "reference" -> reference.cycle, "retired" -> reference.retired,
        "seq" -> active.sequence, "step" -> active.step, "key" -> active.key,
        "pat" -> active.pat, "update" -> active.update, "epoch" -> active.epoch, "token" -> active.token,
        "read" -> storage.io.wantsRead, "write" -> storage.io.wantsWrite,
        "readGrant" -> storage.io.metadataRead, "writeGrant" -> storage.io.metadataWrite,
        "normalRead" -> normalRead, "normalWrite" -> normalWrite,
        "readWait" -> readWait, "writeWait" -> writeWait, "reserve" -> reserveOne)
    }
  }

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
