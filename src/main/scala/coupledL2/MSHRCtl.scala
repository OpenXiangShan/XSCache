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
import chisel3.util.random.LFSR
import utility._
import org.chipsalliance.cde.config.Parameters
import freechips.rocketchip.tilelink._
import freechips.rocketchip.tilelink.TLMessages._
import xscache.coupledL2.prefetch.{BusContentionBundle, DemandRefillBundle, PrefetchTrain}
import xscache.coupledL2._
import xscache.coupledL2.utils._
import xscache.chi.{CHIREQ, CHIRSP, HasCHIOpcodes}

private[coupledL2] class MSHRPipeIO(laneCount: Int)(implicit p: Parameters) extends L2Bundle {
  val toReqArb = Output(new BlockInfo)
  val pipeStatusVec = Option.when(laneCount == 1)(Flipped(Vec(2, ValidIO(new PipeStatus))))
  val reserveS1 = Option.when(laneCount == 2)(Input(Bool()))
  val heldMSHR = Option.when(laneCount == 2)(Input(UInt(mshrsAll.W)))
  val pfThrottle = Output(Bool())
  val alloc = Flipped(ValidIO(new MSHRRequest))
  val allocPtr = Output(UInt(mshrBits.W))
  val mshrTask = DecoupledIO(new TaskBundle)
  val toTXREQ = DecoupledIO(new CHIREQ)
  val toTXRSP = DecoupledIO(new CHIRSP)
  val toSourceB = DecoupledIO(new TLBundleB(edgeIn.bundle))
  val grantStatus = Input(Vec(mshrsAll / laneCount, new GrantStatus))
  val sinkC = Input(new RespBundle)
  val releaseBufWriteId = Output(UInt(mshrBits.W))
  val nestedwb = Input(new NestedWriteback)
  val nestedwbDataId = ValidIO(UInt(mshrBits.W))
  val msInfo = Vec(mshrsAll, ValidIO(new MSHRInfo))
  val aMergeTask = Flipped(ValidIO(new AMergeTask))
  val replResp = Flipped(ValidIO(new ReplacerResult))
  val dataRefill = prefetchOpt.map(_ => ValidIO(new DemandRefillBundle))
  val busContention = prefetchOpt.map(_ => ValidIO(new BusContentionBundle))
}

private[coupledL2] class MSHRCtl(laneCount: Int = 1)(implicit p: Parameters)
  extends CoupledL2Module with HasCHIOpcodes with HasPerfEvents {
  require(laneCount == 1 || laneCount == 2 && setBankPipeCount == 2)
  val io = IO(new Bundle() {
    val lanes = Vec(laneCount, new MSHRPipeIO(laneCount))
    val resps = Input(new Bundle() {
      val rxrsp = new RespBundle()  //releaseAck(CompDBID) from CHI
      val rxdat = new RespBundle()  //AcquireBlock(CompData) from CHI
    })

    /* for TopDown Monitor */
    val msStatus = topDownOpt.map(_ => Vec(mshrsAll, ValidIO(new MSHRStatus)))
    val msAlloc = topDownOpt.map(_ => Vec(mshrsAll, ValidIO(new MSHRAllocStatus)))

    /* to Slice Top for pCrd info.*/
    val pCrd = Vec(mshrsAll, new PCrdQueryBundle)

    /* for TopDown */
    val l2Miss = Output(Bool())
  })

  /*MSHR allocation pointer gen -> to Mainpipe*/
  class MSHRSelector(implicit p: Parameters) extends L2Module {
    val io = IO(new Bundle() {
      val idle = Input(Vec(mshrsAll, Bool()))
      val out = ValidIO(UInt(mshrsAll.W))
    })
    io.out.valid := ParallelOR(io.idle)
    io.out.bits := ParallelPriorityMux(io.idle.zipWithIndex.map {
      case (b, i) => (b, (1.U(mshrsAll.W) << i))
    })
  }

  val mshrs = Seq.fill(mshrsAll) { Module(new MSHR()) }
  val active = VecInit(mshrs.map(_.io.status.valid))
  val owner = mshrs.map(mshr => setPipeBank(mshr.io.status.bits.set))
  def belongsTo(slot: Int, lane: Int): Bool = if (laneCount == 1) true.B else owner(slot) === (lane == 1).B
  val selected = if (laneCount == 2) {
    val allocator = Module(new SharedMSHRAllocator(mshrsAll))
    allocator.io.occupied := active.asUInt | io.lanes(0).heldMSHR.get | io.lanes(1).heldMSHR.get
    for ((pipe, lane) <- io.lanes.zipWithIndex) {
      allocator.io.reserveS1(lane) := pipe.reserveS1.get
      pipe.toReqArb.blockA_s1 := allocator.io.blockA(lane)
      pipe.toReqArb.blockB_s1 := allocator.io.blockB(lane)
      pipe.pfThrottle := allocator.io.blockPrefetch
    }
    allocator.io.slotS3.toSeq
  } else {
    val pipe = io.lanes.head
    val pipeValids = pipe.pipeStatusVec.get.map(_.valid)
    val used = PopCount(pipeValids) + PopCount(active)
    pipe.toReqArb.blockA_s1 := used >= (mshrsAll - 1).U
    pipe.toReqArb.blockB_s1 := used >= mshrsAll.U
    pipe.pfThrottle := RegNext(PopCount(pipeValids ++ active) >= (mshrsAll - 3).U)
    val selector = Module(new MSHRSelector())
    selector.io.idle := active.map(!_.asBool)
    Seq(selector.io.out.bits)
  }
  for ((pipe, lane) <- io.lanes.zipWithIndex) {
    pipe.toReqArb.blockC_s1 := false.B
    pipe.toReqArb.blockG_s1 := false.B
    pipe.allocPtr := OHToUInt(selected(lane))
    if (laneCount == 2) {
      assert(!pipe.alloc.valid || selected(lane).orR, "MSHR allocation without a reservation")
      assert(!pipe.alloc.valid || setPipeBank(pipe.alloc.bits.task.set) === (lane == 1).B,
        "MSHR allocated by the wrong set bank")
    }
  }

  io.l2Miss := Cat(mshrs.map { m =>
    m.io.status.valid && m.io.status.bits.channel(0) && (
      m.io.status.bits.reqSource === MemReqSource.CPULoadData.id.U ||
      m.io.status.bits.reqSource === MemReqSource.CPUStoreData.id.U
    )
  }).orR
  /* SinkC(release) search MSHR with PA */
  val sinkCTags = mshrs.map { mshr =>
    val status = mshr.io.status.bits
    Mux(status.needsRepl, status.metaTag, status.reqTag)
  }
  val sinkCMatches = io.lanes.map { pipe =>
    mshrs.zip(sinkCTags).map { case (mshr, tag) =>
      val status = mshr.io.status.bits
      mshr.io.status.valid && status.w_c_resp && pipe.sinkC.set === status.set && pipe.sinkC.tag === tag
    }
  }

  /* Port connection of MSHR entry */
  mshrs.zipWithIndex.foreach {
    case (m, i) =>
      def forOwner[T <: Data](port: MSHRPipeIO => T): T =
        if (laneCount == 1) port(io.lanes.head) else Mux(owner(i), port(io.lanes(1)), port(io.lanes(0)))

      m.io.id := i.U
      val allocations = io.lanes.zip(selected).map { case (pipe, slots) => slots(i) && pipe.alloc.valid }
      m.io.alloc.valid := Cat(allocations).orR
      m.io.alloc.bits := (if (laneCount == 1) io.lanes.head.alloc.bits
        else Mux(selected(0)(i), io.lanes(0).alloc.bits, io.lanes(1).alloc.bits))

      m.io.resps.sinkC.valid := Cat(io.lanes.zip(sinkCMatches).map { case (pipe, matches) =>
        pipe.sinkC.valid && matches(i)
      }).orR
      m.io.resps.sinkC.bits := forOwner(_.sinkC.respInfo)

      m.io.resps.rxdat.valid := m.io.status.valid && io.resps.rxdat.valid && io.resps.rxdat.mshrId === i.U
      m.io.resps.rxdat.bits := io.resps.rxdat.respInfo

      m.io.resps.rxrsp.valid := m.io.status.valid && io.resps.rxrsp.valid/* && !isPCrdGrant*/ && (io.resps.rxrsp.mshrId === i.U)
      m.io.resps.rxrsp.bits := io.resps.rxrsp.respInfo

      m.io.replResp.valid := Cat(io.lanes.zipWithIndex.map { case (pipe, lane) =>
        belongsTo(i, lane) && pipe.replResp.valid && pipe.replResp.bits.mshrId === i.U
      }).orR
      m.io.replResp.bits := forOwner(_.replResp.bits)

      for ((pipe, lane) <- io.lanes.zipWithIndex) {
        pipe.msInfo(i).valid := m.io.msInfo.valid && belongsTo(i, lane)
        pipe.msInfo(i).bits := m.io.msInfo.bits
      }
      m.io.nestedwb := forOwner(_.nestedwb)
      m.io.aMergeTask.valid := Cat(io.lanes.map(pipe => pipe.aMergeTask.valid && pipe.aMergeTask.bits.idOH(i))).orR
      m.io.aMergeTask.bits := forOwner(_.aMergeTask.bits.task)

      io.pCrd(i) <> m.io.pCrd
  }

  private def arbitrate[T <: Bundle](inputs: Seq[DecoupledIO[T]], outputs: Seq[DecoupledIO[T]], name: String): Unit = {
    val arbiters = outputs.zipWithIndex.map { case (output, lane) =>
      val requests = inputs.zipWithIndex.map { case (input, slot) =>
        val request = Wire(chiselTypeOf(input))
        request.valid := input.valid && belongsTo(slot, lane)
        request.bits := input.bits
        request
      }
      val arbName = if (laneCount == 1) name else s"${name}_$lane"
      val arb = twoLevelArb(requests, output, Some(arbName))
      ArbPerf(arb, s"${arbName}_arb")
      arb
    }
    for ((input, slot) <- inputs.zipWithIndex) {
      input.ready := Cat(arbiters.map(_.io.in(slot).ready)).orR
    }
  }

  val sourceBs = io.lanes.zipWithIndex.map { case (pipe, lane) =>
    val params = if (laneCount == 1) p else p.alterPartial { case SetBankIdKey => Some(lane) }
    val sourceB = Module(new SourceB()(params))
    sourceB.io.grantStatus := pipe.grantStatus
    pipe.toSourceB <> sourceB.io.sourceB
    sourceB
  }
  arbitrate(mshrs.map(_.io.tasks.txreq), io.lanes.map(_.toTXREQ), "txreq")
  arbitrate(mshrs.map(_.io.tasks.txrsp), io.lanes.map(_.toTXRSP), "txrsp")
  arbitrate(mshrs.map(_.io.tasks.source_b), sourceBs.map(_.io.task), "source_b")
  arbitrate(mshrs.map(_.io.tasks.mainpipe), io.lanes.map(_.mshrTask), "mshr_task")

  for ((pipe, lane) <- io.lanes.zipWithIndex) {
    val sinkCMatch = sinkCMatches(lane)
    pipe.releaseBufWriteId := (if (laneCount == 1)
      ParallelPriorityMux(sinkCMatch, mshrs.indices.map(_.U)) else OHToUInt(VecInit(sinkCMatch)))
    if (laneCount == 2) {
      assert(!pipe.sinkC.valid || PopCount(sinkCMatch) <= 1.U, "Multiple MSHRs matched one SinkC response")
    }
    val nestedMatches = mshrs.zipWithIndex.map { case (mshr, slot) =>
      mshr.io.nestedwbData && belongsTo(slot, lane)
    }
    pipe.nestedwbDataId.valid := Cat(nestedMatches).orR
    pipe.nestedwbDataId.bits := ParallelPriorityMux(nestedMatches, mshrs.indices.map(_.U))
    assert(RegNext(PopCount(nestedMatches) <= 1.U), "should only be one nestedwbData per pipe")
  }


  /* Status for prefetch controller and topDown monitor */
  prefetchOpt.foreach { _ =>
    val dataRefill = Wire(ValidIO(new DemandRefillBundle))
    dataRefill.valid := mshrs.map(_.io.dataRefill.valid).reduce(_ || _)
    dataRefill.bits := ParallelPriorityMux(mshrs.map(_.io.dataRefill.valid).zip(mshrs.map(_.io.dataRefill.bits)))

    val mshrReqAddr = mshrs.map(m => Cat(m.io.status.bits.reqTag, m.io.status.bits.set, 0.U(offsetBits.W)))
    val mshrInFlightDemand = mshrs.map { m =>
      m.io.status.valid && !m.io.status.bits.will_free && m.io.status.bits.is_miss && !m.io.status.bits.is_prefetch
    }
    for ((pipe, lane) <- io.lanes.zipWithIndex) {
      val pfAddr = dataRefill.bits.addr
      pipe.dataRefill.get.bits := dataRefill.bits
      pipe.dataRefill.get.valid := dataRefill.valid && (if (laneCount == 1) true.B else pfAddr(offsetBits) === (lane == 1).B)
      val pfRefillReturn = pipe.dataRefill.get.valid && dataRefill.bits.isPrefetch
      val demands = mshrs.indices.map(slot => mshrInFlightDemand(slot) && belongsTo(slot, lane))
      val contention = pipe.busContention.get
      contention.valid := pfRefillReturn
      contention.bits.pfReqSrc := dataRefill.bits.pfReqSrc
      contention.bits.delayHit := pfRefillReturn && Cat(demands).orR
      contention.bits.busHit := pfRefillReturn && Cat(demands.zip(mshrReqAddr).map { case (demand, addr) =>
        demand && getDramChannel(addr) === getDramChannel(pfAddr)
      }).orR
      contention.bits.bankHit := pfRefillReturn && Cat(demands.zip(mshrReqAddr).map { case (demand, addr) =>
        demand && getDramBank(addr) === getDramBank(pfAddr)
      }).orR
    }
  }

  topDownOpt.foreach { _ =>
    io.msStatus.get.zip(io.msAlloc.get).zip(mshrs).foreach {
      case ((statusOut, allocOut), mshr) =>
        // status
        statusOut := mshr.io.status
        // alloc
        allocOut := mshr.io.statAlloc
    }
  }

  /* Performance counters */
  for ((pipe, lane) <- io.lanes.zipWithIndex) {
    val suffix = if (laneCount == 1) "" else s"_$lane"
    XSPerfAccumulate(s"capacity_conflict_to_sinkA$suffix", pipe.toReqArb.blockA_s1)
    XSPerfAccumulate(s"capacity_conflict_to_sinkB$suffix", pipe.toReqArb.blockB_s1)
    XSPerfHistogram(s"mshr_alloc$suffix", pipe.allocPtr, enable = pipe.alloc.valid,
      start = 0, stop = mshrsAll, step = 1)
  }
  if (cacheParams.enablePerf) {
    // val start = 0
    // val stop = 100
    // val step = 5
    val acquire_period = ParallelMux(mshrs.map { case m => m.acquire_period.get.valid -> m.acquire_period.get.bits }) 
    val release_period = ParallelMux(mshrs.map { case m => m.release_period.get.valid -> m.release_period.get.bits })
    val acquire_period_en = mshrs.map(_.acquire_period.get.valid).reduce(_ || _)
    val release_period_en = mshrs.map(_.release_period.get.valid).reduce(_ || _)
    XSPerfHistogram("acquire_period", acquire_period, acquire_period_en, 0, 30, 1, true, true)
    XSPerfHistogram("acquire_period", acquire_period, acquire_period_en, 30, 100, 5, true, true)
    XSPerfHistogram("acquire_period", acquire_period, acquire_period_en, 100, 200, 10, true, true)
    XSPerfHistogram("acquire_period", acquire_period, acquire_period_en, 200, 1000, 100, true, true)
    XSPerfHistogram("acquire_period", acquire_period, acquire_period_en, 1000, 5000, 1000, true, false)
    
    XSPerfHistogram("release_period", release_period, release_period_en, 0, 30, 1, true, true)
    XSPerfHistogram("release_period", release_period, release_period_en, 30, 100, 5, true, true)
    XSPerfHistogram("release_period", release_period, release_period_en, 100, 200, 10, true, true)
    XSPerfHistogram("release_period", release_period, release_period_en, 200, 1000, 100, true, true)
    XSPerfHistogram("release_period", release_period, release_period_en, 1000, 5000, 1000, true, false)
 
    val timers = RegInit(VecInit(Seq.fill(mshrsAll)(0.U(64.W))))
    for (((timer, m), i) <- timers.zip(mshrs).zipWithIndex) {
      when (m.io.alloc.valid) {
        timer := 1.U
      }.otherwise {
        timer := timer + 1.U
      }
      val enable = m.io.status.valid && m.io.status.bits.will_free
      XSPerfHistogram("mshr_latency_" + Integer.toString(i, 10),
        timer, enable, 0, 300, 10, true, true)
      XSPerfHistogram("mshr_latency_" + Integer.toString(i, 10),
        timer, enable, 300, 1000, 50, true, true)
      XSPerfHistogram("mshr_latency_" + Integer.toString(i, 10),
        timer, enable, 1000, 5000, 200, true, false)
      XSPerfMax("mshr_latency_" + Integer.toString(i, 10), timer, enable)
    }
  }

  val hpm_timers = RegInit(VecInit(Seq.fill(mshrsAll)(0.U(10.W))))
  // TODO: Is the width(4.W) proper here?
  val lmiss = Wire(Vec(mshrsAll, UInt(4.W)))
  for (((hpm_timer, m), i) <- hpm_timers.zip(mshrs).zipWithIndex) {
    when (m.io.alloc.valid) {
      hpm_timer := 1.U
    }.otherwise {
      hpm_timer := hpm_timer + 1.U
    }
    val enable = m.io.status.valid && m.io.status.bits.will_free
    when (enable && hpm_timer > 200.U) {
      lmiss(i) := 1.U
    }.otherwise {
      lmiss(i) := 0.U
    }
  }

  val perfEvents = Seq(
    ("l2_cache_refill", io.resps.rxdat.valid && io.resps.rxdat.respInfo.last),
    ("l2_cache_rd_refill", io.resps.rxdat.valid && io.resps.rxdat.respInfo.last),
    ("l2_cache_wr_refill", false.B),
    ("l2_cache_long_miss", lmiss.reduce(_ + _))
  )
  generatePerfEvent()
}
