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

import org.chipsalliance.cde.config.Parameters
import freechips.rocketchip.tilelink.TLMessages._
import freechips.rocketchip.tilelink.TLPermissions._
import chisel3._
import chisel3.util._
import xscache.coupledL2._
import xscache.coupledL2.prefetch._
import xscache.coupledL2.utils._
import utility._

class ReqEntry(entries: Int = 4)(implicit p: Parameters) extends L2Bundle() {
  val valid    = Bool()
  val rdy      = Bool()
  val task     = new TaskBundle()
  val timer    = UInt(timestampBits.W) // for prefetch controller analysis

  /* blocked by MainPipe
  * [3] by stage1, a same-set entry just fired
  * [2] by stage2
  * [1] by stage3
  * [0] block release flag
  */
  val waitMP  = UInt(4.W)

  /* which MSHR the entry is waiting for
  * We need to compare req.tag AND dirResult.tag (if replacement)
  *
  * There are three occasions that we need to update it
  * (1) when new MSHR is allocated
  * (2) when MSHR finishes replacement(TODO)
  * (3) when MSHR is free
  * */
  val waitMS  = UInt(mshrsAll.W)

  /* buffer_dep_mask[i][j] => entry i should wait entry j
  *   this is used to make sure that same set requests will be sent
  *   to MSHR in order
  */
//  val depMask = Vec(entries, Bool())

}

class ChosenQBundle(idOHWIdth: Int = 2)(implicit p: Parameters) extends L2Bundle {
  val bits = new ReqEntry()
  val idOH = UInt(idOHWIdth.W)
}

class AMergeTask(implicit p: Parameters) extends L2Bundle {
  val idOH = UInt(mshrsAll.W)
  val task = new TaskBundle()
}

class RequestBuffer(flow: Boolean = true, entries: Int = 4)(implicit p: Parameters) extends L2Module {

  val io = IO(new Bundle() {
    val in          = Flipped(DecoupledIO(new TaskBundle))
    val inPending   = Input(Bool())
    val normalReady = Output(Bool())
    val setCandidate = Output(Bool())
    val out         = DecoupledIO(new TaskBundle)
    val mshrInfo  = Vec(mshrsAll, Flipped(ValidIO(new MSHRInfo)))
    val aMergeTask = ValidIO(new AMergeTask)
    val mainPipeBlock = Input(Vec(2, Bool()))
    /* Snoop task from arbiter at stage 2 */
    val taskFromArb_s2 = Flipped(ValidIO(new TaskBundle()))

    /* status of s2 and s3 */
    val pipeStatusVec = Flipped(Vec(2, ValidIO(new PipeStatus)))

    val ATag        = Output(UInt(tagBits.W))
    val ASet        = Output(UInt(setBits.W))

    // when Probe/Release/MSHR enters MainPipe, we need also to block A req
    val s1Entrance = Flipped(ValidIO(new L2Bundle {
      val set = UInt(setBits.W)
    }))

    val pfStatInMSHR = Output(new PfStatInMSHRBundle())
    val hasMergeA = Output(Bool())
  })

  /* ======== Data Structure ======== */

  io.ATag := io.in.bits.tag
  io.ASet := io.in.bits.set

  val buffer = RegInit(VecInit(Seq.fill(entries)(0.U.asTypeOf(new ReqEntry))))
  val issueArb = Module(new TwoLevelRRArbiter(new ReqEntry, entries))
  ArbPerf(issueArb, "issueArb")
  val chosenQ = Module(new Queue(new ChosenQBundle(entries), entries = 1, pipe = true, flow = false))
  val chosenQValid = chosenQ.io.deq.valid

  /* ======== Enchantment ======== */
  val NWay = cacheParams.ways
  // count conflict
  def sameAddr(a: TaskBundle, b: TaskBundle):     Bool = Cat(a.tag, a.set) === Cat(b.tag, b.set)
  def sameAddr(a: TaskBundle, b: MSHRInfo): Bool = Cat(a.tag, a.set) === Cat(b.reqTag, b.set)
  def sameSet (a: TaskBundle, b: TaskBundle):     Bool = a.set === b.set
  def sameSet (a: TaskBundle, b: MSHRInfo): Bool = a.set === b.set
  def addrConflict(a: TaskBundle, s: MSHRInfo): Bool = {
    a.set === s.set && (a.tag === s.reqTag || a.tag === s.metaTag && s.needRelease)
  }
  def conflictMask(a: TaskBundle): UInt = VecInit(io.mshrInfo.map(s =>
    s.valid && addrConflict(a, s.bits) && !s.bits.willFree)).asUInt
  def conflict(a: TaskBundle): Bool = conflictMask(a).orR

  def conflictMaskFromA(a: TaskBundle): UInt =
    conflictMask(a) & VecInit(io.mshrInfo.map(_.bits.fromA)).asUInt

  def latePrefetch(a: TaskBundle): (Bool, UInt, UInt) = {
    val matchVec = VecInit(io.mshrInfo.map(s =>
    s.valid && s.bits.isPrefetch && sameAddr(a, s.bits) && !s.bits.willFree &&
      a.fromA && (a.opcode === AcquireBlock || a.opcode === AcquirePerm)
    ))
    val matched = matchVec.asUInt.orR
    assert(PopCount(matchVec) <= 1.U, "Multiple late prefetch MSHRs matched")
    val matchSrc = Mux1H(matchVec, io.mshrInfo.map(_.bits.reqSource))
    val matchLatency = Mux1H(matchVec, io.mshrInfo.map(_.bits.reqTimer))
    (matched, matchSrc, matchLatency)
  }

  // count ways
//  def countWaysOH(cond: (MSHRInfo => Bool)): UInt = {
//    VecInit(io.mshrInfo.map(s =>
//      Mux(
//        s.valid && cond(s.bits),
//        UIntToOH(s.bits.way, NWay),
//        0.U(NWay.W)
//      )
//    )).reduceTree(_ | _)
//  }

  // other flags
  val in      = io.in.bits
  val full    = Cat(buffer.map(_.valid)).andR

  // incoming Acquire can be merged with late_pf MSHR block
  val mergeAMask = VecInit(io.mshrInfo.map { case s =>
    val mshrInflight = !(s.bits.w_grantlast && s.bits.w_grant)
    s.valid && s.bits.isPrefetch && sameAddr(in, s.bits) && !s.bits.dirHit && mshrInflight &&
      in.fromA && (in.opcode === AcquireBlock || in.opcode === AcquirePerm) && !s.bits.mergeA && !(in.param === NtoT && s.bits.param === NtoB)
  }).asUInt
  val mergeA = mergeAMask.orR
  assert(!mergeA || PopCount(mergeAMask) <= 1.U, "RequestBuffer: mergeAMask must be one-hot when mergeA is asserted")
  io.aMergeTask.valid := io.in.valid && !io.inPending && mergeA
  io.aMergeTask.bits.idOH := mergeAMask
  io.aMergeTask.bits.task := in

  /*
   noFreeWay check: s2 + s3 + mshrs >= ways(L2)
   */
  // Count a preview for S1 admission, but carry only executed requests into S3.
  val occupied_s2 = io.pipeStatusVec(0).valid
  def occupiedWays(set: UInt): Seq[Bool] = {
    val task_s2 = io.taskFromArb_s2
    val sameSet_s2 = occupied_s2 && task_s2.bits.fromA && !task_s2.bits.mshrTask && task_s2.bits.set === set
    val sameSet_s3 = RegNext(task_s2.valid && task_s2.bits.fromA && !task_s2.bits.mshrTask) &&
      RegEnable(task_s2.bits.set, task_s2.valid) === set
    io.mshrInfo.map(s => s.valid && s.bits.set === set && s.bits.fromA) :+ sameSet_s2 :+ sameSet_s3
  }
  def noFreeWay(task: TaskBundle): Bool = PopCount(occupiedWays(task.set)) >= NWay.U

  // The incoming set arrives after the A/prefetch mux. Compute only the required
  // threshold on this path, without carrying a binary sum through the whole tree.
  // Result k means that at least k entries in this subtree match.
  def wayThresholds(matches: Seq[Bool]): Seq[Bool] = {
    if (matches.size == 1) Seq(true.B, matches.head)
    else {
      val (lo, hi) = matches.splitAt(matches.size / 2)
      val left = wayThresholds(lo)
      val right = wayThresholds(hi)
      (0 to math.min(matches.size, NWay)).map { k =>
        val splits = math.max(0, k - hi.size) to math.min(k, lo.size)
        VecInit(splits.map(i => left(i) && right(k - i))).asUInt.orR
      }
    }
  }
  val incomingWays = occupiedWays(in.set)
  val noFreeWayIn = if (incomingWays.size < NWay) false.B else wayThresholds(incomingWays)(NWay)

  val pfThrottleByMSHR = RegNext(PopCount(io.pipeStatusVec.map(_.valid) ++ io.mshrInfo.map(_.valid)) >= (mshrsAll - 3).U)

  // prefetch valve: once the buffer is mostly occupied, stop admitting prefetch
  // requests so a demand request always finds a free entry; input-side only,
  // entries already inside must stay issuable or a full prefetch buffer deadlocks
  // threshold 3 loses badly on mcf (+10% CPI on mcf_6753): prefetch occupies
  // 3 of 4 entries and starves latency-sensitive demand; 2 is the sweet spot
  val pfOccThreshold = 2
  val pfThrottleByOcc = PopCount(buffer.map(_.valid)) >= pfOccThreshold.U

  def isPrefetchTask(task: TaskBundle): Bool = task.fromA && task.opcode === Hint
  def prefetchBlocked(task: TaskBundle): Bool = isPrefetchTask(task) && (pfThrottleByMSHR || pfThrottleByOcc)
  def prefetchBlockedByMSHR(task: TaskBundle): Bool = isPrefetchTask(task) && pfThrottleByMSHR

  // flow not allowed when full, or entries might starve
  // A mergeable prefetch MSHR still awaits Grant data, so conflict(in) also
  // holds its preview here for a confirmed retry.
  val canFlow = flow.B && !full && !conflict(in) && !chosenQValid &&
    !Cat(io.mainPipeBlock).orR && !noFreeWayIn && !prefetchBlocked(in)
  val doFlow  = canFlow && io.out.ready

  //  val depMask    = buffer.map(e => e.valid && sameAddr(io.in.bits, e.task))
  // remove duplicate prefetch if same-addr A req in MSHR or ReqBuf
  val isPrefetch = in.fromA && in.opcode === Hint
  val dupMask    = VecInit(
    io.mshrInfo.map(s =>
      s.valid && s.bits.isAcqOrPrefetch && sameAddr(in, s.bits)) ++
    buffer.map(e =>
      e.valid && sameAddr(in, e.task)
    )
  )
  val dup        = isPrefetch && dupMask.asUInt.orR
  val dupHitSrc = ParallelPriorityMux(dupMask,
    io.mshrInfo.map(_.bits.reqSource) ++ buffer.map(_.task.reqSource)
  )

  // statistics io
  val latePrefetchRes = latePrefetch(in) // demand request hit entry of pf
  io.pfStatInMSHR.hitPf := latePrefetchRes._1 && io.in.valid && !sameAddr(in, RegNext(in))
  io.pfStatInMSHR.hitPfReqSrc := latePrefetchRes._2
  io.pfStatInMSHR.hitPfLatency := latePrefetchRes._3
  io.pfStatInMSHR.pfLate := io.in.valid && dup
  io.pfStatInMSHR.pfLateReqSrc := io.in.bits.reqSource
  io.pfStatInMSHR.pfLateHitReqSrc := dupHitSrc
  io.hasMergeA := mergeA && io.in.valid && !sameAddr(in, RegNext(in))

  //!! TODO: we can also remove those that duplicate with mainPipe

  /* ======== Alloc ======== */
  // canFlow already requires a free slot. Only a pending preview must issue immediately.
  io.normalReady := (!full && !prefetchBlocked(in)) || mergeA || dup
  io.in.ready := Mux(io.inPending, doFlow, io.normalReady)

  val insertOH = MaskToOH(buffer.map(!_.valid))
  val prepareAlloc = !full && io.in.valid && !io.inPending && !prefetchBlocked(in)
  val alloc = prepareAlloc && !doFlow && !dup && !mergeA
  val issuable = buffer.map(e => e.valid && e.rdy && !prefetchBlockedByMSHR(e.task))
  val cancel = !Mux1H(chosenQ.io.deq.bits.idOH, issuable)
  val issueChosen = chosenQValid && !cancel
  buffer.zip(insertOH.asBools).foreach { case (entry, sel) =>
    // Prepare only the free slot's dependency bits in parallel with flow, merge
    // and duplicate detection. They are ignored until a real allocation sets valid.
    when(prepareAlloc && sel) {
      // A canceled preview can prevent flow this cycle but creates no future dependency.
      val waitForS2 = io.mainPipeBlock(0) && io.taskFromArb_s2.valid
      val mpBlock = waitForS2 || io.mainPipeBlock(1)
      // Allocation excludes flow. Only a queued A can have issued alongside it.
      val pipeBlockOut = issueChosen && io.out.ready && sameSet(in, chosenQ.io.deq.bits.bits.task)
      val probeBlock   = io.s1Entrance.valid && io.s1Entrance.bits.set === in.set // wait for same-addr req to enter MSHR
      val s1Block      = pipeBlockOut || probeBlock

      // when Addr-Conflict / Same-Addr-Dependent / MainPipe-Block / noFreeWay-in-Set, entry not ready
      entry.rdy     := !conflict(in) && !mpBlock && !s1Block && !noFreeWayIn
      entry.waitMP  := Cat(
        s1Block,
        waitForS2,
        io.mainPipeBlock(1),
        0.U(1.W))
      entry.waitMS  := conflictMask(in)
    }
    when(alloc && sel) {
      entry.valid   := true.B
      entry.task    := io.in.bits
      entry.timer   := 1.U
      assert(PopCount(conflictMaskFromA(in)) <= 2.U)
    }
  }

  /* ======== Issue ======== */
  issueArb.io.in.zipWithIndex.foreach { case (in, i) =>
    in.valid := issuable(i)
    in.bits  := buffer(i)
  }

  /* ======== chosenQ enq ======== */
  // once fired at issueArb, it is ok to enter MainPipe without conflict
  // however, it may be blocked for other reasons such as high-prior reqs or MSHRFull
  // in such case, we need a place to save it
  chosenQ.io.enq.valid := issueArb.io.out.valid
  chosenQ.io.enq.bits.bits := issueArb.io.out.bits
  chosenQ.io.enq.bits.idOH := issueArb.io.chosenOH
  issueArb.io.out.ready := chosenQ.io.enq.ready

  /* ======== Update rdy and masks ======== */
  buffer.zipWithIndex.foreach { case (e, i) =>
    when(e.valid) {
      e.timer := e.timer + 1.U

      val waitMSUpdate  = WireInit(e.waitMS)
//      val depMaskUpdate = WireInit(e.depMask)

      // when mshr will_free, clear it in other reqs' waitMS
      val willFreeMask = VecInit(io.mshrInfo.map(s => s.valid && s.bits.willFree)).asUInt
      waitMSUpdate  := e.waitMS  & (~willFreeMask).asUInt

      // Initially,
      //    waitMP(2) = s2 blocking, wait 2 cycles
      //    waitMP(1) = s3 blocking, wait 1 cycle
      // Now that we shift right waitMP every cycle
      //    so when waitMP(1) is 0 and waitMP(0) is 1, desired cycleCnt reached
      //    we recalculate waitMS and occWays, overriding old mask
      //    to take new allocated MSHR into account
      e.waitMP := e.waitMP >> 1
      when(e.waitMP(1) === 0.U && e.waitMP(0) === 1.U) {
        waitMSUpdate  := conflictMask(e.task)
      }

      // when request is sent, clear it in other reqs' depMask
//      when(io.out.fire && !canFlow) {
//        depMaskUpdate(chosenQ.io.deq.bits.id) := false.B
//      }

      // set waitMP if fired-s1-req is the same set
      val s1A_Block = io.out.fire && sameSet(e.task, io.out.bits)
      val s1B_Block = io.s1Entrance.valid && io.s1Entrance.bits.set === e.task.set
      val s1_Block  = s1A_Block || s1B_Block
      when(s1_Block) {
        e.waitMP := (e.waitMP >> 1) | "b0100".U // fired-req at s2 next cycle
      }

      // update info
      e.waitMS  := waitMSUpdate
//      e.depMask := depMaskUpdate
      e.rdy     := !waitMSUpdate.orR && !e.waitMP && !s1_Block && !noFreeWay(e.task)
    }
  }

  /* ======== Output ======== */
  // when entry.rdy is no longer true,
  // we cancel req in chosenQ, with the entry still held in buffer to issue later
  chosenQ.io.deq.ready := io.out.ready || cancel
  // The set mux has a candidate before the conflict and free-way checks complete.
  io.setCandidate := chosenQValid || (flow.B && io.in.valid)
  io.out.valid := issueChosen || io.in.valid && canFlow
  io.out.bits := {
    if (!flow) chosenQ.io.deq.bits.bits.task
    else Mux(chosenQValid, chosenQ.io.deq.bits.bits.task, io.in.bits)
  }

  buffer.zip(chosenQ.io.deq.bits.idOH.asBools).foreach {
    case (e, y) =>
      when(chosenQ.io.deq.fire && y && !cancel) {
        e.valid := false.B
      }
  }

  io.pfStatInMSHR.pfReleaseFromReqBuffer := chosenQ.io.deq.fire && !cancel &&
    Mux1H(chosenQ.io.deq.bits.idOH, buffer.map(e => e.task.fromA && e.task.opcode === Hint))
  io.pfStatInMSHR.reqBufferPfReqSrc := Mux1H(chosenQ.io.deq.bits.idOH, buffer.map(e => e.task.reqSource))
  io.pfStatInMSHR.reqBufferHoldLatency := Mux1H(chosenQ.io.deq.bits.idOH, buffer.map(e => e.timer))

  // for Dir to choose a free way
  io.out.bits.wayMask := Fill(cacheParams.ways, 1.U(1.W))

  // add XSPerf to see how many cycles the req is held in Buffer
  if(cacheParams.enablePerf) {
    XSPerfAccumulate("drop_prefetch", io.in.valid && dup)
    if(flow){
      XSPerfAccumulate("req_buffer_flow", io.in.valid && doFlow)
    }
    XSPerfAccumulate("req_buffer_alloc", alloc)
    XSPerfAccumulate("req_buffer_full", full)
    XSPerfAccumulate("recv_prefetch", io.in.fire && isPrefetch)
    XSPerfAccumulate("recv_normal", io.in.fire && !isPrefetch)
    XSPerfAccumulate("chosenQ_cancel", chosenQValid && cancel)
    XSPerfAccumulate("req_buffer_mergeA", io.hasMergeA)
    XSPerfAccumulate("req_buffer_pf_block_occ", io.in.valid && isPrefetchTask(in) && pfThrottleByOcc)
    // TODO: count conflict
    for(i <- 0 until entries){
      val cntEnable = PopCount(buffer.map(_.valid)) === i.U
      XSPerfAccumulate(s"req_buffer_util_$i", cntEnable)
    }
    val bufferTimer = RegInit(VecInit(Seq.fill(entries)(0.U(16.W))))
    buffer zip bufferTimer map {
      case (e, t) =>
        when(e.valid) { t := t + 1.U }
        when(RegNext(RegNext(e.valid) && !e.valid)) { t := 0.U }
        assert(t < 20000.U, "ReqBuf Leak")

        val enable = RegNext(e.valid) && !e.valid
        XSPerfHistogram("reqBuf_timer", t, enable, 0, 20, 1, right_strict = true)
        XSPerfHistogram("reqBuf_timer", t, enable, 20, 400, 20, left_strict = true)
        XSPerfMax("max_reqBuf_timer", t, enable)

        // assert !(all entries occupied for 100 cycles)
    }
  }
}
