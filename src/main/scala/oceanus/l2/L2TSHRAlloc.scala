package oceanus.l2

import chisel3._
import chisel3.util._
import utility._
import oceanus.chi.bundle._
import oceanus.compactchi._
import oceanus.l2._
import oceanus.l2.L2Common._
import oceanus.l2.L2Directory._
import oceanus.l2.L2DataStorage._
import oceanus.l2.tshr._
import org.chipsalliance.cde.config.Parameters
import freechips.rocketchip.util.SeqBoolBitwiseOps
import freechips.rocketchip.util.SeqToAugmentedSeq
import oceanus.compactchi.CCHIOpcode._


class L2TSHRTarget extends Bundle {
  val EVT = Bool()
  val SNP = Bool()
  val EVB = Bool()
  val REQ = Bool()
}

object L2TSHRTarget {
  def empty = {
    val t = Wire(new L2TSHRTarget)
    t.EVT := false.B
    t.SNP := false.B
    t.EVB := false.B
    t.REQ := false.B
    t
  }
  def asEVT = {
    val t = WireInit(empty)
    t.EVT := true.B
    t
  }
  def asSNP = {
    val t = WireInit(empty)
    t.SNP := true.B
    t
  }
  def asEVB = {
    val t = WireInit(empty)
    t.EVB := true.B
    t
  }
  def asREQ = {
    val t = WireInit(empty)
    t.REQ := true.B
    t
  }
}

// -- Allocation target channel types, with parameterized preferring priority.
//    The greater value, the higher priority.
case class L2TSHRAllocTarget(val name: String, val priority: Int) // Allocation Target

object L2TSHRAllocTarget {
  val EVT = L2TSHRAllocTarget("EVT", 3)
  val SNP = L2TSHRAllocTarget("SNP", 2)
  val EVB = L2TSHRAllocTarget("EVB", 1)
  val REQ = L2TSHRAllocTarget("REQ", 0)
}
// ----------------------------------------------------------------

// --- Reservation target operation types
case class L2TSHRResvTarget(val name: String) // Reservation Target

object L2TSHRResvTarget {
  val L1EVT = L2TSHRResvTarget("L1EVT")
  val L2EVB = L2TSHRResvTarget("L2EVB")
  val L3SNP = L2TSHRResvTarget("L3SNP")
}
// ----------------------------------------------------------------

class L2TSHRAllocConfig(val cluster: Seq[Seq[L2TSHRAllocTarget]], 
                        val resv: Seq[(Int, L2TSHRResvTarget)],
                        val clusterRRArb: Boolean = false)
(implicit val p: Parameters) extends HasL2Params {
  // cluster: allocation clusters, each entry is a sequence of allocation targets that belong to the same cluster
  // resv: reservation configuration, each entry is a tuple of (target index, reservation target)
  // clusterRRArb: whether use the RR Arbiter or Fixed Priority Aribter inner an allocation cluster
  require(cluster.nonEmpty, "Cluster config should not be empty")
  cluster.foreach(c => require(c.nonEmpty, s"Each cluster should have at least one allocation target, current: ${cluster}"))
  require(cluster.flatten.size == cluster.flatten.toSet.size, s"Allocation Targets should be unique, current: ${cluster}")
  require(cluster.flatten.size == 4, s"All Allocation Targets should be covered, current: ${cluster}")
  require(resv.size == resv.map(_._1).toSet.size, s"Reservation Targets should be unique, current: ${resv}")
  resv.map(_._1).foreach(i => require(i < paramL2.mshrSize, s"Reservation target index out of bounds (mshrSize = ${paramL2.mshrSize}), current: ${resv}"))
}

object L2TSHRAlloc {

  class PathFromTSHR(implicit val p: Parameters) extends Bundle with HasL2Params {
    val paddr = UInt(paramL2.physicalAddrWidth.W)
    val busy = new L2TSHRTarget
  }

  class PathToTSHR(implicit val p: Parameters) extends Bundle with HasL2Params {
    val paddr = UInt(paramL2.physicalAddrWidth.W)
    val alloc = new L2TSHRTarget
    val reuse = new L2TSHRTarget
  }

  class PathFromTSHRCtrl(implicit val p: Parameters) extends Bundle with HasL2Params {
    val RXEVT = Flipped(Decoupled(new FlitEVT))
    val RXSNP = Flipped(Decoupled(new CHIBundleSNP))
    val RXEVB = Flipped(Decoupled(new L2VPipeREQ.FlitEVB))
    val RXREQ = Flipped(Decoupled(new FlitREQ))
  }
}

class L2TSHRAlloc(val config: L2TSHRAllocConfig)(implicit val p: Parameters) extends Module with HasL2Params {

  val clusterCount = config.cluster.size
  val clusterName = config.cluster.zipWithIndex.map { case (cluster, idx) => s"cluster_${idx}_${cluster.map(_.name).mkString("_")}" }

  val io = IO(new Bundle {

    val fromTSHR = Flipped(Vec(paramL2.mshrSize, Valid(new L2TSHRAlloc.PathFromTSHR)))
    val toTSHR = Output(Vec(paramL2.mshrSize, new L2TSHRAlloc.PathToTSHR))

    val fromTSHRCtrl = new L2TSHRAlloc.PathFromTSHRCtrl
  })

  // -- The unified cluster bundle type to connect different channels into the same target Arbiter
  class ClusterBundle extends Bundle {
    val paddr = UInt((paramL2.physicalAddrWidth).W)
    val opcode = UInt(Seq(io.fromTSHRCtrl.RXEVT.bits.Opcode.getWidth, io.fromTSHRCtrl.RXSNP.bits.Opcode.get.getWidth, io.fromTSHRCtrl.RXREQ.bits.Opcode.getWidth).max.W)
    val target = new L2TSHRTarget
  }
  // ----------------------------------------------------------------

  // -- ClusterBundle wire instances that connect the actual channel input
  val preclusterRXEVT = Wire(Decoupled(new ClusterBundle))
  preclusterRXEVT.valid := io.fromTSHRCtrl.RXEVT.valid
  preclusterRXEVT.bits.paddr := io.fromTSHRCtrl.RXEVT.bits.Addr
  preclusterRXEVT.bits.opcode := io.fromTSHRCtrl.RXEVT.bits.Opcode
  preclusterRXEVT.bits.target := L2TSHRTarget.asEVT
  io.fromTSHRCtrl.RXEVT.ready := preclusterRXEVT.ready

  val preclusterRXSNP = Wire(Decoupled(new ClusterBundle))
  preclusterRXSNP.valid := io.fromTSHRCtrl.RXSNP.valid
  preclusterRXSNP.bits.paddr := io.fromTSHRCtrl.RXSNP.bits.Addr.get << 3
  preclusterRXSNP.bits.opcode := io.fromTSHRCtrl.RXSNP.bits.Opcode.get
  preclusterRXSNP.bits.target := L2TSHRTarget.asSNP
  io.fromTSHRCtrl.RXSNP.ready := preclusterRXSNP.ready

  val preclusterRXEVB = Wire(Decoupled(new ClusterBundle))
  preclusterRXEVB.valid := io.fromTSHRCtrl.RXEVB.valid
  preclusterRXEVB.bits.paddr := io.fromTSHRCtrl.RXEVB.bits.Addr
  preclusterRXEVB.bits.opcode := 0.U
  preclusterRXEVB.bits.target := L2TSHRTarget.asEVB
  io.fromTSHRCtrl.RXEVB.ready := preclusterRXEVB.ready

  val preclusterRXREQ = Wire(Decoupled(new ClusterBundle))
  preclusterRXREQ.valid := io.fromTSHRCtrl.RXREQ.valid
  preclusterRXREQ.bits.paddr := io.fromTSHRCtrl.RXREQ.bits.Addr
  preclusterRXREQ.bits.opcode := io.fromTSHRCtrl.RXREQ.bits.Opcode
  preclusterRXREQ.bits.target := L2TSHRTarget.asREQ
  io.fromTSHRCtrl.RXREQ.ready := preclusterRXREQ.ready
  // ----------------------------------------------------------------

  val postcluster = Wire(Vec(clusterCount, Decoupled(new ClusterBundle)))

  config.cluster.zipWithIndex.map { case (cluster, idx) => {

    val clustered = cluster.sortWith(_.priority > _.priority).map { _ match {
      case L2TSHRAllocTarget.EVT => preclusterRXEVT
      case L2TSHRAllocTarget.SNP => preclusterRXSNP
      case L2TSHRAllocTarget.EVB => preclusterRXEVB
      case L2TSHRAllocTarget.REQ => preclusterRXREQ
      case _ => { 
        require(false, "Illegal Allocation Target in cluster config")
        preclusterRXEVT // unused
      }
    }}

    if (cluster.size > 1) {
      if (config.clusterRRArb)
        fastArb(clustered, postcluster(idx), Some(s"${clusterName(idx)}"))
      else
        arb(clustered, postcluster(idx), Some(s"${clusterName(idx)}"))
    } else if (cluster.size == 1) {
      postcluster(idx) <> clustered.head
    } else {
      postcluster(idx).valid := false.B
      postcluster(idx).bits := 0.U.asTypeOf(postcluster(idx).bits)
    }
  }}

  val postcluster_isL1EVT = postcluster.map(p => p.bits.target.EVT)
  val postcluster_isL2EVB = postcluster.map(p => p.bits.target.EVB)
  val postcluster_isL3SNP = postcluster.map(p => p.bits.target.SNP)

  val postcluster_paddr_match_mat = Wire(Vec(clusterCount, Vec(clusterCount, Bool())))
  (0 until clusterCount).foreach (c1Idx => 
    (0 until clusterCount).foreach (c2Idx =>
      postcluster_paddr_match_mat(c1Idx)(c2Idx) := {
        if (c1Idx > c2Idx) postcluster(c1Idx).bits.paddr === postcluster(c2Idx).bits.paddr
        else if (c1Idx < c2Idx) postcluster_paddr_match_mat(c2Idx)(c1Idx)
        else true.B
  }))

  val paddr_hit_vec = postcluster.map(p => io.fromTSHR.map(t => t.valid && p.valid && (t.bits.paddr >> 6) === (p.bits.paddr >> 6)))
  val paddr_hit_any = paddr_hit_vec.map(ParallelOR(_))

  paddr_hit_vec.zipWithIndex.foreach { case (hit, idx) =>
    assert(PopCount(hit) <= 1.U, s"Multiple TSHRs hit the same post-cluster PA at ${clusterName(idx)}")
  }

  // -- Allocation and Reuse vector generations
  val alloc_vec = Wire(Vec(clusterCount, Vec(io.fromTSHR.length, Bool())))
  val reuse_vec = Wire(Vec(clusterCount, Vec(io.fromTSHR.length, Bool())))

  // Reservation rule: whether TSHR tIdx accepts cluster cIdx's allocation target
  val resv_allow = (0 until clusterCount).map(cIdx => io.fromTSHR.zipWithIndex.map { case (_, tIdx) =>
    config.resv.find(_._1 == tIdx) match {
      case Some((_, L2TSHRResvTarget.L1EVT)) => postcluster_isL1EVT(cIdx)
      case Some((_, L2TSHRResvTarget.L2EVB)) => postcluster_isL2EVB(cIdx)
      case Some((_, L2TSHRResvTarget.L3SNP)) => postcluster_isL3SNP(cIdx)
      case Some(_) => {
        require(false, "Illegal Allocation Reservation in cluster config")
        false.B // unused
      }
      case None => true.B
    }
  })

  // Only SNP/EVT work can occupy a host reserved against EVB. Stop refilling
  // its SNP RBE while the victim waits, so accepted work can drain normally.
  // Check the FIFO head before arbitration (EVT can hide it), and drop the
  // hold immediately on ejection or loss of the last legal EVB destination.
  private val evbExcluded = config.resv.collect {
    case (idx, target) if target != L2TSHRResvTarget.L2EVB => idx
  }.toSet
  private val evbHasFreeSlot = io.fromTSHR.indices.filterNot(evbExcluded).map(i =>
    !io.fromTSHR(i).valid).foldLeft(false.B)(_ || _)
  private val drainForEvb = io.fromTSHR.zipWithIndex.map { case (t, i) =>
    if (evbExcluded(i)) preclusterRXEVB.valid && evbHasFreeSlot && t.valid &&
      (t.bits.paddr >> 6) === (preclusterRXEVB.bits.paddr >> 6)
    else false.B
  }

  // Reuse candidate vector conditions:
  //  - PA hit on the active TSHR
  //  - REQ and EVB targets must be reservation-admitted, preventing HN-dependent
  //    operations from converting another class's reserved TSHR into a long-lived waiter
  //  - SNP and upstream EVT reuse stays reservation-exempt for snoop nesting and
  //    upstream writeback/snoop ordering, which complete through local/upstream progress
  //  - Channel receivable (non-busy) by the active TSHR
  val can_reuse_vec = (0 until clusterCount).map(cIdx => io.fromTSHR.zipWithIndex.map { case (t, tIdx) =>
    paddr_hit_vec(cIdx)(tIdx) && (resv_allow(cIdx)(tIdx) || postcluster(cIdx).bits.target.SNP || postcluster(cIdx).bits.target.EVT) && (
      !t.bits.busy.EVT && postcluster(cIdx).bits.target.EVT ||
      !t.bits.busy.SNP && postcluster(cIdx).bits.target.SNP && !drainForEvb(tIdx) ||
      !t.bits.busy.REQ && postcluster(cIdx).bits.target.REQ ||
      !t.bits.busy.EVB && postcluster(cIdx).bits.target.EVB)
  })

  val reuseSelectVec = can_reuse_vec.map(candidates =>
    L2Common.parallelFirstOne(VecInit(candidates).asUInt)._1)

  // Each mask bit denotes a TSHR index. Reservation permissions also apply to
  // same-cycle merges, even for targets that may reuse an active reserved slot.
  val freeSlotMask = ~VecInit(io.fromTSHR.map(_.valid)).asUInt
  val reservationAllowMask = resv_allow.map(allowed => VecInit(allowed).asUInt)
  val eligibleFreeSlotMask = reservationAllowMask.map(_ & freeSlotMask)
  val allocationReady = Wire(Vec(clusterCount, Bool()))

  // At elaboration, consider both possible outcomes of each earlier cluster:
  // it consumes a new slot, or it leaves the free set unchanged. With four
  // targets there are at most eight such cases entering the last cluster.
  // Only the case selectors depend on address hits; the priority encoders do not.
  private case class SlotOwner(cluster: Int, slotOH: UInt)
  private case class AllocationCase(selected: Bool, claimedMask: UInt, owners: Seq[SlotOwner])
  private case class GrantChoice(selected: Bool, slotOH: UInt, available: Bool)

  private val initialCase = AllocationCase(true.B, 0.U(io.fromTSHR.length.W), Seq.empty)
  postcluster.indices.foldLeft(Seq(initialCase)) { (cases, cluster) =>
    val requestValid = postcluster(cluster).valid
    val activeMiss = requestValid && !paddr_hit_any(cluster)

    val (grantChoices, nextCases) = cases.map { prior =>
      // Only the first allocation for an address owns a slot. A merge does
      // not add another owner, so at most one comparison can match in the
      // selected case. An illegal merge must stall rather than try a free slot.
      val ownerMatches = prior.owners.map(owner => postcluster_paddr_match_mat(cluster)(owner.cluster))
      val mustMerge = ownerMatches.foldLeft(false.B)(_ || _)
      val mergeChoices = prior.owners.zip(ownerMatches).map { case (owner, sameAddress) =>
        val permittedOwnerOH = owner.slotOH & reservationAllowMask(cluster)
        GrantChoice(prior.selected && requestValid && sameAddress, permittedOwnerOH, permittedOwnerOH.orR)
      }

      val remainingSlotMask = eligibleFreeSlotMask(cluster) & ~prior.claimedMask
      val firstFreeSlotOH = L2Common.parallelFirstOne(remainingSlotMask)._1
      val selectFresh = activeMiss && !mustMerge
      val hasFreeSlot = remainingSlotMask.orR
      val freshChoice = GrantChoice(prior.selected && selectFresh, firstFreeSlotOH, hasFreeSlot)

      // Reuse, a stall, and a same-address merge all leave the next cluster's
      // free slots unchanged. Only a successful fresh allocation consumes one.
      val takesNewSlot = selectFresh && hasFreeSlot
      val unchanged = prior.copy(selected = prior.selected && !takesNewSlot)
      val claimed = AllocationCase(prior.selected && takesNewSlot, prior.claimedMask | firstFreeSlotOH,
        prior.owners :+ SlotOwner(cluster, firstFreeSlotOH))
      (freshChoice +: mergeChoices, Seq(unchanged, claimed))
    }.unzip

    // ParallelMux gates even a single choice, so an idle or reusing first
    // cluster never grants the speculative winner. Ready bypasses the encoder.
    val choices = grantChoices.flatten
    val selected = choices.map(_.selected)
    val allocationSlotOH = ParallelMux(selected, choices.map(_.slotOH))
    alloc_vec(cluster) := VecInit(allocationSlotOH.asBools)
    allocationReady(cluster) := ParallelMux(selected, choices.map(_.available))
    assert(PopCount(alloc_vec(cluster)) <= 1.U, s"Multiple TSHR allocation on ${clusterName(cluster)}")
    nextCases.flatten
  }

  // Reuse vector conditions:
  //  - The TSHR was the candidate
  //  - Not masked by other better reuse candidate
  reuse_vec.zipWithIndex.foreach { case (reuse_vec, cIdx) =>
    reuse_vec.zipWithIndex.foreach { case (reuse, tIdx) =>
      reuse := reuseSelectVec(cIdx)(tIdx) }
    assert(PopCount(reuse_vec) <= 1.U, s"Multiple TSHR reuse on ${clusterName(cIdx)}")
  }

  val alloc_any = alloc_vec.map(_.asUInt.orR)
  val reuse_any = reuse_vec.map(_.asUInt.orR)

  alloc_any.zip(reuse_any).zipWithIndex.foreach { case ((a, r), cIdx) =>
    assert(!a || !r, s"Both allocating and reusing TSHRs on ${clusterName(cIdx)}")
  }
  // ----------------------------------------------------------------

  postcluster.zipWithIndex.foreach { case (p, cIdx) =>
    p.ready := allocationReady(cIdx) || ParallelOR(can_reuse_vec(cIdx))
    assert(p.ready === (alloc_any(cIdx) || reuse_any(cIdx)))
  }

  config.cluster.zipWithIndex.foreach { case (cluster, cIdx) => {
    cluster.foreach { _ match {
      case L2TSHRAllocTarget.EVT => {
        io.toTSHR.map(_.alloc).zip(alloc_vec(cIdx)).foreach(t => t._1.EVT := t._2 && postcluster(cIdx).bits.target.EVT)
        io.toTSHR.map(_.reuse).zip(reuse_vec(cIdx)).foreach(t => t._1.EVT := t._2 && postcluster(cIdx).bits.target.EVT)
      }
      case L2TSHRAllocTarget.SNP => {
        io.toTSHR.map(_.alloc).zip(alloc_vec(cIdx)).foreach(t => t._1.SNP := t._2 && postcluster(cIdx).bits.target.SNP)
        io.toTSHR.map(_.reuse).zip(reuse_vec(cIdx)).foreach(t => t._1.SNP := t._2 && postcluster(cIdx).bits.target.SNP)
      }
      case L2TSHRAllocTarget.EVB => {
        io.toTSHR.map(_.alloc).zip(alloc_vec(cIdx)).foreach(t => t._1.EVB := t._2 && postcluster(cIdx).bits.target.EVB)
        io.toTSHR.map(_.reuse).zip(reuse_vec(cIdx)).foreach(t => t._1.EVB := t._2 && postcluster(cIdx).bits.target.EVB)
      }
      case L2TSHRAllocTarget.REQ => {
        io.toTSHR.map(_.alloc).zip(alloc_vec(cIdx)).foreach(t => t._1.REQ := t._2 && postcluster(cIdx).bits.target.REQ)
        io.toTSHR.map(_.reuse).zip(reuse_vec(cIdx)).foreach(t => t._1.REQ := t._2 && postcluster(cIdx).bits.target.REQ)
      }
      case _ => {}
  }}}}

  assert((PopCount(io.toTSHR.map(_.alloc).asUInt) + PopCount(io.toTSHR.map(_.reuse).asUInt)) <= clusterCount.U, 
    "Allocated and reused TSHRs more than cluster count")

  assert(PopCount(io.toTSHR.map(_.alloc.EVT).asUInt) <= 1.U, "Multiple TSHR allocated for EVT within 1 cycle")
  assert(PopCount(io.toTSHR.map(_.alloc.SNP).asUInt) <= 1.U, "Multiple TSHR allocated for SNP within 1 cycle")
  assert(PopCount(io.toTSHR.map(_.alloc.EVB).asUInt) <= 1.U, "Multiple TSHR allocated for EVB within 1 cycle")
  assert(PopCount(io.toTSHR.map(_.alloc.REQ).asUInt) <= 1.U, "Multiple TSHR allocated for REQ within 1 cycle")
  assert(PopCount(io.toTSHR.map(_.reuse.EVT).asUInt) <= 1.U, "Multiple TSHR reused for EVT within 1 cycle")
  assert(PopCount(io.toTSHR.map(_.reuse.SNP).asUInt) <= 1.U, "Multiple TSHR reused for SNP within 1 cycle")
  assert(PopCount(io.toTSHR.map(_.reuse.EVB).asUInt) <= 1.U, "Multiple TSHR reused for EVB within 1 cycle")
  assert(PopCount(io.toTSHR.map(_.reuse.REQ).asUInt) <= 1.U, "Multiple TSHR reused for REQ within 1 cycle")

  io.toTSHR.zipWithIndex.foreach { case (t, tIdx) =>
    t.paddr := ParallelMux(alloc_vec.map(_(tIdx)).zip(reuse_vec.map(_(tIdx))).zipWithIndex.map { 
      case ((alloc, reuse), cIdx) => {
        (alloc, postcluster(cIdx).bits.paddr, cIdx) /*'paddr' output valid only on allocation*/ 
    }}.map { case (en, paddr, cIdx) => {
      assert(!en || paddr === t.paddr, s"Disrupted PA output to TSHR ${tIdx} on ${clusterName(cIdx)}")
      (en, paddr)
    }}
  )}

  
  // -- Performance counters
  val perf_stallCycleCnt_EVT = RegInit(0.U(32.W))
  val perf_stallCycleCnt_SNP = RegInit(0.U(32.W))
  val perf_stallCycleCnt_EVB = RegInit(0.U(32.W))
  val perf_stallCycleCnt_REQ = RegInit(0.U(32.W))
  when (io.fromTSHRCtrl.RXEVT.fire) {
    perf_stallCycleCnt_EVT := 0.U
  }.elsewhen (io.fromTSHRCtrl.RXEVT.valid && !io.fromTSHRCtrl.RXEVT.ready) {
    perf_stallCycleCnt_EVT := perf_stallCycleCnt_EVT + 1.U
  }
  when (io.fromTSHRCtrl.RXSNP.fire) {
    perf_stallCycleCnt_SNP := 0.U
  }.elsewhen (io.fromTSHRCtrl.RXSNP.valid && !io.fromTSHRCtrl.RXSNP.ready) {
    perf_stallCycleCnt_SNP := perf_stallCycleCnt_SNP + 1.U
  }
  when (io.fromTSHRCtrl.RXEVB.fire) {
    perf_stallCycleCnt_EVB := 0.U
  }.elsewhen (io.fromTSHRCtrl.RXEVB.valid && !io.fromTSHRCtrl.RXEVB.ready) {
    perf_stallCycleCnt_EVB := perf_stallCycleCnt_EVB + 1.U
  }
  when (io.fromTSHRCtrl.RXREQ.fire) {
    perf_stallCycleCnt_REQ := 0.U
  }.elsewhen (io.fromTSHRCtrl.RXREQ.valid && !io.fromTSHRCtrl.RXREQ.ready) {
    perf_stallCycleCnt_REQ := perf_stallCycleCnt_REQ + 1.U
  }

  XSPerfAccumulate("L2TSHRAlloc_alloc_EVT", io.toTSHR.map(_.alloc.EVT).asUInt.orR)
  XSPerfAccumulate("L2TSHRAlloc_alloc_SNP", io.toTSHR.map(_.alloc.SNP).asUInt.orR)
  XSPerfAccumulate("L2TSHRAlloc_alloc_EVB", io.toTSHR.map(_.alloc.EVB).asUInt.orR)
  XSPerfAccumulate("L2TSHRAlloc_alloc_REQ", io.toTSHR.map(_.alloc.REQ).asUInt.orR)
  XSPerfAccumulate("L2TSHRAlloc_reuse_EVT", io.toTSHR.map(_.reuse.EVT).asUInt.orR)
  XSPerfAccumulate("L2TSHRAlloc_reuse_SNP", io.toTSHR.map(_.reuse.SNP).asUInt.orR)
  XSPerfAccumulate("L2TSHRAlloc_reuse_EVB", io.toTSHR.map(_.reuse.EVB).asUInt.orR)
  XSPerfAccumulate("L2TSHRAlloc_reuse_REQ", io.toTSHR.map(_.reuse.REQ).asUInt.orR)
  XSPerfAccumulate("L2TSHRAlloc_stallCycleCnt_EVT_total", io.fromTSHRCtrl.RXEVT.valid && !io.fromTSHRCtrl.RXEVT.ready)
  XSPerfAccumulate("L2TSHRAlloc_stallCycleCnt_SNP_total", io.fromTSHRCtrl.RXSNP.valid && !io.fromTSHRCtrl.RXSNP.ready)
  XSPerfAccumulate("L2TSHRAlloc_stallCycleCnt_EVB_total", io.fromTSHRCtrl.RXEVB.valid && !io.fromTSHRCtrl.RXEVB.ready)
  XSPerfAccumulate("L2TSHRAlloc_stallCycleCnt_REQ_total", io.fromTSHRCtrl.RXREQ.valid && !io.fromTSHRCtrl.RXREQ.ready)
  XSPerfHistogram("L2TSHRAlloc_stallCycleCnt_EVT", perf_stallCycleCnt_EVT, io.fromTSHRCtrl.RXEVT.fire, 0, 40, 2, right_strict = true)
  XSPerfHistogram("L2TSHRAlloc_stallCycleCnt_EVT", perf_stallCycleCnt_EVT, io.fromTSHRCtrl.RXEVT.fire, 40, 800, 40, left_strict = true)
  XSPerfHistogram("L2TSHRAlloc_stallCycleCnt_SNP", perf_stallCycleCnt_SNP, io.fromTSHRCtrl.RXSNP.fire, 0, 40, 2, right_strict = true)
  XSPerfHistogram("L2TSHRAlloc_stallCycleCnt_SNP", perf_stallCycleCnt_SNP, io.fromTSHRCtrl.RXSNP.fire, 40, 800, 40, left_strict = true)
  XSPerfHistogram("L2TSHRAlloc_stallCycleCnt_EVB", perf_stallCycleCnt_EVB, io.fromTSHRCtrl.RXEVB.fire, 0, 40, 2, right_strict = true)
  XSPerfHistogram("L2TSHRAlloc_stallCycleCnt_EVB", perf_stallCycleCnt_EVB, io.fromTSHRCtrl.RXEVB.fire, 40, 800, 40, left_strict = true)
  XSPerfHistogram("L2TSHRAlloc_stallCycleCnt_REQ", perf_stallCycleCnt_REQ, io.fromTSHRCtrl.RXREQ.fire, 0, 40, 2, right_strict = true)
  XSPerfHistogram("L2TSHRAlloc_stallCycleCnt_REQ", perf_stallCycleCnt_REQ, io.fromTSHRCtrl.RXREQ.fire, 40, 800, 40, left_strict = true)

  io.toTSHR.zipWithIndex.foreach { case (t, i) => {
    XSPerfAccumulate(s"L2TSHRAlloc_alloc_${i}_EVT", t.alloc.EVT)
    XSPerfAccumulate(s"L2TSHRAlloc_alloc_${i}_SNP", t.alloc.SNP)
    XSPerfAccumulate(s"L2TSHRAlloc_alloc_${i}_EVB", t.alloc.EVB)
    XSPerfAccumulate(s"L2TSHRAlloc_alloc_${i}_REQ", t.alloc.REQ)
    XSPerfAccumulate(s"L2TSHRAlloc_alloc_${i}", t.alloc.asUInt.orR)
    XSPerfAccumulate(s"L2TSHRAlloc_reuse_${i}_EVT", t.reuse.EVT)
    XSPerfAccumulate(s"L2TSHRAlloc_reuse_${i}_SNP", t.reuse.SNP)
    XSPerfAccumulate(s"L2TSHRAlloc_reuse_${i}_EVB", t.reuse.EVB)
    XSPerfAccumulate(s"L2TSHRAlloc_reuse_${i}_REQ", t.reuse.REQ)
    XSPerfAccumulate(s"L2TSHRAlloc_reuse_${i}", t.reuse.asUInt.orR)
  }}
  // ----------------------------------------------------------------
}
