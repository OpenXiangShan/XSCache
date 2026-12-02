package oceanus.l2

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import utility._

/** Observation only: a rejected allocator REQ and its uniquely matched REQ RBE.
  * These are direct RBE blockers, not the internal reasons a vPipe is active.
  * No observation feeds allocation, arbitration, or an RBE handshake.
  */
object L2ReqRejectObservation {
  val rejectNames = Seq("quota", "cluster_arb", "same_pa_reserved", "same_pa_req_rbe_full",
    "xcluster_same_pa_reserved", "shared_full", "xcluster_slot_conflict", "other")
  def perfName(reject: String, wait: String): String = s"l2bw_req_reject_assoc_${reject}__${wait}"

  def apply(a: L2TSHRAlloc, waitsets: Vec[UInt])(implicit p: Parameters): Unit = {
    if (L2PrefetchObservation.enabled) {
      require(waitsets.size == a.io.fromTSHR.size)
      val c = a.config.cluster.indexWhere(_.contains(L2TSHRAllocTarget.REQ))
      val shared = waitsets.indices.filterNot(i => a.config.resv.exists(_._1 == i))
      val inputValid = a.io.fromTSHRCtrl.RXREQ.valid
      val inputReady = a.io.fromTSHRCtrl.RXREQ.ready
      val inputAddr = a.io.fromTSHRCtrl.RXREQ.bits.Addr
      val stall = inputValid && !inputReady
      val hits = a.io.fromTSHR.map(t => t.valid &&
        (t.bits.paddr >> 6) === (inputAddr >> 6))
      val uniqueHit = PopCount(hits) === 1.U
      val anyHit = hits.reduce(_ || _)
      val reservedHit = a.config.resv.map { case (i, _) => hits(i) }
        .reduceOption(_ || _).getOrElse(false.B)
      val freeShared = shared.map(i => !a.io.fromTSHR(i).valid)
        .reduceOption(_ || _).getOrElse(false.B)
      val quotaRejected = if (p(L2ParamsKey).prefetchMaxSharedTSHRs.isDefined)
        !a.prefetchQuotaAllows else false.B

      // Only the rejection-condition dimension has a priority. The blocker
      // dimension below retains every simultaneously true direct condition.
      val conditions = Seq(
        quotaRejected,
        !a.postcluster(c).bits.target.REQ,
        anyHit && reservedHit,
        anyHit && !reservedHit && hits.zipWithIndex.map { case (hit, i) =>
          hit && a.io.fromTSHR(i).bits.busy.REQ
        }.reduce(_ || _),
        a.xcluster_merge_valid(c) && !a.xcluster_merge_legal(c),
        !freeShared && !anyHit,
        freeShared && !a.can_alloc_vec(c).reduce(_ || _),
        true.B)
      val selected = conditions.indices.map(i =>
        stall && conditions(i) && !conditions.take(i).reduceOption(_ || _).getOrElse(false.B))

      // An earlier cluster may allocate the unique same-PA TSHR this cycle.
      // It has no queued REQ yet, so its direct blocker set is empty.
      val uniqueSameCycleAllocation = a.xcluster_merge_valid(c)
      val hasUniqueTSHR = uniqueHit || uniqueSameCycleAllocation
      val waitset = Mux(uniqueHit, Mux1H(hits, waitsets), 0.U(5.W))
      val bins = rejectNames.zipWithIndex.flatMap { case (name, i) =>
        (0 until 32).map { mask =>
          (perfName(name, f"waitset_$mask%02x"), selected(i) && hasUniqueTSHR && waitset === mask.U)
        } :+ (perfName(name, "no_unique_tshr"), selected(i) && !hasUniqueTSHR)
      }
      bins.foreach { case (name, event) => XSPerfAccumulate(name, event) }
      assert(PopCount(VecInit(bins.map(_._2))) === stall.asUInt,
        "REQ reject association must count each allocator stall exactly once")
      when(stall) {
        assert(PopCount(hits) <= 1.U, "REQ reject association found multiple PA matches")
      }
    }
  }
}
