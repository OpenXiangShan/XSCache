package oceanus

import chisel3._
import chisel3.util.experimental.BoringUtils.bore
import chisel3.simulator.{ChiselSim, HasSimulator}
import oceanus.l2._
import oceanus.compactchi.CCHIOpcode
import org.chipsalliance.cde.config.Parameters
import utility.Constantin

object TestTop_L2PrefetchOwner extends App with ChiselSim {
  implicit val simulator: HasSimulator = PFSimulator.bounded
  simulate(new L2PrefetchOwner) { d =>
    def idle(): Unit = {
      d.io.start.valid.poke(false.B); d.io.start.bits.poke(0.U)
      Seq(d.io.replace,d.io.cancel,d.io.retire,d.io.dirAccept,d.io.dataAccept,
        d.io.dirDone,d.io.dataDone,d.io.lineValid).foreach(_.poke(false.B))
    }
    def start(kind: Int): Unit = {
      d.io.start.valid.poke(true.B); d.io.start.bits.poke(kind.U)
      d.io.replace.poke(true.B)
      d.io.kind.expect(0.U) // old owner cannot be attributed to this new execution
      d.clock.step(); idle(); d.io.kind.expect(kind.U)
    }
    idle(); d.reset.poke(true.B); d.clock.step(4); d.reset.poke(false.B)
    for (kind <- Seq(1,2)) {
      start(kind)
      // Scheduling, RetryAck wait, PCrdGrant and data response gaps do not
      // change install responsibility; no repeated start pulses are supplied.
      for (_ <- 0 until 20) { d.io.kind.expect(kind.U); d.clock.step() }
      d.io.dirDone.poke(true.B); d.io.dataDone.poke(true.B); d.io.lineValid.poke(true.B)
      d.io.kind.expect(kind.U) // done without BOTH accepts is insufficient
      d.io.dirAccept.poke(true.B); d.clock.step(); d.io.dirAccept.poke(false.B)
      d.io.kind.expect(kind.U)
      d.io.dataAccept.poke(true.B); d.io.kind.expect(kind.U); d.clock.step()
      d.io.kind.expect(0.U); d.clock.step(); idle(); d.io.kind.expect(0.U)
      for (kill <- Seq(d.io.cancel,d.io.retire,d.io.replace)) {
        start(kind); kill.poke(true.B); d.io.kind.expect(0.U)
        d.clock.step(); idle(); d.io.kind.expect(0.U)
      }
      start(kind); d.io.cancel.poke(true.B)
      d.io.start.valid.poke(true.B); d.io.start.bits.poke((3-kind).U)
      d.io.kind.expect(0.U); d.clock.step(); idle(); d.io.kind.expect(0.U)
    }
    // Reused slot/new generation has no old write acceptance evidence.
    start(1); d.io.dirAccept.poke(true.B); d.io.dataAccept.poke(true.B); d.clock.step()
    idle(); d.io.retire.poke(true.B); d.clock.step(); idle(); start(2)
    d.io.dirDone.poke(true.B); d.io.dataDone.poke(true.B); d.io.lineValid.poke(true.B)
    d.io.kind.expect(2.U)
    println("OWNER_TRACKER_PASS pre-edge completion cancels retire replace generation both-accepts")
  }
}

class OwnerAllocatorTop(implicit p: Parameters) extends PrefetchQuotaHarness {
  val observed = IO(Output(Vec(8, Bool())))
  observed(0) := bore(allocator.ownerAcceptPrefetch)
  observed(1) := bore(allocator.ownerAcceptDemand)
  observed(2) := bore(allocator.ownerAcceptOther)
  observed(3) := bore(allocator.io.prefetchCandidate.valid)
  observed(4) := bore(allocator.candidateQualified)
  observed(5) := bore(allocator.candidateRbeBlocked)
  observed(6) := bore(allocator.candidateRbeBlocked) && bore(allocator.io.demandContending)
  observed(7) := bore(allocator.candidateDemandPriority)
}

object TestTop_L2PrefetchOwnerAllocator extends App with ChiselSim {
  Constantin.init(false)
  implicit val simulator: HasSimulator = PFSimulator.bounded
  simulate(new OwnerAllocatorTop()(PrefetchBufferTestParams())) { d =>
    def b(x: Bool): Boolean = x.peek().litToBoolean
    val pf = d.io.prefetch; val demand = d.io.demand
    demand.valid.poke(false.B); demand.bits.poke(0.U.asTypeOf(demand.bits))
    pf.valid.poke(false.B); pf.bits.poke(0.U.asTypeOf(pf.bits))
    d.io.slots.foreach { x => x.valid.poke(false.B); x.bits.poke(0.U.asTypeOf(x.bits)) }
    d.reset.poke(true.B); d.clock.step(4); d.reset.poke(false.B)
    val pa = 0x10000
    var accepts = 0; var exposed = 0; var blocked = 0; var overlap = 0
    for (kind <- 0 to 2; busy <- Seq(false,true); competing <- Seq(false,true);
         samePA <- Seq(false,true); valid <- Seq(false,true)) {
      val slot = d.io.slots(0)
      slot.valid.poke(valid.B); slot.bits.paddr.poke(pa.U)
      slot.bits.prefetchOwnerKind.poke(kind.U); slot.bits.busy.REQ.poke(busy.B)
      pf.valid.poke(true.B); pf.bits.Addr.poke((pa+(if(samePA)0 else 64)).U)
      pf.bits.Opcode.poke(CCHIOpcode.StashShared.opcode.U); pf.bits.SrcID.poke(2.U)
      demand.valid.poke(competing.B); demand.bits.Addr.poke((pa+128).U)
      demand.bits.SrcID.poke(0.U); demand.bits.Opcode.poke(CCHIOpcode.ReadShared.opcode.U)
      val reused = samePA && valid && !busy && !competing
      val qualified = samePA && valid && kind != 0
      val expectBusy = qualified && busy
      for (_ <- 0 until 7) { // sustained valid is exposure, not repeated acceptance
        val fired = b(pf.valid) && b(pf.ready)
        val expected = Seq(reused && kind==1,reused && kind==2,reused && kind==0,
          true,qualified,expectBusy,expectBusy && competing,competing)
        d.observed.zip(expected).foreach { case (actual,e) => actual.expect(e.B) }
        if(fired) accepts += 1
        exposed += 1; if(expectBusy) blocked += 1; if(expectBusy && competing) overlap += 1
        // Only advance an accepted request once; backpressure keeps the SAME
        // candidate valid for seven cycles, without any accepted-event pulses.
        d.clock.step()
        if(fired) pf.valid.poke(false.B)
        if(fired) {
          d.observed.take(3).foreach(_.expect(false.B))
          pf.valid.poke(true.B) // next iteration is an explicitly new request
        }
      }
    }
    // Full shared occupancy with no same-address match is NOT busy same-PA RBE.
    demand.valid.poke(false.B)
    d.io.slots.zipWithIndex.foreach { case(x,i) =>
      x.valid.poke(true.B); x.bits.paddr.poke((pa+i*64).U)
      x.bits.busy.REQ.poke(true.B); x.bits.prefetchOwnerKind.poke(1.U)
    }
    pf.bits.Addr.poke((pa+4096).U)
    pf.ready.expect(false.B); d.observed(5).expect(false.B)
    println(s"OWNER_ALLOCATOR_PASS accepts=$accepts exposure=$exposed busyCycles=$blocked overlap=$overlap pre-accept-old-owner demand-priority capacity-separated")
  }
}
