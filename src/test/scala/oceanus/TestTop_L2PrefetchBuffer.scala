package oceanus

import chisel3._
import chisel3.util._
import chisel3.simulator.{ChiselSim, HasSimulator}
import oceanus.chi._
import oceanus.l2._
import org.chipsalliance.cde.config._
import utility._
import xscache.oceanus.compactchi.{CCHIParameters, CCHIParametersKey}

object PrefetchBufferTestParams {
  def apply(filter: Boolean = true): Parameters = new Config((_, _, _) => {
    case L2ParamsKey => L2Params(mshrSize = 8, ways = 4, sets = 32,
      replacement = "plru", prefetchHistoryFilterEnable = filter)
    case CHIParametersKey => CHIParameters(issue = EnumCHIIssue.E, nodeIdWidth = 11,
      reqAddrWidth = 48, dataWidth = 256)
    case CCHIParametersKey => CCHIParameters()
    case LogUtilsOptionsKey => LogUtilsOptions(enableDebug = false, enablePerf = false, fpgaPlatform = false)
    case PerfCounterOptionsKey => PerfCounterOptions(enablePerfPrint = false, enablePerfDB = false,
      perfLevel = XSPerfLevel.VERBOSE, 0)
  })
}

object TestTop_L2PrefetchHistoryUpdates extends App with ChiselSim {
  Constantin.init(false)
  implicit val simulator: HasSimulator = PFSimulator.bounded
  simulate(new L2PrefetchHistoryUpdates(4, 2)(PrefetchBufferTestParams())) { d =>
    def idle(): Unit = {
      d.io.in.foreach(_.valid.poke(false.B)); d.io.clear.foreach(_.valid.poke(false.B))
      d.io.out.ready.poke(false.B)
    }
    idle(); d.reset.poke(true.B); d.clock.step(3); d.reset.poke(false.B)
    for (round <- 0 until 3) {
      for(i <- 0 until 4) { d.io.in(i).valid.poke(true.B); d.io.in(i).bits.poke((100 + i + round*10).U) }
      d.io.overflow.expect((if(round == 2)4 else 0).U); d.clock.step()
    }
    idle()
    // Kill both a queued event and an arriving same-PA event on the drain edge.
    d.io.clear(0).valid.poke(true.B); d.io.clear(0).bits.poke(100.U)
    d.io.clear(1).valid.poke(true.B); d.io.clear(1).bits.poke(112.U)
    d.io.in(0).valid.poke(true.B); d.io.in(0).bits.poke(100.U)
    d.io.out.ready.poke(true.B)
    val seen = scala.collection.mutable.Set.empty[BigInt]
    for(c <- 0 until 12) {
      if(d.io.out.valid.peek().litToBoolean) {
        val pa=d.io.out.bits.peek().litValue
        assert(pa != 100 && pa != 112 && !seen(pa)); seen += pa
      }
      d.clock.step(); idle(); d.io.out.ready.poke(true.B)
    }
    assert(seen == Set[BigInt](101,102,103,110,111,113), s"RR/clear events=$seen")
    // A genuinely new event after clear may register the same address.
    d.io.in(0).valid.poke(true.B); d.io.in(0).bits.poke(100.U); d.clock.step(); idle()
    d.io.out.valid.expect(true.B); d.io.out.bits.expect(100.U)
    println("HISTORY_UPDATES_PASS simultaneous RR overflow=4 queued-clear arriving-clear fresh-after-clear")
  }
}

object TestTop_L2PrefetchHistoryTxn extends App with ChiselSim {
  Constantin.init(false)
  implicit val simulator: HasSimulator = PFSimulator.bounded
  simulate(new L2PrefetchHistoryTxn(2)(PrefetchBufferTestParams())) { d =>
    def idle(): Unit = {
      d.io.clear.foreach(_.valid.poke(false.B)); d.io.enter.valid.poke(false.B)
      Seq(d.io.execute,d.io.prefetch,d.io.satisfied,d.io.dirAccept,d.io.dataAccept,
        d.io.dirDone,d.io.dataDone,d.io.lineValid,d.io.cancel,d.io.retire).foreach(_.poke(false.B))
      d.io.blockPA.poke(100.U)
      d.io.committedHit.poke(true.B)
    }
    def enter(): Unit = { d.io.enter.valid.poke(true.B); d.io.enter.bits.poke(100.U); d.clock.step(); idle() }
    def execute(sat: Boolean): Unit = {
      d.io.execute.poke(true.B); d.io.prefetch.poke(true.B); d.io.satisfied.poke(sat.B)
      d.io.lineValid.poke(sat.B)
    }
    def clear(): Unit = { d.io.clear(0).valid.poke(true.B); d.io.clear(0).bits.poke(100.U) }
    def completion(): Unit = {
      d.io.lineValid.poke(true.B); d.io.dirDone.poke(true.B); d.io.dataDone.poke(true.B)
    }
    idle(); d.reset.poke(true.B); d.clock.step(3); d.reset.poke(false.B)
    enter(); execute(false); d.io.update(0).valid.expect(false.B); d.clock.step(); idle()
    // Request issue, first data, complete RXDAT, and even proxy Done alone
    // cannot register without this transaction's two actual write grants.
    d.clock.step(2); completion(); d.io.update(1).valid.expect(false.B)
    d.io.dirAccept.poke(true.B); d.clock.step(); idle(); completion()
    d.io.update(1).valid.expect(false.B)
    d.io.dataAccept.poke(true.B); d.clock.step(); idle(); completion()
    d.io.blockPA.poke(999.U); d.io.update(1).valid.expect(true.B)
    d.io.update(1).bits.expect(100.U); d.clock.step(); idle(); completion()
    d.io.update(1).valid.expect(false.B)
    idle(); enter(); execute(true); d.io.update(0).valid.expect(true.B); clear()
    d.io.update(0).valid.expect(false.B); d.clock.step(); idle()
    // A clear while still in the REQ queue invalidates that transaction.
    enter(); clear(); d.clock.step(); idle(); execute(true)
    d.io.update(0).valid.expect(false.B); d.clock.step(); idle()
    // Old downstream transaction may finish long after its clear.
    enter(); execute(false); d.clock.step(); idle(); clear(); d.clock.step(); idle()
    d.io.dirAccept.poke(true.B); d.io.dataAccept.poke(true.B); d.clock.step(); idle(); completion()
    d.io.update(1).valid.expect(false.B)
    // Admission on a clear edge belongs to the new epoch and can confirm later.
    idle(); clear(); enter(); execute(true); d.io.update(0).valid.expect(true.B); d.clock.step(); idle()
    for(mode <- Seq("clear-at-install", "cancel", "retire")) {
      enter(); execute(false); d.clock.step(); idle()
      d.io.dirAccept.poke(true.B); d.io.dataAccept.poke(true.B); d.clock.step(); idle()
      if(mode=="clear-at-install") clear()
      if(mode=="cancel") d.io.cancel.poke(true.B)
      if(mode=="retire") { d.io.retire.poke(true.B); d.clock.step(); idle() }
      completion(); d.io.update(1).valid.expect(false.B); d.clock.step(); idle(); completion()
      d.io.update(1).valid.expect(false.B); idle()
    }
    enter(); execute(false); d.clock.step(); idle()
    d.io.dirAccept.poke(true.B); d.io.dataAccept.poke(true.B); d.clock.step(); idle(); completion()
    d.io.update(1).valid.expect(true.B)
    println("HISTORY_TXN_PASS satisfied committed-both saved-PA queued-kill late-kill clear-at-install cancel retire fresh-epoch")
  }
}

/** Exercise factored accepted-SNP ready against the original arbiter result,
  * including reservations, busy reuse and cross-cluster same-PA merges.
  */
object TestTop_L2PrefetchHistorySnoopReady extends App with ChiselSim {
  Constantin.init(false)
  implicit val p: Parameters = PrefetchBufferTestParams()
  implicit val simulator: HasSimulator = PFSimulator.bounded
  val config = new L2TSHRAllocConfig(
    Seq(Seq(L2TSHRAllocTarget.EVT), Seq(L2TSHRAllocTarget.SNP,L2TSHRAllocTarget.EVB,L2TSHRAllocTarget.REQ)),
    Seq((7,L2TSHRResvTarget.L2EVB),(6,L2TSHRResvTarget.L1EVT),(5,L2TSHRResvTarget.L3SNP)))
  simulate(new L2TSHRAlloc(config)) { d =>
    val rand = new scala.util.Random(27)
    d.io.prefetchCandidate.poke(0.U.asTypeOf(d.io.prefetchCandidate))
    d.io.demandContending.poke(false.B)
    d.io.internalPrefetchAccepted.poke(false.B)
    d.reset.poke(true.B)
    d.io.fromTSHR.foreach { t=>t.valid.poke(false.B);t.bits.poke(0.U.asTypeOf(t.bits)) }
    d.io.fromTSHRCtrl.RXEVT.valid.poke(false.B)
    d.io.fromTSHRCtrl.RXSNP.valid.poke(false.B)
    d.io.fromTSHRCtrl.RXEVB.valid.poke(false.B)
    d.io.fromTSHRCtrl.RXREQ.valid.poke(false.B)
    d.clock.step(3); d.reset.poke(false.B)
    for(_ <- 0 until 2000) {
      d.io.fromTSHR.zipWithIndex.foreach { case(t,i)=>
        t.valid.poke(rand.nextBoolean().B);t.bits.poke(0.U.asTypeOf(t.bits));t.bits.paddr.poke((4096+i*64).U)
        t.bits.busy.EVT.poke(rand.nextBoolean().B);t.bits.busy.SNP.poke(rand.nextBoolean().B)
        t.bits.busy.EVB.poke(rand.nextBoolean().B);t.bits.busy.REQ.poke(rand.nextBoolean().B)
      }
      val e=d.io.fromTSHRCtrl.RXEVT;val s=d.io.fromTSHRCtrl.RXSNP
      val v=d.io.fromTSHRCtrl.RXEVB;val r=d.io.fromTSHRCtrl.RXREQ
      e.bits.poke(0.U.asTypeOf(e.bits));s.bits.poke(0.U.asTypeOf(s.bits))
      v.bits.poke(0.U.asTypeOf(v.bits));r.bits.poke(0.U.asTypeOf(r.bits))
      e.valid.poke(rand.nextBoolean().B);s.valid.poke(true.B)
      v.valid.poke(rand.nextBoolean().B);r.valid.poke(rand.nextBoolean().B)
      e.bits.Addr.poke((4096+rand.nextInt(12)*64).U)
      s.bits.Addr.get.poke(((4096+rand.nextInt(12)*64)>>3).U)
      v.bits.Addr.poke((4096+rand.nextInt(12)*64).U)
      r.bits.Addr.poke((4096+rand.nextInt(12)*64).U)
      d.clock.step() // production equality/reservation/merge assertions check each vector
    }
    println("HISTORY_SNP_READY_PASS vectors=2000 original-ready-equality reservations busy-reuse cross-cluster")
  }
}
