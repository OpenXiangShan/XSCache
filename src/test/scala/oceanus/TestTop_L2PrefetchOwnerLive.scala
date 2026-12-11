package oceanus

import chisel3._
import chisel3.simulator.{ChiselSim, HasSimulator}
import oceanus.compactchi.CCHIOpcode
import oceanus.l2._
import utility.Constantin

/** Real RBE, REQ FSM, RetryAck/reissue, write proxies and retirement. */
object TestTop_L2PrefetchOwnerLive extends App with ChiselSim {
  Constantin.init(false)
  implicit val simulator: HasSimulator = PFSimulator.bounded
  simulate(new PrefetchHistorySatisfiedTop()(PrefetchBufferTestParams())) { d =>
    def b(x: Bool): Boolean = x.peek().litToBoolean
    def n(x: UInt): BigInt = x.peek().litValue
    var cycles = 0; var reads = 0; var dnID = BigInt(0)
    def tick(): Unit = {
      assert(cycles < 3000)
      if(b(d.io.dnReq.valid)) { reads += 1; dnID=n(d.io.dnReq.bits.TxnID.get) }
      d.clock.step(); cycles += 1
    }
    def waitFor(label: String)(ready: => Boolean): Unit = {
      var left=300
      while(!ready && left>0) { tick(); left-=1 }
      assert(ready,s"owner live timeout $label cycles=$cycles reads=$reads owner=${n(d.io.owner)}")
    }
    def idle(): Unit = {
      d.io.req.poke(0.U.asTypeOf(d.io.req)); d.io.snp.poke(0.U.asTypeOf(d.io.snp))
      d.io.dat.poke(0.U.asTypeOf(d.io.dat)); d.io.rsp.poke(0.U.asTypeOf(d.io.rsp))
      d.io.clear.poke(0.U.asTypeOf(d.io.clear)); d.io.grant.poke(false.B)
      d.io.holdDir.poke(true.B); d.io.holdData.poke(true.B)
    }
    def request(pa: Int, prefetch: Boolean): Unit = {
      assert(!b(d.io.reqBusy))
      val r=d.io.req
      r.bits.poke(0.U.asTypeOf(r.bits)); r.valid.poke(true.B)
      r.bits.Addr.poke(pa.U); r.bits.SrcID.poke((if(prefetch)2 else 0).U)
      r.bits.Opcode.poke((if(prefetch)CCHIOpcode.StashShared.opcode else CCHIOpcode.ReadOnce.opcode).U)
      r.bits.TxnID.poke((L2PfSource.PBOP << (r.bits.TxnID.getWidth-4)).U)
      r.bits.ExpCompData.poke((!prefetch).B)
      tick(); r.valid.poke(false.B)
    }
    for ((prefetch,kind) <- Seq((true,1),(false,2))) {
      idle(); d.reset.poke(true.B); d.clock.step(5); d.reset.poke(false.B)
      reads=0; for(_ <- 0 until 80) tick()
      val pa=0x10000
      request(pa,prefetch); waitFor("fetch issued")(reads==1)
      d.io.owner.expect(kind.U)
      // A newly accepted prefetch cannot steal or overwrite a demand owner.
      request(pa,true); d.io.owner.expect(kind.U); d.io.reqBusy.expect(true.B)
      for(_ <- 0 until 5) { d.io.owner.expect(kind.U); tick() }
      d.io.rsp.valid.poke(true.B); d.io.rsp.bits.Opcode.get.poke(3.U)
      d.io.rsp.bits.TxnID.get.poke(dnID.U); tick(); d.io.rsp.valid.poke(false.B)
      waitFor("RetryAck credit wait")(b(d.io.retryWait))
      for(_ <- 0 until 8) { d.io.owner.expect(kind.U); tick() }
      d.io.grant.poke(true.B); d.io.owner.expect(kind.U); tick(); d.io.grant.poke(false.B)
      waitFor("PCrdGrant reissue")(reads==2); d.io.owner.expect(kind.U)
      for(id <- Seq(0,2)) {
        val f=d.io.dat.bits
        f.poke(0.U.asTypeOf(f)); d.io.dat.valid.poke(true.B)
        f.Opcode.get.poke(4.U); f.Resp.get.poke(1.U); f.TxnID.get.poke(dnID.U)
        f.DBID.get.poke(1.U); f.DataID.get.poke(id.U); f.Data.get.poke((id+1).U)
        tick(); d.io.dat.valid.poke(false.B)
      }
      waitFor("queued redundant prefetch executed")(!b(d.io.reqBusy) && !b(d.io.reqActive))
      for(_ <- 0 until 8) { d.io.owner.expect(kind.U); tick() }
      // Writes still pending even though vPipe is idle: this remains OLD owner.
      assert(b(d.io.dirPending) && b(d.io.dataPending))
      d.io.clear.valid.poke(true.B); d.io.clear.bits.poke((pa>>6).U)
      d.io.owner.expect(0.U); tick(); d.io.clear.valid.poke(false.B)
      d.io.owner.expect(0.U)
      d.io.holdDir.poke(false.B); d.io.holdData.poke(false.B)
      waitFor("retire")(!b(d.io.valid)); d.io.owner.expect(0.U)
      request(pa+64,prefetch); d.io.owner.expect(0.U) // new generation still in RBE
      waitFor("new generation starts")(n(d.io.owner)==kind)
      println(s"OWNER_LIVE_CASE_PASS kind=$kind retry reissue old-owner RBE-busy pending-install clear retire new-generation")
    }
    println("OWNER_LIVE_PASS")
  }
}
