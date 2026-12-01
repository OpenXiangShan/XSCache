package oceanus

import chisel3._
import chisel3.reflect.DataMirror
import chisel3.simulator.{ChiselSim, HasSimulator}
import chisel3.util.experimental.BoringUtils
import oceanus.chi.field.CHIFieldResp
import oceanus.compactchi.CCHIOpcode
import oceanus.l2._
import org.chipsalliance.cde.config.Parameters
import utility._

/** The same TSHR executes two ReadClean refills without deallocation/reset.
  * Probes only observe execution; all state changes use ordinary IO traffic.
  */
class PFBufferRefillHistoryTop(implicit p: Parameters) extends PFBufferFillAddressTop {
  val consumeStored = IO(Input(Bool()))
  val refillStart = IO(Output(Bool()))
  val bypass = IO(Output(Bool()))
  val storeWait = IO(Output(Bool()))
  val dealloc = IO(Output(Bool()))
  val snoopExecute = IO(Output(Bool()))
  b.io.consume(1) := consumeStored
  refillStart := BoringUtils.bore(t.vPipeREQ.pfBypassStart)
  bypass := BoringUtils.bore(t.vPipeREQ.io.pfBypass)
  storeWait := BoringUtils.bore(t.vPipeREQ.w_pf_store)
  dealloc := BoringUtils.bore(t.tshr_dealloc)
  snoopExecute := BoringUtils.bore(t.vPipeSNP.io.DnRXSNP.valid)
}

object TestTop_L2PrefetchBufferRefillHistory extends App with ChiselSim {
  Constantin.init(false)
  implicit val simulator: HasSimulator = PFSimulator.bounded
  simulate(new PFBufferRefillHistoryTop()(PrefetchBufferTestParams(2))) { dut =>
    def flag(x: Bool): Boolean = x.peek().litToBoolean
    def zeroInputs(x: Data): Unit = x match {
      case e: Element if DataMirror.directionOf(e) == ActualDirection.Input => e.poke(0.U.asTypeOf(e))
      case r: Record => r.elements.values.foreach(zeroInputs)
      case v: Vec[_] => v.foreach(zeroInputs)
      case _ =>
    }
    val pa = BigInt("1234567800", 16)
    val other = pa ^ (BigInt(1) << 40)
    val oldLow = BigInt("0123456789abcdef" * 4, 16)
    val oldHigh = BigInt("fedcba9876543210" * 4, 16)
    val freshLow = oldLow ^ ((BigInt(1) << 256) - 1)
    val freshHigh = oldHigh ^ ((BigInt(1) << 256) - 1)
    val oldData = oldLow | (oldHigh << 256)
    val freshData = freshLow | (freshHigh << 256)
    val otherData = oldData ^ BigInt("9876543210", 16)
    val invalidating = Seq(0x07, 0x15, 0x09, 0x0a, 0x05, 0x06, 0x17, 0x16)
    val downgrading = Seq(0x02, 0x04, 0x01, 0x11, 0x12, 0x14)
    val negative = args.find(_.startsWith("--negative=")).map(_.drop(11))
    val cases = if (negative.nonEmpty) {
      Seq((if (negative.get == "kill") 0x07 else 0x02, "none", true))
    } else for {
      previous <- invalidating ++ downgrading
      current <- Seq("none", "start-clean", "start-unique", "start-other", "start-unaccepted",
        "between-clean", "between-unique", "held-clean", "held-unique", "store-clean", "store-unique")
      unique <- Seq(false, true)
    } yield (previous, current, unique)

    for ((previous, current, unique) <- cases) {
      zeroInputs(dut.io)
      dut.seed.valid.poke(false.B)
      dut.seed.bits.poke(0.U.asTypeOf(dut.seed.bits))
      dut.allowStore.poke(false.B)
      dut.consumeStored.poke(false.B)
      dut.lookupPA.poke((pa >> 6).U)
      dut.io.consts.pfSrcID.poke(1.U)
      dut.io.DnTXREQ.ready.poke(true.B)
      dut.io.DnTXRSP.ready.poke(false.B) // Keep the old REQ alive after its PF store.
      dut.io.UpTXSNP.ready.poke(true.B)
      dut.io.UpTXEVB.ready.poke(true.B)
      dut.io.UpTXRSP.ready.poke(true.B)
      dut.io.UpTXDAT.ready.poke(true.B)
      dut.io.DnTXDAT.ready.poke(true.B)
      dut.reset.poke(true.B); dut.clock.step(5); dut.reset.poke(false.B)
      var cycle = 0; var dirDue = -1; var reads = 0; var stores = 0
      var drops = 0; var acks = 0; var starts = 0; var snoops = 0; var snoopResponses = 0
      var mustStayAllocated = false
      def tick(): Unit = {
        assert(cycle < 240, s"watchdog previous=$previous current=$current unique=$unique cycle=$cycle")
        val grant = flag(dut.io.toDir.DirRd)
        dut.io.fromDir.DirRdArbComp.poke(grant.B)
        dut.io.fromDir.DirRdResp.poke((cycle == dirDue).B)
        if (grant) dirDue = cycle + 2
        if (mustStayAllocated) {
          dut.io.valid.expect(true.B)
          dut.dealloc.expect(false.B)
        }
        if (flag(dut.refillStart)) starts += 1
        if (flag(dut.snoopExecute)) snoops += 1
        if (flag(dut.io.DnTXREQ.valid)) {
          dut.io.DnTXREQ.bits.Opcode.get.expect(2.U) // ReadClean, never RNSD.
          dut.io.DnTXREQ.bits.Addr.get.expect(pa.U)
          reads += 1
        }
        if (flag(dut.io.DnTXRSP.valid) && flag(dut.io.DnTXRSP.ready)) {
          val op = dut.io.DnTXRSP.bits.Opcode.get.peek().litValue.toInt
          if (op == 2) acks += 1
          else { assert(op == 1, s"unexpected RSP opcode=$op"); snoopResponses += 1 }
        }
        if (flag(dut.io.pfFill.get.valid) && flag(dut.storeReady)) stores += 1
        if (flag(dut.dropped)) drops += 1
        assert(!flag(dut.io.toDir.DirWb) && !flag(dut.io.toDir.TAG_WEN) && !flag(dut.io.toDir.ReplRd),
          "bypass refills must not allocate Directory/way")
        dut.io.toDS.DSBufWb.expect(false.B)
        dut.clock.step(); cycle += 1
      }
      def request(reuse: Boolean): Unit = {
        dut.io.toAlloc.busy.REQ.expect(false.B)
        dut.io.fromAlloc.alloc.REQ.poke((!reuse).B)
        dut.io.fromAlloc.reuse.REQ.poke(reuse.B)
        dut.io.fromAlloc.paddr.poke(pa.U)
        dut.io.UpRXREQ.Addr.poke(pa.U)
        dut.io.UpRXREQ.Opcode.poke(CCHIOpcode.StashShared.opcode.U)
        dut.io.UpRXREQ.SrcID.poke(1.U)
        dut.io.UpRXREQ.TxnID.poke(((L2PfSource.PBOP << 4) | (if (reuse) 5 else 0)).U)
        dut.io.UpRXREQ.Size.poke(6.U)
        tick()
        dut.io.fromAlloc.alloc.REQ.poke(false.B)
        dut.io.fromAlloc.reuse.REQ.poke(false.B)
      }
      def beat(id: Int, fresh: Boolean): Unit = {
        val f = dut.io.DnRXDAT.bits
        f.poke(0.U.asTypeOf(f)); f.Opcode.get.poke(4.U)
        f.Resp.get.poke((if (!fresh || unique) CHIFieldResp.CompData_UC else CHIFieldResp.CompData_SC).U)
        f.DataID.get.poke(id.U)
        f.Data.get.poke((if (fresh) { if (id == 0) freshLow else freshHigh }
          else { if (id == 0) oldLow else oldHigh }).U)
        f.DBID.get.poke(1.U)
        dut.io.DnRXDAT.valid.poke(true.B); tick(); dut.io.DnRXDAT.valid.poke(false.B)
      }
      def snoop(op: Int, address: BigInt = pa, accepted: Boolean = true, enqueue: Boolean = false): Unit = {
        dut.io.pfSnoopAccepted.get.poke(accepted.B)
        dut.io.DnRXSNP.poke(0.U.asTypeOf(dut.io.DnRXSNP))
        dut.io.DnRXSNP.Opcode.get.poke(op.U)
        dut.io.DnRXSNP.Addr.get.poke((address >> 3).U)
        dut.io.DnRXSNP.TxnID.get.poke(3.U)
        dut.io.DnRXSNP.DoNotGoToSD_DoNotDataPull.get.poke(3.U)
        if (enqueue) {
          dut.io.toAlloc.busy.SNP.expect(false.B)
          dut.io.fromAlloc.reuse.SNP.poke(true.B)
        }
      }
      def endSnoop(): Unit = {
        dut.io.pfSnoopAccepted.get.poke(false.B)
        dut.io.fromAlloc.reuse.SNP.poke(false.B)
      }
      def checkFill(killed: Boolean, expectedUnique: Boolean): Unit = {
        val f = dut.io.pfFill.get.bits
        f.blockPA.expect((pa >> 6).U)
        f.data.expect(freshData.U)
        f.unique.expect(expectedUnique.B)
        f.snoopedInvalidation.expect(killed.B)
        f.pfSource.expect(L2PfSource.PBOP.U)
        f.pfDepth.expect(1.U)
      }

      dut.seed.valid.poke(true.B)
      dut.seed.bits.blockPA.poke((other >> 6).U)
      dut.seed.bits.data.poke(otherData.U)
      dut.seed.bits.unique.poke(true.B)
      dut.seed.bits.pfSource.poke(L2PfSource.CDP.U)
      dut.seed.bits.pfDepth.poke(2.U)
      tick(); dut.seed.valid.poke(false.B)
      request(reuse = false)
      mustStayAllocated = true
      while (reads < 1) tick()
      beat(0, fresh = false); beat(2, fresh = false)
      while (!flag(dut.io.pfFill.get.valid)) tick()
      dut.io.pfFill.get.bits.data.expect(oldData.U)
      dut.io.pfFill.get.bits.unique.expect(true.B)
      dut.io.pfFill.get.bits.snoopedInvalidation.expect(false.B)
      dut.allowStore.poke(true.B); tick(); dut.allowStore.poke(false.B)
      dut.storeWait.expect(false.B)
      dut.bypass.expect(true.B)
      dut.stored.hit.expect(true.B)
      // A queued same-PA REQ prevents whole-TSHR deallocation. The accepted
      // snoop also enters the real SNP RBE, after the first PF store completed.
      request(reuse = true)
      snoop(previous, enqueue = true); tick(); endSnoop()
      for (_ <- 0 until 3) tick()
      dut.bypass.expect(true.B)
      dut.storeWait.expect(false.B)
      assert(starts == 1 && reads == 1 && stores == 1 && acks == 0)
      if (invalidating.contains(previous)) dut.stored.hit.expect(false.B)
      else {
        dut.stored.hit.expect(true.B)
        dut.stored.line.data.expect(oldData.U)
        dut.stored.line.unique.expect(false.B)
        // Consume the Shared resident copy so the next internal prefetch is
        // a new ReadClean, rather than a redundant PF hit.
        dut.consumeStored.poke(true.B); tick(); dut.consumeStored.poke(false.B)
      }
      dut.stored.hit.expect(false.B)
      dut.io.DnTXRSP.ready.poke(true.B)
      while (!flag(dut.refillStart)) tick()
      assert(starts == 1 && reads == 1 && snoops == 1 && snoopResponses == 1 && acks == 1)
      if (current.startsWith("start-")) {
        val op = if (current == "start-unique") 0x07 else 0x02
        snoop(op, if (current == "start-other") other + 64 else pa,
          accepted = current != "start-unaccepted")
      }
      tick(); endSnoop()
      while (reads < 2) tick()
      assert(starts == 2)
      val reverse = (previous + current.length + (if (unique) 1 else 0)) % 2 == 0
      beat(if (reverse) 2 else 0, fresh = true)
      if (current.startsWith("between-")) {
        snoop(if (current.endsWith("unique")) 0x07 else 0x02); tick(); endSnoop()
      }
      for (_ <- 0 until 3) tick()
      beat(if (reverse) 0 else 2, fresh = true)
      while (!flag(dut.io.pfFill.get.valid)) tick()
      if (current.startsWith("held-")) {
        snoop(if (current.endsWith("unique")) 0x07 else 0x02); tick(); endSnoop()
      }
      for (_ <- 0 until 4) tick()
      if (current.startsWith("store-")) snoop(if (current.endsWith("unique")) 0x07 else 0x02)
      val killed = current.endsWith("unique")
      val expectedUnique = unique && !current.endsWith("clean")
      println(s"PF_REFILL_HISTORY_EDGE previous=$previous current=$current unique=$unique reverse=$reverse " +
        s"starts=$starts reads=$reads actualUnique=${flag(dut.io.pfFill.get.bits.unique)} " +
        s"actualInvalidation=${flag(dut.io.pfFill.get.bits.snoopedInvalidation)} expectedUnique=$expectedUnique expectedInvalidation=$killed")
      checkFill(killed, expectedUnique)
      dut.allowStore.poke(true.B)
      dut.storeReady.expect(true.B)
      dut.dropped.expect(killed.B)
      tick(); endSnoop(); dut.allowStore.poke(false.B)
      mustStayAllocated = false
      while (flag(dut.io.valid)) tick()
      for (_ <- 0 until 4) tick()
      assert(starts == 2 && reads == 2 && stores == 2 && acks == 2 && snoops == 1 && snoopResponses == 1)
      assert(drops == (if (killed) 1 else 0))
      dut.occupancy.expect((if (killed) 1 else 2).U)
      dut.stored.hit.expect((!killed).B)
      if (!killed) {
        dut.stored.line.data.expect(freshData.U)
        dut.stored.line.unique.expect(expectedUnique.B)
        dut.stored.line.snoopedInvalidation.expect(false.B)
        dut.stored.line.pfSource.expect(L2PfSource.PBOP.U)
        dut.stored.line.pfDepth.expect(1.U)
      }
      dut.lookupPA.poke((other >> 6).U)
      dut.stored.hit.expect(true.B)
      dut.stored.line.data.expect(otherData.U)
      dut.stored.line.unique.expect(true.B)
      dut.stored.line.pfSource.expect(L2PfSource.CDP.U)
      dut.stored.line.pfDepth.expect(2.U)
      println(s"PF_REFILL_HISTORY_PASS previous=$previous current=$current unique=$unique " +
        s"noDeallocationBetweenRefills=true freshDataChecked=true unrelatedResidentPreserved=true released=true cycle=$cycle")
    }
    println(s"PREFETCH_BUFFER_REFILL_HISTORY_PASS cases=${cases.size} overallValidationPassed=false")
  }
}
