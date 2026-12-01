package oceanus

import chisel3._
import chisel3.util._
import chisel3.reflect.DataMirror
import chisel3.simulator.{ChiselSim, HasSimulator}
import oceanus.chi.field.CHIFieldResp
import oceanus.compactchi.CCHIOpcode
import oceanus.l2._
import org.chipsalliance.cde.config.Parameters
import utility._

/** Real TSHR -> RR fill arbiter -> PF. The accepted slice snoop is broadcast
  * to both observers, as in L2TSHRCtrl. A snoop for another PA belongs to
  * another TSHR; it must not be enqueued into this TSHR's SNP RBE.
  */
class PFBufferFillAddressTop(implicit p: Parameters) extends Module {
  val t = Module(new L2TSHR(1, 0))
  val io = IO(t.io.cloneType)
  io <> t.io
  val seed = IO(Flipped(Decoupled(new L2PrefetchBuffer.Line)))
  val allowStore = IO(Input(Bool()))
  val lookupPA = IO(Input(UInt(42.W)))
  val stored = IO(Output(new L2PrefetchBuffer.Result))
  val occupancy = IO(Output(UInt(2.W)))
  val dropped = IO(Output(Bool()))
  val storeReady = IO(Output(Bool()))
  val b = Module(new L2PrefetchBuffer(2, 2))
  val fills = Module(new RRArbiter(new L2PrefetchBuffer.Line, 2))
  b.io.lookup(0) := t.io.pfLookup.get
  b.io.consume(0) := t.io.pfConsume.get
  t.io.pfResult.get := b.io.result(0)
  b.io.lookup(1).valid := true.B
  b.io.lookup(1).bits := lookupPA
  b.io.consume(1) := false.B
  b.io.rxsnp.valid := io.pfSnoopAccepted.get
  b.io.rxsnp.bits := io.DnRXSNP
  fills.io.in(0).valid := t.io.pfFill.get.valid && allowStore
  fills.io.in(0).bits := t.io.pfFill.get.bits
  t.io.pfFill.get.ready := fills.io.in(0).ready && allowStore
  storeReady := t.io.pfFill.get.ready
  fills.io.in(1) <> seed
  b.io.fill <> fills.io.out
  stored := b.io.result(1)
  occupancy := b.io.occupancy
  dropped := b.io.dropped
}

object TestTop_L2PrefetchBufferFillAddress extends App with ChiselSim {
  Constantin.init(false)
  implicit val simulator: HasSimulator = PFSimulator.bounded
  simulate(new PFBufferFillAddressTop()(PrefetchBufferTestParams(2))) { dut =>
    def flag(b: Bool): Boolean = b.peek().litToBoolean
    def value(x: UInt): BigInt = x.peek().litValue
    def zeroInputs(x: Data): Unit = x match {
      case e: Element if DataMirror.directionOf(e) == ActualDirection.Input => e.poke(0.U.asTypeOf(e))
      case r: Record => r.elements.values.foreach(zeroInputs)
      case v: Vec[_] => v.foreach(zeroInputs)
      case _ =>
    }
    val pa = BigInt("1234567800", 16)
    val other = pa + 128
    val low = BigInt("0123456789abcdef" * 4, 16)
    val high = BigInt("fedcba9876543210" * 4, 16)
    val line = low | (high << 256)
    val otherData = line ^ ((BigInt(1) << 512) - 1)
    val invalidating = Seq(0x07, 0x15, 0x09, 0x0a, 0x05, 0x06, 0x17, 0x16)
    val downgrading = Seq(0x02, 0x04, 0x01, 0x11, 0x12, 0x14)
    val negative = args.find(_.startsWith("--negative=")).map(_.drop(11))
    val cases = if (negative.nonEmpty) {
      Seq((if (negative.get == "kill") 0x07 else 0x02, "store-edge", "neighbor", true, false))
    } else for {
      op <- invalidating ++ downgrading
      timing <- Seq("between-beats", "complete-held", "store-edge")
      address <- Seq("same", "same-block", "neighbor", "high-bit", "unaccepted")
      unique <- Seq(false, true)
    } yield (op, timing, address, unique, ((op + timing.length + address.length) % 2 == 0))
    for ((op, timing, address, unique, reverse) <- cases) {
      zeroInputs(dut.io)
      dut.seed.valid.poke(false.B)
      dut.seed.bits.poke(0.U.asTypeOf(dut.seed.bits))
      dut.allowStore.poke(false.B)
      dut.lookupPA.poke((pa >> 6).U)
      dut.io.consts.pfSrcID.poke(1.U)
      dut.io.DnTXREQ.ready.poke(true.B)
      dut.io.DnTXRSP.ready.poke(true.B)
      dut.io.UpTXSNP.ready.poke(true.B)
      dut.io.UpTXEVB.ready.poke(true.B)
      dut.io.UpTXRSP.ready.poke(true.B)
      dut.io.UpTXDAT.ready.poke(true.B)
      dut.io.DnTXDAT.ready.poke(true.B)
      dut.reset.poke(true.B); dut.clock.step(5); dut.reset.poke(false.B)
      var cycle = 0; var dirDue = -1; var reads = 0; var stores = 0; var drops = 0; var acks = 0
      def tick(): Unit = {
        assert(cycle < 160, s"watchdog op=$op timing=$timing address=$address")
        val grant = flag(dut.io.toDir.DirRd)
        dut.io.fromDir.DirRdArbComp.poke(grant.B)
        dut.io.fromDir.DirRdResp.poke((cycle == dirDue).B)
        if (grant) dirDue = cycle + 2
        if (flag(dut.io.DnTXREQ.valid)) {
          dut.io.DnTXREQ.bits.Opcode.get.expect(2.U)
          dut.io.DnTXREQ.bits.Addr.get.expect(pa.U)
          reads += 1
        }
        if (flag(dut.io.DnTXRSP.valid)) {
          dut.io.DnTXRSP.bits.Opcode.get.expect(2.U)
          acks += 1
        }
        if (flag(dut.io.pfFill.get.valid) && flag(dut.storeReady)) stores += 1
        if (flag(dut.dropped)) drops += 1
        assert(!flag(dut.io.toDir.DirWb) && !flag(dut.io.toDir.TAG_WEN) && !flag(dut.io.toDir.ReplRd),
          "bypass prefetch allocated Directory/way")
        assert(!flag(dut.io.toDS.DSBufWb), "bypass prefetch wrote L2 data")
        dut.clock.step(); cycle += 1
      }
      // An unrelated resident entry must retain valid, permission and data.
      dut.seed.valid.poke(true.B)
      dut.seed.bits.blockPA.poke((other >> 6).U)
      dut.seed.bits.data.poke(otherData.U)
      dut.seed.bits.unique.poke(true.B)
      dut.seed.bits.pfSource.poke(L2PfSource.CDP.U)
      dut.seed.bits.pfDepth.poke(2.U)
      tick(); dut.seed.valid.poke(false.B)
      dut.io.fromAlloc.alloc.REQ.poke(true.B)
      dut.io.fromAlloc.paddr.poke(pa.U)
      dut.io.UpRXREQ.Addr.poke(pa.U)
      dut.io.UpRXREQ.Opcode.poke(CCHIOpcode.StashShared.opcode.U)
      dut.io.UpRXREQ.SrcID.poke(1.U)
      dut.io.UpRXREQ.TxnID.poke((L2PfSource.PBOP << 4).U)
      dut.io.UpRXREQ.Size.poke(6.U)
      tick(); dut.io.fromAlloc.alloc.REQ.poke(false.B)
      while (reads == 0) tick()
      def beat(id: Int): Unit = {
        val f = dut.io.DnRXDAT.bits
        f.poke(0.U.asTypeOf(f)); f.Opcode.get.poke(4.U)
        f.Resp.get.poke((if (unique) CHIFieldResp.CompData_UC else CHIFieldResp.CompData_SC).U)
        f.DataID.get.poke(id.U); f.Data.get.poke((if (id == 0) low else high).U)
        f.DBID.get.poke(1.U)
        dut.io.DnRXDAT.valid.poke(true.B); tick(); dut.io.DnRXDAT.valid.poke(false.B)
      }
      def snoop(): Unit = {
        val snoopPA = address match {
          case "same-block" => pa + 8 // SNP Addr[2:0] differs, block PA is identical.
          case "neighbor" => pa + 64
          case "high-bit" => pa ^ (BigInt(1) << 40)
          case _ => pa
        }
        dut.io.pfSnoopAccepted.get.poke((address != "unaccepted").B)
        dut.io.DnRXSNP.Opcode.get.poke(op.U)
        dut.io.DnRXSNP.Addr.get.poke((snoopPA >> 3).U)
      }
      def endSnoop(): Unit = dut.io.pfSnoopAccepted.get.poke(false.B)
      beat(if (reverse) 2 else 0)
      while (acks == 0) tick()
      if (timing == "between-beats") { snoop(); tick(); endSnoop() }
      beat(if (reverse) 0 else 2)
      while (!flag(dut.io.pfFill.get.valid)) tick()
      dut.storeReady.expect(false.B)
      dut.io.pfFill.get.bits.data.expect(line.U)
      if (timing == "complete-held") {
        snoop(); tick(); endSnoop()
        for (_ <- 0 until 4) tick()
      }
      if (timing == "store-edge") snoop()
      val matched = address == "same" || address == "same-block"
      val killed = matched && invalidating.contains(op)
      val expectedUnique = unique && !(matched && downgrading.contains(op))
      val fill = dut.io.pfFill.get.bits
      println(s"PF_FILL_ADDRESS_EDGE op=$op timing=$timing address=$address unique=$unique reverse=$reverse actualUnique=${flag(fill.unique)} actualInvalidation=${flag(fill.snoopedInvalidation)} expectedUnique=$expectedUnique expectedInvalidation=$killed")
      fill.blockPA.expect((pa >> 6).U)
      fill.data.expect(line.U)
      fill.pfSource.expect(L2PfSource.PBOP.U)
      fill.pfDepth.expect(0.U)
      fill.unique.expect(expectedUnique.B)
      fill.snoopedInvalidation.expect(killed.B)
      dut.allowStore.poke(true.B)
      dut.storeReady.expect(true.B)
      dut.dropped.expect(killed.B)
      tick(); endSnoop(); dut.allowStore.poke(false.B)
      while (flag(dut.io.valid)) tick()
      for (_ <- 0 until 4) tick()
      assert(reads == 1 && stores == 1 && acks == 1 && drops == (if (killed) 1 else 0))
      dut.occupancy.expect((if (killed) 1 else 2).U)
      dut.stored.hit.expect((!killed).B)
      if (!killed) {
        dut.stored.line.data.expect(line.U)
        dut.stored.line.unique.expect(expectedUnique.B)
        dut.stored.line.snoopedInvalidation.expect(false.B)
        dut.stored.line.pfSource.expect(L2PfSource.PBOP.U)
        dut.stored.line.pfDepth.expect(0.U)
      }
      dut.lookupPA.poke((other >> 6).U)
      dut.stored.hit.expect(true.B)
      dut.stored.line.data.expect(otherData.U)
      dut.stored.line.unique.expect(true.B)
      dut.stored.line.pfSource.expect(L2PfSource.CDP.U)
      dut.stored.line.pfDepth.expect(2.U)
      println(s"PF_FILL_ADDRESS_PASS op=$op timing=$timing address=$address unique=$unique reverse=$reverse dropped=$killed storedUnique=$expectedUnique unrelatedResidentPreserved=true released=true cycle=$cycle")
    }
    println(s"PREFETCH_BUFFER_FILL_ADDRESS_PASS cases=${cases.size} overallValidationPassed=false")
  }
}
