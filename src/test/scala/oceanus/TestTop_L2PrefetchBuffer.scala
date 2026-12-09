package oceanus

import chisel3._
import chisel3.simulator.{ChiselSim, HasSimulator}
import chisel3.util._
import chisel3.util.experimental.BoringUtils
import oceanus.chi._
import oceanus.chi.field.CHIFieldResp
import oceanus.compactchi.CCHIOpcode
import oceanus.l2._
import org.chipsalliance.cde.config._
import utility._
import xscache.oceanus.compactchi.{CCHIParameters, CCHIParametersKey}
import scala.collection.mutable

object PrefetchBufferTestParams {
  def apply(entries: Int): Parameters = new Config((_, _, _) => {
    case L2ParamsKey => L2Params(mshrSize = 8, ways = 4, sets = 32,
      replacement = "plru", prefetchBufferEntries = entries)
    case CHIParametersKey => CHIParameters(issue = EnumCHIIssue.E, nodeIdWidth = 11,
      reqAddrWidth = 48, dataWidth = 256)
    case CCHIParametersKey => CCHIParameters()
    case LogUtilsOptionsKey => LogUtilsOptions(enableDebug = false, enablePerf = false, fpgaPlatform = false)
    case PerfCounterOptionsKey => PerfCounterOptions(enablePerfPrint = false, enablePerfDB = false,
      perfLevel = XSPerfLevel.VERBOSE, 0)
  })
}

// Existing standalone lifecycle App leaves Constantin in DPI mode. Initialize
// its file-mode constants without editing that frozen compatibility test.
object TestTop_L2PrefetchBufferLegacy extends App {
  Constantin.init(false)
  TestTop_L2Prefetched.main(Array("--case=bop-2c-readshared-sc", "--slices", "1"))
}

/** Exercises storage hazards without forcing cache tags or data. */
object TestTop_L2PrefetchBufferStorage extends App with ChiselSim {
  Constantin.init(false)
  implicit val simulator: HasSimulator = PFSimulator.bounded
  simulate(new L2PrefetchBuffer(2, 2)(PrefetchBufferTestParams(2))) { dut =>
    def flag(x: Bool): Boolean = x.peek().litToBoolean
    def idle(): Unit = {
      dut.io.fill.valid.poke(false.B)
      dut.io.fill.bits.poke(0.U.asTypeOf(dut.io.fill.bits))
      dut.io.lookup.foreach { q => q.valid.poke(false.B); q.bits.poke(0.U) }
      dut.io.consume.foreach(_.poke(false.B))
      dut.io.rxsnp.valid.poke(false.B)
      dut.io.rxsnp.bits.poke(0.U.asTypeOf(dut.io.rxsnp.bits))
    }
    def query(pa: BigInt, port: Int = 0): Boolean = {
      dut.io.lookup(port).valid.poke(true.B)
      dut.io.lookup(port).bits.poke((pa >> 6).U)
      flag(dut.io.result(port).hit)
    }
    def fill(pa: BigInt, data: BigInt = 123): Unit = {
      dut.io.fill.valid.poke(true.B)
      dut.io.fill.bits.blockPA.poke((pa >> 6).U)
      dut.io.fill.bits.data.poke(data.U)
      dut.io.fill.bits.unique.poke(true.B)
      dut.io.fill.bits.pfSource.poke(L2PfSource.PBOP.U)
      dut.io.fill.bits.pfDepth.poke(1.U)
    }
    def snoop(pa: BigInt, opcode: Int): Unit = {
      dut.io.rxsnp.valid.poke(true.B)
      dut.io.rxsnp.bits.Opcode.get.poke(opcode.U)
      dut.io.rxsnp.bits.Addr.get.poke((pa >> 3).U)
    }
    idle(); dut.reset.poke(true.B); dut.clock.step(4); dut.reset.poke(false.B)
    val a = BigInt("1234567880", 16)
    val b = a + 64
    val c = a + 128
    fill(a); dut.clock.step(); idle()
    assert(query(a + 56) && !query(b, 1), "lookup uses the full PA >> 6")
    assert(dut.io.result(0).line.data.peek().litValue == 123)
    fill(b, 456); dut.clock.step(); idle()
    fill(a, 999); assert(flag(dut.io.dropped)); dut.clock.step(); idle()
    assert(query(a) && dut.io.result(0).line.data.peek().litValue == 123, "duplicate preserves resident data")
    fill(c); assert(!flag(dut.io.dropped)); dut.clock.step(); idle()
    val survivor = if (query(a)) a else b
    val evicted = if (survivor == a) b else a
    assert(!query(evicted) && query(c) && query(survivor, 1) && dut.io.occupancy.peek().litValue == 2,
      "full buffer replaces exactly one resident slot")
    assert(query(survivor))
    dut.io.consume(0).poke(true.B)
    fill(evicted, 789); assert(!flag(dut.io.dropped)); dut.clock.step(); idle()
    assert(!query(survivor) && query(evicted, 1) && query(c), "released slot wins over resident victim")
    dut.io.consume(1).poke(true.B)
    dut.io.consume(0).poke(true.B)
    dut.clock.step(); idle()
    assert(dut.io.occupancy.peek().litValue == 0)

    val invalidating = Seq(0x07, 0x15, 0x09, 0x0a, 0x05, 0x06, 0x17, 0x16)
    val ignored = Seq(0x00, 0x01, 0x02, 0x03, 0x04, 0x08, 0x11, 0x12, 0x13, 0x14, 0x0b, 0x0c, 0x10)
    for (op <- ignored) {
      fill(a); dut.clock.step(); idle()
      snoop(a + 40, op); dut.clock.step(); idle()
      assert(query(a), s"non-invalidating snoop 0x${op.toHexString} must leave PF data alone")
    }
    for (op <- invalidating) {
      fill(a); dut.clock.step(); idle()
      snoop(a + 40, op)
      assert(!query(a), "invalidating snoop wins over a same-cycle lookup")
      fill(a); dut.clock.step(); idle()
      assert(!query(a), s"invalidating snoop 0x${op.toHexString} wins over same-PA fill")
    }
    snoop(a, 0x09); fill(b); dut.clock.step(); idle()
    assert(query(b), "unrelated snoop does not discard the incoming line")
    for (op <- Seq(0x02, 0x04, 0x01, 0x11, 0x12, 0x14); port <- 0 until 2) {
      idle(); dut.reset.poke(true.B); dut.clock.step(4); dut.reset.poke(false.B)
      fill(a, 123); dut.clock.step(); idle()
      fill(b, 456); dut.clock.step(); idle()
      snoop(a + 40, op)
      assert(query(a, port) && query(b, 1 - port))
      dut.io.result(port).line.unique.expect(false.B)
      dut.io.result(port).line.data.expect(123.U)
      dut.io.result(1 - port).line.unique.expect(true.B)
      dut.io.result(1 - port).line.data.expect(456.U)
      dut.io.consume(port).poke(true.B); dut.clock.step(); idle()
      assert(!query(a, port) && query(b, 1 - port))
      dut.io.occupancy.expect(1.U)
      dut.io.result(1 - port).line.unique.expect(true.B)
      dut.io.result(1 - port).line.data.expect(456.U)
      println(s"PF_DOWNGRADE_PORT_PASS op=$op port=$port consumedShared=true unrelatedDataAndUniquePreserved=true")
    }
    println("PREFETCH_BUFFER_STORAGE_PASS full/replace duplicate parallel-consume snoop-classification snoop-fill-priority")
  }
}

/** Unit boundary for the four Directory/PF combinations. Directory results
  * are input stimuli, while PF tags/data are filled and consumed normally.
  */
class PrefetchBufferDemandTop(implicit val p: Parameters) extends Module {
  val io = IO(new Bundle {
    val fill = Flipped(Decoupled(new L2PrefetchBuffer.Line))
    val request = Input(Bool())
    val rxsnp = Flipped(Valid(new oceanus.chi.bundle.CHIBundleSNP))
    val resultUnique = Output(Bool())
    val resultData = Output(UInt(512.W))
    val refillUnique = Output(Bool())
    val refillDone = Output(Bool())
    val rdDataUC = Output(Bool())
    val rdDataSC = Output(Bool())
    val dirHit = Input(Bool())
    val dirState = Input(UInt(2.W))
    val opcode = Input(UInt(8.W))
    val txreq = Output(Bool())
    val txOpcode = Output(UInt(8.W))
    val txAddr = Output(UInt(48.W))
    val pfHit = Output(Bool())
    val consume = Output(Bool())
    val refill = Output(Bool())
    val train = Output(Bool())
    val occupancy = Output(UInt(2.W))
  })
  val pipe = Module(new oceanus.l2.tshr.L2VPipeREQ(Seq.empty, 1))
  // Default every input leaf; the test overrides only its REQ/lookup inputs.
  def zeroInputs(data: Data): Unit = data match {
    case e: Element if chisel3.reflect.DataMirror.directionOf(e) == ActualDirection.Input =>
      e := 0.U.asTypeOf(e)
    case r: Record => r.elements.values.foreach(zeroInputs)
    case v: Vec[_] => v.foreach(zeroInputs)
    case _ =>
  }
  zeroInputs(pipe.io)
  val buffer = Module(new L2PrefetchBuffer(2, 1))
  buffer.io.fill <> io.fill
  buffer.io.rxsnp := io.rxsnp
  io.resultUnique := buffer.io.result(0).line.unique
  io.resultData := buffer.io.result(0).line.data
  io.refillUnique := BoringUtils.bore(pipe.pfRefillUnique)
  io.refillDone := BoringUtils.bore(pipe.pfRefillDone)
  io.rdDataUC := BoringUtils.bore(pipe.rd_data_UC)
  io.rdDataSC := BoringUtils.bore(pipe.rd_data_SC)
  buffer.io.lookup(0).valid := io.request
  buffer.io.lookup(0).bits := (0x10000 >> 6).U
  buffer.io.consume(0) := pipe.io.pfConsume
  pipe.io.pfResult := buffer.io.result(0)
  pipe.io.consts.pfSrcID := 1.U
  pipe.io.tshr_paddr := 0x10000.U
  pipe.io.tshr_dirResult.hit := io.dirHit
  pipe.io.tshr_dirResult.state := Mux(io.dirHit, io.dirState, L2Directory.MetaState.I)
  pipe.io.UpRXREQ.valid := io.request
  pipe.io.UpRXREQ.bits.Opcode := io.opcode
  io.txreq := pipe.io.DnTXREQ.valid
  io.txOpcode := pipe.io.DnTXREQ.bits.Opcode.get
  io.txAddr := pipe.io.DnTXREQ.bits.Addr.get
  pipe.io.UpRXREQ.bits.SrcID := 0.U
  pipe.io.UpRXREQ.bits.ExpCompData := true.B
  io.pfHit := buffer.io.result(0).hit
  io.consume := pipe.io.pfConsume
  io.refill := pipe.io.pfRefill
  io.train := pipe.io.bopTrain.valid
  io.occupancy := buffer.io.occupancy
}

object TestTop_L2PrefetchBufferDemand extends App with ChiselSim {
  Constantin.init(false)
  implicit val simulator: HasSimulator = PFSimulator.bounded
  simulate(new PrefetchBufferDemandTop()(PrefetchBufferTestParams(2))) { dut =>
    dut.io.rxsnp.valid.poke(false.B)
    dut.io.rxsnp.bits.poke(0.U.asTypeOf(dut.io.rxsnp.bits))
    dut.io.opcode.poke(CCHIOpcode.ReadShared.U)
    dut.io.dirState.poke(L2Directory.MetaState.S)
    for (cacheHit <- Seq(false, true); bufferHit <- Seq(false, true)) {
      dut.io.request.poke(false.B); dut.io.dirHit.poke(cacheHit.B)
      dut.io.fill.valid.poke(false.B); dut.io.fill.bits.poke(0.U.asTypeOf(dut.io.fill.bits))
      dut.reset.poke(true.B); dut.clock.step(4); dut.reset.poke(false.B)
      if (bufferHit) {
        dut.io.fill.valid.poke(true.B); dut.io.fill.bits.blockPA.poke((0x10000 >> 6).U)
        dut.io.fill.bits.data.poke(123.U)
        dut.clock.step(); dut.io.fill.valid.poke(false.B)
      }
      dut.io.request.poke(true.B)
      dut.io.pfHit.expect(bufferHit.B)
      dut.io.consume.expect(bufferHit.B)
      dut.io.refill.expect((!cacheHit && bufferHit).B)
      dut.io.train.expect((!cacheHit).B)
      dut.clock.step(); dut.io.request.poke(false.B)
      dut.io.occupancy.expect(0.U)
    }
    // Real REQ + real PF tags: SC and UC are both discarded for RU/MU.
    // Keep an unrelated line resident to catch any broad invalidation.
    for ((op,chiOp) <- Seq((CCHIOpcode.ReadUnique.opcode,7),(CCHIOpcode.MakeUnique.opcode,12));
         unique <- Seq(false,true); state <- Seq(0,1,2)) {
      dut.io.request.poke(false.B);dut.io.dirHit.poke((state!=0).B)
      dut.io.dirState.poke(state.U);dut.io.opcode.poke(op.U)
      dut.io.fill.valid.poke(false.B);dut.io.fill.bits.poke(0.U.asTypeOf(dut.io.fill.bits))
      dut.reset.poke(true.B);dut.clock.step(4);dut.reset.poke(false.B)
      for(pa<-Seq(0x10000,0x10040)) {
        dut.io.fill.valid.poke(true.B);dut.io.fill.bits.blockPA.poke((pa>>6).U)
        dut.io.fill.bits.data.poke(123.U);dut.io.fill.bits.unique.poke(unique.B)
        dut.clock.step();dut.io.fill.valid.poke(false.B)
      }
      dut.io.occupancy.expect(2.U)
      dut.io.request.poke(true.B)
      dut.io.pfHit.expect(true.B);dut.io.consume.expect(true.B);dut.io.refill.expect(false.B)
      dut.clock.step();dut.io.request.poke(false.B)
      dut.io.occupancy.expect(1.U)
      // Querying A after the consumption edge must miss; B's slot remains.
      dut.io.request.poke(true.B);dut.io.pfHit.expect(false.B);dut.io.request.poke(false.B)
      var issued=false
      for(_<-0 until 8) {
        dut.io.refill.expect(false.B)
        if(dut.io.txreq.peek().litToBoolean) {
          issued=true;dut.io.txOpcode.expect(chiOp.U);dut.io.txAddr.expect(0x10000.U)
        }
        dut.clock.step()
      }
      assert(issued==(state<2),s"normal Directory path op=$op unique=$unique state=$state issued=$issued")
      println(s"PF_EXCLUSIVE_DIRECTORY_PASS op=$chiOp unique=$unique state=$state sameCycleRefill=false consumed=true targetAbsent=true unrelatedOccupancy=1 downstream=$issued")
    }
    println("PREFETCH_BUFFER_DEMAND_PASS all-four-combinations double-hit-invalidates miss-training-preserved")
  }
}

/** Real PF lookup and REQ permission latch, including the consumption edge. */
object TestTop_L2PrefetchBufferSameCycle extends App with ChiselSim {
  Constantin.init(false)
  implicit val simulator: HasSimulator = PFSimulator.bounded
  simulate(new PrefetchBufferDemandTop()(PrefetchBufferTestParams(2))) { dut =>
    // Six to-shared snoops use the production classification; the first is SnpClean.
    val downgrading = Seq(0x02, 0x04, 0x01, 0x11, 0x12, 0x14)
    for (op <- downgrading; timing <- Seq("same-cycle", "resident-earlier", "unrelated")) {
      dut.io.request.poke(false.B); dut.io.dirHit.poke(false.B)
      dut.io.dirState.poke(L2Directory.MetaState.I)
      dut.io.opcode.poke(CCHIOpcode.ReadShared.U)
      dut.io.fill.valid.poke(false.B); dut.io.fill.bits.poke(0.U.asTypeOf(dut.io.fill.bits))
      dut.io.rxsnp.valid.poke(false.B); dut.io.rxsnp.bits.poke(0.U.asTypeOf(dut.io.rxsnp.bits))
      dut.reset.poke(true.B); dut.clock.step(4); dut.reset.poke(false.B)
      for (pa <- Seq(0x10000, 0x10040)) {
        dut.io.fill.valid.poke(true.B); dut.io.fill.bits.blockPA.poke((pa >> 6).U)
        dut.io.fill.bits.data.poke(123.U); dut.io.fill.bits.unique.poke(true.B)
        dut.clock.step(); dut.io.fill.valid.poke(false.B)
      }
      dut.io.occupancy.expect(2.U)
      dut.io.rxsnp.valid.poke(true.B); dut.io.rxsnp.bits.Opcode.get.poke(op.U)
      dut.io.rxsnp.bits.Addr.get.poke(((if (timing == "unrelated") 0x10040 else 0x10000) >> 3).U)
      if (timing == "resident-earlier") {
        dut.clock.step(); dut.io.rxsnp.valid.poke(false.B)
        dut.io.occupancy.expect(2.U) // Resident downgrade retains data and valid.
      }
      dut.io.request.poke(true.B)
      dut.io.pfHit.expect(true.B); dut.io.consume.expect(true.B); dut.io.refill.expect(true.B)
      dut.io.resultData.expect(123.U)
      val unique = timing == "unrelated"
      println(s"PF_DOWNGRADE_CONSUME_EDGE op=$op timing=$timing hit=true consume=true refill=true resultUnique=${dut.io.resultUnique.peek().litToBoolean} expectedUnique=$unique")
      dut.io.resultUnique.expect(unique.B)
      dut.clock.step(); dut.io.request.poke(false.B); dut.io.rxsnp.valid.poke(false.B)
      dut.io.occupancy.expect(1.U); dut.io.refillDone.expect(true.B)
      dut.io.refillUnique.expect(unique.B)
      dut.io.rdDataUC.expect(unique.B); dut.io.rdDataSC.expect((!unique).B)
      dut.io.request.poke(true.B); dut.io.pfHit.expect(false.B); dut.io.request.poke(false.B)
      dut.clock.step(6)
      println(s"PF_DOWNGRADE_CONSUME_PASS op=$op timing=$timing refillUnique=$unique rdDataUC=$unique rdDataSC=${!unique} unrelatedOccupancy=1")
    }
    println("PREFETCH_BUFFER_SAME_CYCLE_PASS six-opcodes same-cycle resident-earlier unrelated")
  }
}

class PrefetchBufferTop(cfg: L2Configuration)(implicit p: Parameters) extends TestTop_L2Top(cfg) {
  val occupancy = IO(Output(UInt(8.W)))
  val drop = IO(Output(Bool()))
  val refill = IO(Output(Vec(nMSHR, Bool())))
  val consume = IO(Output(Vec(nMSHR, Bool())))
  val query = IO(Output(Vec(nMSHR, Bool())))
  val queryHit = IO(Output(Vec(nMSHR, Bool())))
  val requestPA = IO(Output(Vec(nMSHR, UInt(48.W))))
  val scans = IO(Output(Vec(nMSHR, Valid(new L2CDPLine))))
  val readDepth = IO(Output(Vec(nMSHR, UInt(2.W))))
  val writeDepth = IO(Output(Vec(nMSHR, UInt(2.W))))
  val slice = module.slices.head
  occupancy := BoringUtils.bore(slice.prefetchBuffer.get.io.occupancy)
  drop := BoringUtils.bore(slice.prefetchBuffer.get.io.dropped)
  slice.tshrs.zipWithIndex.foreach { case (t, i) =>
    refill(i) := BoringUtils.bore(t.pfRefill)
    consume(i) := BoringUtils.bore(t.io.pfConsume.get)
    query(i) := BoringUtils.bore(t.io.pfLookup.get.valid)
    queryHit(i) := BoringUtils.bore(t.io.pfResult.get.hit)
    requestPA(i) := BoringUtils.bore(t.tshr_paddr)
    scans(i) := BoringUtils.bore(t.io.cdpData)
    readDepth(i) := BoringUtils.bore(t.proxyDir.io.fromDir.META.cdpPfDepth)
    writeDepth(i) := BoringUtils.bore(t.vPipeREQ.io.tshr_meta_write_meta.cdpPfDepth)
  }
}

/** Real receiver -> CHI -> PF buffer -> demand -> normal Directory/DS refill. */
object TestTop_L2PrefetchBuffer extends App with ChiselSim {
  Constantin.init(false)
  val readOnceProvenance = args.contains("--readonce-provenance")
  val observe = args.contains("--observe") || readOnceProvenance
  if (observe) {
    sys.props("oceanus.phase1a.ports") = "true"
    sys.props("oceanus.phase1c2.depth") = "true"
  }
  val cfg = new L2Configuration(8, true, Seq(0), pfRecvEnable = true,
    pfTlbEnable = observe, pfTrainEnable = observe)
  implicit val simulator: HasSimulator = PFSimulator.bounded
  simulate(new PrefetchBufferTop(cfg)(PrefetchBufferTestParams(2))) { dut =>
    val spec = CaseSpec("prefetch-buffer", UpConfig(Seq(MasterId.t1p0),
      ExplicitRequestStream(Seq.empty, Seq.empty), SnoopPolicy.SnpRespI),
      DnConfig(FixedLatency(25), FixedOutstanding(64), ImmediateCreditPolicy()),
      12000, (0, 12000), Seq.empty)
    val up = new L2TopUpstreamModel(dut, spec)
    val dn = new L2TopDownstreamModel(dut, spec) {
      // The legacy helper assumes combinational global training arbitration;
      // this checkout has a one-entry slice queue. Check that real boundary
      // independently here, leaving the shared helper and RTL unchanged.
      override val trainChecker = new L2TopTrainChecker(dut) {
        private val trainPending = mutable.Queue.empty[(BigInt, BigInt, BigInt, Boolean)]
        private def read(x: UInt): BigInt = x.peek().litValue
        private def yes(x: Bool): Boolean = x.peek().litToBoolean
        private def event(e: L2PrefetchTrain): (BigInt, BigInt, BigInt, Boolean) =
          (read(e.paddr), read(e.vaddr.get), read(e.reqSource.get), yes(e.trainEnable.get))
        override def sample(cycle: Int): Unit = dut.trainObservation.foreach { obs =>
          if (dut.reset.peek().litValue != 0) trainPending.clear()
          else {
            assert(yes(obs.globalValid) == trainPending.nonEmpty, s"buffered training valid mismatch at $cycle")
            if (yes(obs.globalValid)) assert(event(obs.globalEvent) == trainPending.dequeue())
            obs.req.head.foreach { r => if (yes(r.execute)) {
              val readOp = Set(CCHIOpcode.ReadShared.opcode, CCHIOpcode.ReadUnique.opcode,
                CCHIOpcode.MakeUnique.opcode)(read(r.opcode).toInt)
              val expectedTrain = read(r.src) != cfg.pfSrcID && readOp && (!yes(r.hit) || yes(r.prefetched))
              assert(yes(r.train) == expectedTrain, "PF storage changed demand training predicate")
              if (expectedTrain) {
                assert(read(r.event.paddr) == read(r.addr))
                assert(read(r.event.vaddr.get) == ((read(r.context.vpn) << 6) | ((read(r.addr) >> 6) & 63)))
                assert(read(r.event.reqSource.get) == read(r.context.reqSource))
                assert(yes(r.event.trainEnable.get) == yes(r.context.trainEnable))
              }
            }}
            val eligible = obs.req.head.filter(r => yes(r.train) && yes(r.event.trainEnable.get))
            assert(yes(obs.sliceValid.head) == eligible.nonEmpty)
            if (eligible.nonEmpty) {
              assert(event(obs.sliceEvent.head) == event(eligible.head.event))
              trainPending.enqueue(event(obs.sliceEvent.head))
            }
          }
        }
      }
    }
    val dataQ = mutable.Queue.empty[PendingDnComp]
    val rspQ = mutable.Queue.empty[PendingDnRsp]
    val ackQ = mutable.Queue.empty[PendingUpAck]
    val snpQ = mutable.Queue.empty[PendingSnpRsp]
    val reads = mutable.ArrayBuffer.empty[(BigInt, BigInt)]
    val tags = mutable.ArrayBuffer.empty[BigInt]
    val refills = mutable.ArrayBuffer.empty[BigInt]
    val dirResults = mutable.ArrayBuffer.empty[(BigInt, Boolean)]
    val directoryMeta = mutable.ArrayBuffer.empty[(BigInt, Boolean, BigInt, BigInt)]
    val tagMeta = mutable.ArrayBuffer.empty[(BigInt, BigInt, BigInt)]
    val training = mutable.ArrayBuffer.empty[(BigInt, BigInt, Boolean, Boolean, Boolean)]
    val requests = mutable.Map.empty[BigInt, UpRequestSpec]
    val returned = mutable.Map.empty[BigInt, Int].withDefaultValue(0)
    val comp = mutable.Set.empty[BigInt]
    val snooped = mutable.ArrayBuffer.empty[BigInt]
    val scans = mutable.ArrayBuffer.empty[(BigInt, Boolean, BigInt, BigInt)]
    var cycle = 0
    var nextTxn = 0
    var dropped = 0
    var dsWrites = 0
    var accepted = false
    var pendingSnoop: Option[(BigInt, Int)] = None
    def flag(x: Bool): Boolean = x.peek().litToBoolean
    def value(x: UInt): BigInt = x.peek().litValue
    def tick(): Unit = {
      assert(cycle < 12000, "PF buffer watchdog")
      up.clearResponses(); dn.clearResponses()
      ackQ.headOption.foreach { a => up.driveUpCompAck(a.upDBID, 0); ackQ.dequeue() }
      if (!flag(dut.io.t1p.head.UpRSP.valid)) snpQ.headOption.foreach { s =>
        up.driveUpSnpResp(s.snpTxnID, s.tgtId); snpQ.dequeue()
      }
      dataQ.dequeueFirst(p => p.due <= cycle && dn.canDriveRxDat).foreach { p =>
        dn.driveDnData(p); dn.noteResponse(p.dnTxnID, p.beat == 1, cycle)
      }
      rspQ.dequeueFirst(p => p.due <= cycle && dn.canDriveRxRsp).foreach { p =>
        dn.driveDnRsp(p); dn.noteResponse(p.dnTxnID, true, cycle)
      }
      if (pendingSnoop.nonEmpty && dn.canDriveRxSnp) {
        val (pa, op) = pendingSnoop.get
        val f = dut.io.chi.rxsnp.flit
        dut.io.chi.rxsnp.flitv.poke(true.B); dut.io.chi.rxsnp.flitpend.poke(true.B)
        f.poke(0.U.asTypeOf(f)); f.Opcode.get.poke(op.U)
        f.Addr.get.poke((pa >> 3).U); f.SrcID.get.poke(0.U); f.TxnID.get.poke(1.U)
        f.DoNotGoToSD_DoNotDataPull.get.poke(3.U)
        pendingSnoop = None
      }
      if (flag(dut.io.t1p.head.UpREQ.valid) && flag(dut.io.t1p.head.UpREQ.ready)) accepted = true
      if (flag(dut.io.t4p.head.UpREQ.valid) && flag(dut.io.t4p.head.UpREQ.ready)) accepted = true
      if (flag(dut.drop)) dropped += 1
      dut.refill.zip(dut.requestPA).foreach { case (v, pa) => if (flag(v)) refills += value(pa) }
      dut.scans.foreach { scan => if (flag(scan.valid)) {
        val s = scan.bits; val pa = value(s.paddr)
        assert(value(s.data) == ((dn.referenceData(pa, 1) << 256) | dn.referenceData(pa, 0)),
          s"CDP scan lost PF line PA=0x${pa.toString(16)}")
        scans += ((pa, flag(s.isHit), value(s.pfSource), value(s.pfDepth)))
      }}
      dut.trainObservation.foreach(_.req.head.foreach { r => if (flag(r.execute)) {
        training += ((value(r.addr), value(r.opcode), flag(r.train), flag(r.hit), flag(r.prefetched)))
      }})
      dut.observation.dirProbeBySlice.head.zipWithIndex.foreach { case (p,i) =>
        if (flag(p.tagWrite)) {
          tags += value(p.tshrPaddr)
          tagMeta += ((value(p.tshrPaddr), value(p.metaWrReqMetaPfSource), value(dut.writeDepth(i))))
        }
        if (flag(p.dirRdResp)) {
          dirResults += ((value(p.tshrPaddr), flag(p.fromDirMetaHit)))
          directoryMeta += ((value(p.tshrPaddr), flag(p.fromDirMetaHit), value(p.fromDirMetaPfSource), value(dut.readDepth(i))))
        }
        if (flag(p.dsReqWb) && flag(p.dsWbArbComp)) dsWrites += 1
      }
      if (flag(dut.io.chi.txreq.flitv)) {
        val f = dut.io.chi.txreq.flit
        val id = DnTxnID(value(f.TxnID.get)); val src = value(f.SrcID.get)
        val op = value(f.Opcode.get); val pa = value(f.Addr.get)
        dn.noteRequest(id)
        if (dn.isEvictReq(op)) rspQ.enqueue(PendingDnRsp(id, src, cycle + 12, dn.downstreamEvictRspOpcode(op)))
        else if (op == 0x0c) rspQ.enqueue(PendingDnRsp(id, src, cycle + 12, L2TopDownstreamOpcodes.Comp))
        else {
          val isPF = dut.observation.dirProbeBySlice.head.exists(p =>
            flag(p.valid) && value(p.tshrPaddr)==pa && value(p.pRxReqSrcID)==cfg.pfSrcID)
          assert(op==(if(isPF)BigInt(0x02) else BigInt(0x26)),
            s"unexpected downstream read opcode=$op PA=$pa isPF=$isPF")
          reads += ((pa, op))
          val resp = if ((pa & 64) == 0) CHIFieldResp.CompData_SC else CHIFieldResp.CompData_UC
          dataQ.enqueue(PendingDnComp(id, src, cycle + 25, 0, resp, addr = pa),
            PendingDnComp(id, src, cycle + 29, 1, resp, addr = pa))
        }
      }
      for (port <- dut.io.t1p) {
        if (flag(port.DnDAT.valid) && flag(port.DnDAT.ready)) {
          val f = port.DnDAT.bits; val txn = value(f.TxnID); val beat = value(f.DataID).toInt
          val req = requests(txn)
          assert(value(f.Data) == dn.referenceData(req.addr, beat), s"PF demand data mismatch PA=${req.addr} beat=$beat")
          returned(txn) += 1
          if (beat == 1) ackQ.enqueue(PendingUpAck(0, UpDBID(value(f.DBID)), UpTxnID(txn), cycle + 1, 0))
        }
        if (flag(port.DnRSP.valid) && flag(port.DnRSP.ready)) {
          val f = port.DnRSP.bits; val txn = value(f.TxnID)
          assert(requests(txn).opcode == CCHIOpcode.MakeUnique.opcode)
          comp += txn
          ackQ.enqueue(PendingUpAck(0, UpDBID(value(f.DBID)), UpTxnID(txn), cycle + 1, 0))
        }
        if (flag(port.DnSNP.valid) && flag(port.DnSNP.ready)) snpQ.enqueue(PendingSnpRsp(
          SnpTxnID(value(port.DnSNP.bits.TxnID)), value(port.DnSNP.bits.SrcID), cycle + 1))
      }
      for (port <- dut.io.t4p) {
        if (flag(port.DnDAT.valid) && flag(port.DnDAT.ready)) {
          val f = port.DnDAT.bits; val txn = value(f.TxnID); val beat = value(f.DataID).toInt
          assert(value(f.Data) == dn.referenceData(requests(txn).addr, beat))
          returned(txn) += 1
        }
      }
      if (flag(dut.io.chi.txrsp.flitv) && value(dut.io.chi.txrsp.flit.Opcode.get) == 1) snooped += 1
      dn.stepWithCredits(cycle); cycle += 1
    }
    def drained: Boolean = dataQ.isEmpty && rspQ.isEmpty && ackQ.isEmpty && snpQ.isEmpty &&
      dut.observation.dirProbeBySlice.head.forall(p => !flag(p.valid))
    def drain(): Unit = {
      var quiet = 0
      while (quiet < 20) { tick(); quiet = if (drained) quiet + 1 else 0 }
    }
    def prefetch(pa: BigInt, wait: Boolean = true, source: Int = MemReqSource.Prefetch2L2CDP.id, depth: Int = 1): Unit = {
      val recv = dut.io.pfRecv.get
      recv.addr_valid.poke(true.B); recv.pf_en.poke(true.B)
      dut.testDepth.foreach(_.poke(depth.U))
      recv.addr.poke(pa.U); recv.pf_source.poke(source.U)
      tick(); recv.addr_valid.poke(false.B)
      if (wait) drain()
    }
    def demand(pa: BigInt, op: BigInt = CCHIOpcode.ReadShared.opcode, stallReturn: Boolean = false): Unit = {
      val readOnce = op == CCHIOpcode.ReadOnce.opcode
      val req = UpRequestSpec(if (readOnce) MasterId.t4p0 else MasterId.t1p0,
        nextTxn, if (readOnce) cfg.upstream.type4.head.nid else 0, 0, op, pa,
        expCompData = op != CCHIOpcode.MakeUnique.opcode)
      requests(nextTxn) = req; nextTxn += 1
      if (stallReturn) dut.io.t1p.head.DnDAT.ready.poke(false.B)
      accepted = false; up.driveRead(req)
      while (!accepted) tick()
      up.clearUpReq()
      if (stallReturn) {
        val beforeWrites = dsWrites
        var held: Option[(BigInt, BigInt)] = None
        for (_ <- 0 until 40) {
          val port = dut.io.t1p.head.DnDAT
          if (flag(port.valid)) {
            val beat = (value(port.bits.Data), value(port.bits.DataID))
            held.foreach(old => assert(beat == old, "PF return changed under backpressure"))
            held = Some(beat)
          }
          tick()
        }
        assert(held.nonEmpty && dsWrites > beforeWrites && value(dut.occupancy) == 0,
          "demand TSHR must retain PF data after L2 commit while its return is stalled")
        dut.io.t1p.head.DnDAT.ready.poke(true.B)
      }
      drain()
      assert(if (op == CCHIOpcode.MakeUnique.opcode) comp(req.txnId) else returned(req.txnId) == 2)
    }
    def snoop(pa: BigInt, op: Int): Unit = {
      pendingSnoop = Some((pa, op)); while (pendingSnoop.nonEmpty) tick(); drain()
    }
    up.initInputs(); dn.initInputs()
    dut.io.pfRecv.get.poke(0.U.asTypeOf(dut.io.pfRecv.get))
    dut.testDepth.foreach(_.poke(1.U))
    dut.log.dump.poke(false.B); dut.log.clean.poke(false.B)
    dut.reset.poke(true.B); dut.clock.step(8); dut.reset.poke(false.B); dn.activateRxLink()
    for (i <- 0 until 160) dn.stepWithCredits(i - 160)

    val a = BigInt(0x10000)
    prefetch(a)
    assert(reads.toSeq == Seq((a, BigInt(2))), "internal PF must issue CHI ReadClean (0x02)")
    assert(tags.isEmpty && dsWrites == 0 && value(dut.occupancy) == 1, "PF must not allocate L2")
    prefetch(a)
    assert(reads.size == 1, "resident PF duplicate must not read downstream")
    demand(a, stallReturn = true)
    assert(reads.size == 1 && refills.toSeq == Seq(a) && tags.toSeq == Seq(a))
    assert(value(dut.occupancy) == 0 && dirResults.contains((a, false)))
    if (observe) assert(scans.filter(_._1 == a).toSeq ==
      Seq((a, false, BigInt(L2PfSource.CDP), BigInt(1)), (a, true, BigInt(L2PfSource.CDP), BigInt(1))))
    val beforeRefills = refills.size
    demand(a)
    assert(reads.size == 1 && refills.size == beforeRefills && dirResults.last == ((a, true)))

    for ((pa, op) <- Seq((a + 64, CCHIOpcode.ReadShared.opcode),
      (a + 128, CCHIOpcode.ReadUnique.opcode), (a + 192, CCHIOpcode.MakeUnique.opcode))) {
      prefetch(pa); val n = reads.size; demand(pa, op)
      assert(reads.size == n && refills.last == pa && tags.last == pa)
    }
    val late = a + 256
    prefetch(late, wait = false)
    while (!reads.exists(_._1 == late)) tick()
    demand(late)
    assert(reads.count(_._1 == late) == 1 && refills.count(_ == late) == 1)
    if (observe) assert(scans.filter(_._1 == late).toSeq == Seq((late, false, BigInt(0), BigInt(0))),
      "queued demand owns exactly one merged CDP refill scan")

    val readOncePA = a + 640
    prefetch(readOncePA); val readOnceReads = reads.size
    demand(readOncePA, CCHIOpcode.ReadOnce.opcode)
    assert(reads.size == readOnceReads && refills.last == readOncePA && tags.last == readOncePA)

    val keep = a + 320
    prefetch(keep); snoop(keep, 0x01)
    assert(value(dut.occupancy) == 1 && snooped.nonEmpty, "shared snoop passes to L2 and leaves PF intact")
    val n = reads.size; demand(keep); assert(reads.size == n)
    val kill = a + 384
    prefetch(kill); snoop(kill, 0x09)
    assert(value(dut.occupancy) == 0)
    val k = reads.size; demand(kill); assert(reads.size == k + 1, "invalidated PF must miss")

    val f0 = a + 448; val f1 = a + 512; val f2 = a + 576
    prefetch(f0); prefetch(f1)
    val tagCount = tags.size; val writeCount = dsWrites
    prefetch(f2)
    assert(value(dut.occupancy) == 2 && dropped == 1 && tags.size == tagCount && dsWrites == writeCount)
    val fullReads = reads.size
    demand(f0); demand(f1)
    assert(reads.size == fullReads && value(dut.occupancy) == 0)
    demand(f2)
    assert(reads.size == fullReads + 1 && drained, "dropped PF releases TSHR and demand can retry normally")
    println(s"PREFETCH_BUFFER_TOP_PASS observe=$observe cycle=$cycle reads=${reads.size} localRefills=${refills.size} drops=$dropped scans=${scans.size}")
    if (readOnceProvenance) {
      var index = 0
      val sources = Seq((MemReqSource.Prefetch2L2BOP.id, L2PfSource.BOP, 0),
        (MemReqSource.Prefetch2L2PBOP.id, L2PfSource.PBOP, 1),
        (MemReqSource.Prefetch2L2CDP.id, L2PfSource.CDP, 2))
      for ((external,source,depth) <- sources; op <- Seq(CCHIOpcode.ReadShared.opcode,
          CCHIOpcode.ReadUnique.opcode, CCHIOpcode.MakeUnique.opcode)) {
        val pa = BigInt(0x30040) + index*128; index+=1
        def useful: BigInt = value(dut.observation.bopPerfCountBySliceSource.head(source)(L2BOPPerf.Useful))
        def lastMeta = directoryMeta.filter(_._1==pa).last
        val beforeUseful=useful
        prefetch(pa,source=external,depth=depth)
        val beforeReads=reads.size;val beforeRefills=refills.size
        demand(pa,CCHIOpcode.ReadOnce.opcode)
        assert(reads.size==beforeReads && refills.size==beforeRefills+1 && value(dut.occupancy)==0)
        assert(tagMeta.filter(_._1==pa).last==((pa,BigInt(source),BigInt(depth))),
          s"ReadOnce lost PF provenance: PA=0x${pa.toString(16)} tag=${tagMeta.filter(_._1==pa)} expected=$source/$depth")
        assert(useful==beforeUseful,"ReadOnce must not count as prefetch-useful")
        // A second real Directory read verifies SRAM provenance persistence.
        demand(pa,CCHIOpcode.ReadOnce.opcode)
        assert(lastMeta==((pa,true,BigInt(source),BigInt(depth))))
        assert(reads.size==beforeReads && refills.size==beforeRefills+1 && useful==beforeUseful)
        assert(training.filter(x=>x._1==pa && x._2==CCHIOpcode.ReadOnce.opcode).map(_._3).toSeq==
          Seq(false,false),s"ReadOnce training events: ${training.filter(_._1==pa)}")
        demand(pa,op)
        assert(lastMeta==((pa,true,BigInt(source),BigInt(depth))))
        assert(training.filter(_._1==pa).last==((pa,BigInt(op),true,true,true)))
        assert(useful==beforeUseful+1,"first RS/RU/MU must consume the retained prefetch identity exactly once")
        if(op!=CCHIOpcode.MakeUnique.opcode)assert(scans.filter(x=>x._1==pa && x._2).toSeq==
          Seq((pa,true,BigInt(source),BigInt(depth))),"CDP first-hit scan lost retained source/depth")
        demand(pa)
        assert(lastMeta==((pa,true,BigInt(0),BigInt(0))))
        assert(!training.filter(_._1==pa).last._3 && useful==beforeUseful+1)
        assert(reads.size==beforeReads && refills.size==beforeRefills+1 && drained)
        println(s"READONCE_PROVENANCE_PASS source=$source depth=$depth consumer=$op readOnceTrain=0 consumerTrain=1 usefulDelta=1 extraReads=0 localRefills=1 released=true")
      }
    }

  }
}
