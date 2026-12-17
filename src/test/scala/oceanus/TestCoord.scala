package oceanus

import chisel3._
import chisel3.simulator.{ChiselSim, HasSimulator}
import oceanus.chi._
import oceanus.chi.field.CHIFieldResp
import oceanus.compactchi.CCHIOpcode
import oceanus.l2._
import org.chipsalliance.cde.config._
import utility._
import xscache.oceanus.compactchi.{CCHIParameters, CCHIParametersKey}
import scala.collection.mutable

// Inject mapped MemReqSource values via the real Recv port. This exercises
// provenance, arbitration and the OFF lifecycle without training a predictor.
object CoordParams {
  def apply(): Parameters = new Config((_, _, _) => {
    case L2ParamsKey => L2Params(mshrSize = 8, ways = 4, sets = 32,
      replacement = "plru", prefetchBufferEntries = 0)
    case CHIParametersKey => CHIParameters(issue = EnumCHIIssue.E, nodeIdWidth = 11,
      reqAddrWidth = 48, dataWidth = 256)
    case CCHIParametersKey => CCHIParameters()
    case LogUtilsOptionsKey => LogUtilsOptions(enableDebug = false, enablePerf = true, fpgaPlatform = false)
    case PerfCounterOptionsKey => PerfCounterOptions(enablePerfPrint = true, enablePerfDB = false,
      perfLevel = XSPerfLevel.VERBOSE, 0)
  })
}

object TestCoord extends App with ChiselSim {
  Constantin.init(false)
  sys.props("oceanus.phase1a.ports") = "true"
  val cfg = new L2Configuration(8, true, Seq(0), pfRecvEnable = true,
    pfTlbEnable = true, pfTrainEnable = true)
  implicit val simulator: HasSimulator = PFSimulator.bounded
  simulate(new TestTop_L2Top(cfg)(CoordParams())) { dut =>
    val spec = CaseSpec("pfcoord", UpConfig(Seq(MasterId.t1p0),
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
              assert(yes(r.train) == expectedTrain, "demand training predicate mismatch")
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
    val requests = mutable.Map.empty[BigInt, UpRequestSpec]
    val returned = mutable.Map.empty[BigInt, Int].withDefaultValue(0)
    val comp = mutable.Set.empty[BigInt]
    var cycle = 0
    var nextTxn = 0
    var accepted = false
    var pendingSnoop: Option[(BigInt, Int)] = None
    def flag(x: Bool): Boolean = x.peek().litToBoolean
    def value(x: UInt): BigInt = x.peek().litValue
    def tick(): Unit = {
      assert(cycle < 40000, "pfcoord watchdog")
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
      if (flag(dut.io.chi.txreq.flitv)) {
        val f = dut.io.chi.txreq.flit
        val id = DnTxnID(value(f.TxnID.get)); val src = value(f.SrcID.get)
        val op = value(f.Opcode.get); val pa = value(f.Addr.get)
        dn.noteRequest(id)
        if (dn.isEvictReq(op)) rspQ.enqueue(PendingDnRsp(id, src, cycle + 12, dn.downstreamEvictRspOpcode(op)))
        else if (op == 0x0c) rspQ.enqueue(PendingDnRsp(id, src, cycle + 12, L2TopDownstreamOpcodes.Comp))
        else {
          assert(Set(2, 0x26, 7)(op.toInt), s"unexpected read $op")
          reads += ((pa, op))
          val resp = if (op == 2 && (pa & 64) == 0) CHIFieldResp.CompData_SC else CHIFieldResp.CompData_UC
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
      dn.stepWithCredits(cycle); cycle += 1
    }
    def drained: Boolean = dataQ.isEmpty && rspQ.isEmpty && ackQ.isEmpty && snpQ.isEmpty &&
      dut.observation.dirProbeBySlice.head.forall(p => !flag(p.valid))
    def drain(): Unit = {
      var quiet = 0
      while (quiet < 45) { tick(); quiet = if (drained) quiet + 1 else 0 }
    }
    def prefetch(pa: BigInt, wait: Boolean = true, source: Int = MemReqSource.Prefetch2L2Stream.id): Unit = {
      val recv = dut.io.pfRecv.get
      recv.addr_valid.poke(true.B); recv.pf_en.poke(true.B)
      recv.addr.poke(pa.U); recv.pf_source.poke(source.U)
      tick(); recv.addr_valid.poke(false.B)
      if (wait) drain()
    }
    def demand(pa: BigInt, op: BigInt = CCHIOpcode.ReadShared.opcode): Unit = {
      val readOnce = op == CCHIOpcode.ReadOnce.opcode
      val req = UpRequestSpec(if (readOnce) MasterId.t4p0 else MasterId.t1p0,
        nextTxn, if (readOnce) cfg.upstream.type4.head.nid else 0, 0, op, pa,
        expCompData = op != CCHIOpcode.MakeUnique.opcode)
      requests(nextTxn) = req; nextTxn += 1
      accepted = false; up.driveRead(req)
      if (!readOnce) dut.io.pfTrain.get.head.reqSource.poke(MemReqSource.CPULoadData.id.U)
      while (!accepted) tick()
      up.clearUpReq()
      drain()
      assert(if (op == CCHIOpcode.MakeUnique.opcode) comp(req.txnId) else returned(req.txnId) == 2)
    }
    def snoop(pa: BigInt, op: Int): Unit = {
      pendingSnoop = Some((pa, op)); while (pendingSnoop.nonEmpty) tick(); drain()
    }
    up.initInputs(); dn.initInputs()
    dut.io.pfRecv.get.poke(0.U.asTypeOf(dut.io.pfRecv.get))
    dut.log.dump.poke(false.B); dut.log.clean.poke(false.B)
    dut.reset.poke(true.B); dut.clock.step(8); dut.reset.poke(false.B); dn.activateRxLink()
    for (i <- 0 until 160) dn.stepWithCredits(i - 160)

    def dump(clear: Boolean = false): Unit = {
      dut.log.dump.poke(true.B); dut.log.clean.poke(clear.B); tick()
      dut.log.dump.poke(false.B); dut.log.clean.poke(false.B); tick()
    }
    val s=MemReqSource.Prefetch2L2Stream.id
    val v=MemReqSource.Prefetch2L2BOP.id
    val other=MemReqSource.Prefetch2L2PBOP.id
    val ru=CCHIOpcode.ReadUnique.opcode
    val mu=CCHIOpcode.MakeUnique.opcode
    val ro=CCHIOpcode.ReadOnce.opcode
    def sampled(x: Long): Boolean = {
      val a = (x >> 9) & 511
      val b = (x >> 18) & 511
      val c = (x >> 27) & 511
      (x & 511) == (a ^ (a >> 2) ^ b ^ (b >> 1) ^ c ^ (c >> 3) ^ (x >> 36))
    }
    def addr(idx: Int, set: Int) = BigInt(Iterator.from(10).map(x=>x.toLong*32+set)
      .filter(sampled).drop(idx).next())*64
    // Resident Stream followed by VBOP, then revisit after consumption.
    val a=addr(0,1)
    prefetch(a)
    prefetch(a,source=v)
    demand(a)
    prefetch(a,source=v)
    assert(reads.count(_._1==a)==1)
    // VBOP followed by Stream while waiting for the first data beat.
    val b=addr(0,2)
    prefetch(b,wait=false,source=v)
    while(!reads.exists(_._1==b)) tick()
    prefetch(b,wait=false,source=s)
    demand(b,ru)
    assert(reads.count(_._1==b)==1)
    // ReadOnce must leave the useful mark intact for MakeUnique.
    val c=addr(0,3)
    prefetch(c,source=v)
    demand(c,ro)
    prefetch(c)
    demand(c,mu)
    // Separate invalidation and replacement from a true same-life repeat.
    val d=addr(0,4)
    prefetch(d)
    snoop(d,0x09)
    prefetch(d,source=v)
    demand(d)
    val e=addr(0,5)
    prefetch(e)
    for(i <- 1 to 6) prefetch(addr(i,5),source=other)
    prefetch(e,source=v)
    assert(reads.count(_._1==e)==2)
    demand(e)
    // Keep one installed and one in flight across clean.
    val f=addr(0,6)
    val g=addr(0,7)
    prefetch(f)
    prefetch(g,wait=false,source=v)
    while(!reads.exists(_._1==g)) tick()
    dump(true)
    prefetch(g,wait=false)
    demand(f)
    demand(g)
    val h=addr(0,8)
    val j=addr(0,9)
    prefetch(h,wait=false); prefetch(j,wait=false,source=v)
    drain()
    demand(h); demand(j,ru)
    // Early demand arrives before the prefetch is installed.
    val k=addr(0,10)
    prefetch(k,wait=false)
    while(!reads.exists(_._1==k)) tick()
    demand(k)
    // Third-party owner with both target sources suppressed.
    val z=addr(0,11)
    prefetch(z,source=other)
    prefetch(z)
    prefetch(z,source=v)
    demand(z)
    prefetch(addr(0,12))
    // The two independent first sends above exercise simultaneous lanes.
    // Saturate same-line RBE and both queues, including overwrite and drain.
    val pressure = addr(0, 13)
    for (i <- 0 until 48) prefetch(pressure, wait=false, source=if (i % 2 == 0) s else v)
    drain()
    assert(reads.count(_._1 == pressure) == 1)
    demand(pressure)
    dump()
    println(s"COORD_PASS cycles=$cycle reads=${reads.size}")
  }
}
