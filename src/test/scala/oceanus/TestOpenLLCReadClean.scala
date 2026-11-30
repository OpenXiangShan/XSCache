package oceanus

import chisel3._
import chisel3.reflect.DataMirror
import chisel3.simulator.{ChiselSim, HasSimulator}
import chisel3.util._
import chisel3.util.experimental.BoringUtils
import org.chipsalliance.cde.config.{Config, Parameters}
import xscache.chi._
import xscache.coupledL2.L2Param
import xscache.openLLC._
import scala.collection.mutable

/** Full Slice, including real directory SRAM, DS, request/snoop/refill/memory/
  * response units and CHI beat serialization. Observation taps never drive state.
  */
class ReadCleanSliceHarness(implicit p: Parameters) extends LLCModule {
  val slice = Module(new Slice())
  val io = IO(new Bundle {
    val rn = Flipped(new DecoupledPortIO)
    val sn = new DecoupledNoSnpPortIO
    val snpMask = Output(Vec(numRNs, Bool()))
    val query = Output(Valid(new Task()))
    val directory = Output(new DirResult())
    val writes = Output(new DirWriteIO())
    val busy = Output(Bool())
    val responses = Output(UInt(log2Ceil(mshrs.response + 1).W))
  })
  io.rn <> slice.io.in
  io.sn <> slice.io.out
  io.snpMask := slice.io.snpMask
  io.query := BoringUtils.bore(slice.mainPipe.task_s3)
  io.directory := BoringUtils.bore(slice.mainPipe.io.dirResp_s3)
  io.writes := BoringUtils.bore(slice.mainPipe.io.dirWReq_s3)
  val resp = BoringUtils.bore(slice.responseUnit.io.respInfo)
  io.responses := PopCount(resp.map(_.valid))
  io.busy := BoringUtils.bore(slice.reqBuf.buffer).map(_.valid).reduce(_ || _) ||
    BoringUtils.bore(slice.mainPipe.io.pipeInfo).valids.asUInt.orR ||
    resp.map(_.valid).reduce(_ || _) ||
    BoringUtils.bore(slice.refillUnit.io.refillInfo).map(_.valid).reduce(_ || _) ||
    BoringUtils.bore(slice.snpUnit.io.snpInfo).map(_.valid).reduce(_ || _) ||
    BoringUtils.bore(slice.memUnit.io.memInfo).map(_.valid).reduce(_ || _) ||
    io.rn.rx.dat.valid || io.rn.rx.rsp.valid
}

object ReadCleanTestConfig extends ChiselSim {
  def apply(rns: Int, entries: Int = 8): Parameters = new Config((_, _, _) => {
    case OpenLLCParamKey => OpenLLCParam(ways = 4, sets = 16, banks = 1,
      clientCaches = Seq.fill(rns)(L2Param(ways = 4, sets = 16)),
      mshrs = ResourceConfig(entries, entries, entries, entries), enablePerf = false,
      enableRollingDB = false, enableCHILog = false, elaboratedTopDown = false)
    case CHIIssue => Issue.Eb
    case CHIDataCheckKey => "none"
    case CHIPoisonKey => false
    case utility.LogUtilsOptionsKey => utility.LogUtilsOptions(false, false, false)
    case utility.PerfCounterOptionsKey => utility.PerfCounterOptions(false, false, utility.XSPerfLevel.VERBOSE, 0)
  })
  def zero(x: Data): Unit = x match {
    case e: Bool if DataMirror.directionOf(e) == ActualDirection.Input => e.poke(false.B)
    case e: UInt if e.getWidth > 0 && DataMirror.directionOf(e) == ActualDirection.Input => e.poke(0.U)
    case r: Record => r.elements.values.foreach(zero)
    case v: Vec[_] => v.foreach(zero)
    case _ =>
  }
  def bounded: HasSimulator = HasSimulator.simulators.verilator(
    verilatorSettings = svsim.verilator.Backend.CompilationSettings.default.withParallelism(
      Some(svsim.verilator.Backend.CompilationSettings.Parallelism.Uniform.default.withNum(2))))
}

/** Same MainPipe-only allocation stimulus as the previously failing 0x02 probe. */
object ReadCleanOpenLLCProbe extends App with ChiselSim {
  utility.Constantin.init(false)
  implicit val simulator: HasSimulator = ReadCleanTestConfig.bounded
  simulate(new MainPipe()(ReadCleanTestConfig(1, 16))) { dut =>
    ReadCleanTestConfig.zero(dut.io)
    dut.reset.poke(true.B); dut.clock.step(5); dut.reset.poke(false.B)
    val opcode = if (args.contains("--baseline-opcode")) 0x26 else 0x02
    dut.io.taskFromArb_s2.valid.poke(true.B)
    dut.io.taskFromArb_s2.bits.chiOpcode.poke(opcode.U)
    dut.io.taskFromArb_s2.bits.size.poke(6.U)
    dut.io.taskFromArb_s2.bits.expCompAck.poke(true.B)
    var memory = 0; var response = 0
    for (_ <- 0 until 10) {
      if (dut.io.toMemUnit.alloc_s4.valid.peek().litToBoolean) memory += 1
      if (dut.io.toResponseUnit.alloc_s4.valid.peek().litToBoolean) response += 1
      dut.clock.step(); dut.io.taskFromArb_s2.valid.poke(false.B)
    }
    assert(memory == 1 && response == 1, s"opcode=$opcode memory=$memory response=$response")
    println(s"OPENLLC_OPCODE_PROBE_PASS opcode=$opcode memory=$memory response=$response")
  }
}

object TestOpenLLCReadClean extends App with ChiselSim {
  utility.Constantin.init(false)
  implicit val simulator: HasSimulator = ReadCleanTestConfig.bounded
  val rns = if (args.contains("--two-rns")) 2 else 1
  simulate(new ReadCleanSliceHarness()(ReadCleanTestConfig(rns))) { dut =>
    import ReadCleanTestConfig.zero
    def b(x: Bool) = x.peek().litToBoolean
    def n(x: UInt) = x.peek().litValue
    zero(dut.io); dut.reset.poke(true.B); dut.clock.step(5); dut.reset.poke(false.B)
    dut.io.rn.rx.snp.ready.poke(true.B)
    dut.io.rn.rx.rsp.ready.poke(true.B)
    dut.io.sn.tx.req.ready.poke(true.B)
    dut.io.sn.tx.dat.ready.poke(true.B)
    case class Dat(op: Int, txn: BigInt, resp: Int, data: BigInt, beat: Int, src: Int = 0)
    case class Rsp(op: Int, txn: BigInt, src: Int = 0)
    case class Query(op: Int, self: Boolean, dirty: Boolean, clients: Boolean,
      mask: Seq[Boolean], retained: Boolean, selfWrite: Boolean, validAfter: Boolean,
      dirtyAfter: Boolean, sfWrite: Boolean, sfMask: Seq[Boolean])
    val incomingDat = mutable.Queue.empty[Dat]
    val incomingRsp = mutable.Queue.empty[Rsp]
    val memoryDat = mutable.Queue.empty[Dat]
    val queries = mutable.ArrayBuffer.empty[Query]
    val dataOut = mutable.ArrayBuffer.empty[(BigInt, Int, BigInt, Int, BigInt, BigInt)]
    val rspOut = mutable.ArrayBuffer.empty[(BigInt, Int, BigInt)]
    var cycle = 0; var memReads = 0; var memWrites = 0; var snoops = 0
    var peerResp = 0; var peerData = Seq(BigInt(0), BigInt(0)); var peerNoData = false
    val memory = mutable.Map.empty[BigInt, Seq[BigInt]]
    var stalled: Option[(BigInt, Int, BigInt, Int, BigInt, BigInt)] = None
    def tick(): Unit = {
      assert(cycle < 5000, "cycle watchdog")
      dut.io.rn.rx.dat.ready.poke((cycle % 7 >= 3).B)
      dut.io.rn.tx.dat.valid.poke(incomingDat.nonEmpty.B)
      incomingDat.headOption.foreach { d =>
        val x = dut.io.rn.tx.dat.bits
        x.opcode.poke(d.op.U); x.txnID.poke(d.txn.U); x.resp.poke(d.resp.U)
        x.data.poke(d.data.U); x.dataID.poke(d.beat.U); x.srcID.poke(d.src.U)
        x.be.poke(((BigInt(1) << 32) - 1).U)
      }
      dut.io.rn.tx.rsp.valid.poke(incomingRsp.nonEmpty.B)
      incomingRsp.headOption.foreach { d =>
        val x = dut.io.rn.tx.rsp.bits
        x.opcode.poke(d.op.U); x.txnID.poke(d.txn.U); x.srcID.poke(d.src.U)
      }
      dut.io.sn.rx.dat.valid.poke(memoryDat.nonEmpty.B)
      memoryDat.headOption.foreach { d =>
        val x = dut.io.sn.rx.dat.bits
        x.opcode.poke(d.op.U); x.txnID.poke(d.txn.U); x.resp.poke(d.resp.U)
        x.data.poke(d.data.U); x.dataID.poke(d.beat.U)
      }
      val inDatFire = b(dut.io.rn.tx.dat.valid) && b(dut.io.rn.tx.dat.ready)
      val inRspFire = b(dut.io.rn.tx.rsp.valid) && b(dut.io.rn.tx.rsp.ready)
      val memDatFire = b(dut.io.sn.rx.dat.valid) && b(dut.io.sn.rx.dat.ready)
      if (b(dut.io.query.valid) && !b(dut.io.query.bits.refillTask)) {
        val d = dut.io.directory; val w = dut.io.writes
        queries += Query(n(dut.io.query.bits.chiOpcode).toInt, b(d.self.hit), b(d.self.meta.dirty),
          b(d.clients.hit), d.clients.meta.map(m => b(m.valid)).toSeq, b(d.self.meta.readCleanShared),
          b(w.selfMetaWReq.valid), b(w.selfMetaWReq.bits.wmeta.valid), b(w.selfMetaWReq.bits.wmeta.dirty),
          b(w.clientMetaWReq.valid), w.clientMetaWReq.bits.wmeta.map(m => b(m.valid)).toSeq)
      }
      if (b(dut.io.sn.tx.req.valid) && b(dut.io.sn.tx.req.ready)) {
        val req = dut.io.sn.tx.req.bits
        if (n(req.opcode) == 0x04) {
          memReads += 1
          val line = memory(n(req.addr))
          memoryDat.enqueue(Dat(4, n(req.txnID), 2, line(0), 0), Dat(4, n(req.txnID), 2, line(1), 2))
        } else { memWrites += 1; sys.error(s"unexpected memory write opcode=${n(req.opcode)} addr=${n(req.addr)}") }
      }
      if (b(dut.io.rn.rx.snp.valid) && b(dut.io.rn.rx.snp.ready)) {
        snoops += 1
        val x = dut.io.rn.rx.snp.bits
        assert(n(x.opcode) == 2, s"ReadClean expected SnpClean, got ${n(x.opcode)}")
        assert(b(x.doNotGoToSD) && b(x.retToSrc))
        assert(dut.io.snpMask.map(b).toSeq == Seq(true, false))
        if (peerNoData) incomingRsp.enqueue(Rsp(1, n(x.txnID)))
        else incomingDat.enqueue(Dat(1, n(x.txnID), peerResp, peerData(0), 0),
          Dat(1, n(x.txnID), peerResp, peerData(1), 2))
      }
      if (b(dut.io.rn.rx.dat.valid)) {
        val x = dut.io.rn.rx.dat.bits
        val out = (n(x.txnID), n(x.resp).toInt, n(x.data), n(x.dataID).toInt, n(x.dbID), n(x.tgtID))
        stalled.foreach(old => assert(old == out, "DAT changed under backpressure"))
        if (b(dut.io.rn.rx.dat.ready)) { assert(n(x.opcode) == 4); dataOut += out; stalled = None }
        else stalled = Some(out)
      } else assert(stalled.isEmpty, "DAT withdrawn under backpressure")
      if (b(dut.io.rn.rx.rsp.valid) && b(dut.io.rn.rx.rsp.ready)) {
        val x = dut.io.rn.rx.rsp.bits; rspOut += ((n(x.txnID), n(x.opcode).toInt, n(x.dbID)))
      }
      dut.clock.step(); cycle += 1
      if (inDatFire) incomingDat.dequeue()
      if (inRspFire) incomingRsp.dequeue()
      if (memDatFire) memoryDat.dequeue()
    }
    def waitFor(cond: => Boolean): Unit = {
      var count = 0
      while (!cond && count < 250) { tick(); count += 1 }
      assert(cond, s"timeout cycle=$cycle queries=${queries.toSeq} dat=${dataOut.toSeq} rsp=${rspOut.toSeq}")
    }
    def drain(): Unit = {
      for (_ <- 0 until 12) tick()
      waitFor(!b(dut.io.busy) && incomingDat.isEmpty && incomingRsp.isEmpty && memoryDat.isEmpty)
    }
    var txn = 0
    def request(op: Int, addr: BigInt, src: Int): Int = {
      txn += 1
      val x = dut.io.rn.tx.req.bits
      x.opcode.poke(op.U); x.addr.poke(addr.U); x.size.poke(6.U)
      x.srcID.poke(src.U); x.tgtID.poke(rns.U); x.txnID.poke(txn.U)
      x.expCompAck.poke((op == 2 || op == 0x26 || op == 7).B)
      x.memAttr.allocate.poke(true.B); x.memAttr.cacheable.poke(true.B); x.memAttr.ewa.poke(true.B)
      x.snpAttr.poke(true.B)
      dut.io.rn.tx.req.valid.poke(true.B)
      waitFor(b(dut.io.rn.tx.req.ready)); tick(); dut.io.rn.tx.req.valid.poke(false.B)
      txn
    }
    def read(name: String, op: Int, addr: BigInt, src: Int, expected: Seq[BigInt], resp: Int,
      reads: Int, snps: Int = 0)(check: Query => Unit): Unit = {
      val d0 = dataOut.size; val q0 = queries.size; val m0 = memReads; val s0 = snoops
      val id = request(op, addr, src)
      waitFor(dataOut.size == d0 + 2)
      val out = dataOut.drop(d0).toSeq
      assert(out.map(_._1).forall(_ == id)); assert(out.map(_._2).forall(_ == resp))
      assert(out.map(_._3) == expected && out.map(_._4) == Seq(0, 2), s"$name wrong data $out")
      assert(out.map(_._6).forall(_ == src))
      assert(queries.size == q0 + 1); check(queries(q0))
      // Hold CompAck to exercise lifetime and then require complete drain.
      for (_ <- 0 until 5) { assert(n(dut.io.responses) == 1); tick() }
      incomingRsp.enqueue(Rsp(2, out.head._5, src)); drain()
      assert(memReads - m0 == reads && snoops - s0 == snps && memWrites == 0)
      println(s"READCLEAN_CASE_PASS name=$name rns=$rns resp=$resp reads=${memReads-m0} snoops=${snoops-s0} writes=0")
    }
    def evict(addr: BigInt, src: Int): Unit = {
      val r0 = rspOut.size; val id = request(0x0d, addr, src)
      waitFor(rspOut.size == r0 + 1); assert(rspOut.last._1 == id && rspOut.last._2 == 4); drain()
    }
    def writeBack(addr: BigInt, data: Seq[BigInt], resp: Int): Unit = {
      val r0 = rspOut.size; val id = request(0x1b, addr, 0)
      waitFor(rspOut.size == r0 + 1)
      assert(rspOut.last._1 == id && rspOut.last._2 == 5)
      val dbid = rspOut.last._3
      incomingDat.enqueue(Dat(2, dbid, resp, data(0), 0), Dat(2, dbid, resp, data(1), 2)); drain()
    }
    val a = BigInt(0x1000); val clean = Seq(BigInt("123456789abcdef",16), BigInt("76543210fedcba98",16))
    val dirty = clean.map(_ ^ BigInt("aaaaaaaaaaaaaaaa",16))
    memory(a) = clean
    for (_ <- 0 until 40) tick()
    read("readclean-memory-miss", 2, a, 0, clean, 2, 1)(q => assert(!q.self && !q.clients && q.sfWrite))
    if (rns == 1) {
      writeBack(a, dirty, 6)
      read("dirty-self-single-rn", 2, a, 0, dirty, 1, 0) { q =>
        assert(q.self && q.dirty && !q.clients)
        assert(q.selfWrite && q.validAfter && q.dirtyAfter && q.sfWrite && q.sfMask == Seq(true))
      }
      evict(a, 0)
      read("dirty-retained-after-clean-rn-eviction", 2, a, 0, dirty, 1, 0) { q =>
        assert(q.self && q.dirty && q.retained && !q.clients)
      }
      evict(a, 0)
      read("legacy-rnsd-dirty-transfer", 0x26, a, 0, dirty, 6, 0) { q =>
        assert(q.self && q.dirty && q.selfWrite && !q.validAfter)
      }
      writeBack(a, clean, 2)
      read("clean-self-hit", 2, a, 0, clean, 2, 0) { q =>
        assert(q.self && !q.dirty && q.selfWrite && !q.validAfter)
      }
      evict(a, 0)
      read("legacy-readunique-miss", 7, a, 0, clean, 2, 1)(q => assert(!q.self))
    } else {
      peerResp = 5; peerData = dirty
      read("dirty-peer-to-hn", 2, a, 1, dirty, 1, 0, 1)(q => assert(!q.self && q.clients))
      evict(a, 0)
      read("dirty-self-with-peer", 2, a, 0, dirty, 1, 0) { q =>
        assert(q.self && q.dirty && q.clients && q.mask == Seq(false, true))
        assert(q.selfWrite && q.validAfter && q.dirtyAfter && q.sfMask == Seq(true, true))
      }
      val addrB = a + 64; memory(addrB) = clean
      read("legacy-rnsd-miss", 0x26, addrB, 0, clean, 2, 1)(q => assert(!q.self))
      peerResp = 1; peerData = clean
      read("clean-peer", 2, addrB, 1, clean, 1, 0, 1)(q => assert(!q.self && q.clients))
      val addrC = a + 128; memory(addrC) = clean
      read("legacy-rnsd-miss-for-no-data", 0x26, addrC, 0, clean, 2, 1)(q => assert(!q.self))
      peerNoData = true
      read("peer-no-data-memory-fallback", 2, addrC, 1, clean, 1, 1, 1)(q => assert(!q.self && q.clients))
    }
    drain()
    println(s"OPENLLC_READCLEAN_PASS rns=$rns cycles=$cycle memReads=$memReads memWrites=$memWrites snoops=$snoops")
  }
}

/** Two peer data sources: preserve dirty ownership in either response order,
  * and do not retire the refill while another snoopee can still pass dirty.
  */
object TestReadCleanRefill extends App with ChiselSim {
  utility.Constantin.init(false)
  implicit val simulator: HasSimulator = ReadCleanTestConfig.bounded
  simulate(new RefillUnit()(ReadCleanTestConfig(3))) { dut =>
    def b(x: Bool) = x.peek().litToBoolean
    for (dirtyFirst <- Seq(true, false)) {
      ReadCleanTestConfig.zero(dut.io)
      dut.reset.poke(true.B); dut.clock.step(5); dut.reset.poke(false.B)
      dut.io.task.ready.poke(false.B)
      val a = dut.io.alloc.bits
      a.task.chiOpcode.poke(2.U); a.task.reqID.poke(1.U); a.task.refillTask.poke(true.B)
      a.task.snpVec(0).poke(true.B); a.task.snpVec(1).poke(true.B)
      dut.io.alloc.valid.poke(true.B); dut.clock.step(); dut.io.alloc.valid.poke(false.B)
      def beat(src: Int, pd: Boolean, id: Int): Unit = {
        val x = dut.io.respData.bits
        x.opcode.poke(1.U); x.txnID.poke(1.U); x.srcID.poke(src.U)
        x.resp.poke((if(pd) 5 else 1).U); x.dataID.poke(id.U); x.data.data.poke((0x100 + id).U)
        dut.io.respData.valid.poke(true.B); dut.clock.step(); dut.io.respData.valid.poke(false.B)
      }
      beat(0, dirtyFirst, 0); beat(0, dirtyFirst, 2)
      for (_ <- 0 until 6) {
        assert(!b(dut.io.task.valid), "ReadClean refill escaped before all snoop responses")
        dut.clock.step()
      }
      beat(1, !dirtyFirst, 0); beat(1, !dirtyFirst, 2)
      assert(b(dut.io.task.valid))
      assert(dut.io.task.bits.resp.peek().litValue == 5, "clean peer erased HN dirty responsibility")
      assert(!dut.io.task.bits.snpVec.map(b).contains(true))
      dut.io.task.ready.poke(true.B); dut.clock.step()
      dut.io.read.valid.poke(true.B); dut.io.read.bits.id.poke(0.U); dut.clock.step()
      dut.io.read.valid.poke(false.B); dut.clock.step(3)
      assert(!dut.io.refillInfo.map(x => b(x.valid)).contains(true))
      println(s"READCLEAN_REFILL_PASS dirtyFirst=$dirtyFirst peers=2 passDirtyToHN=true drained=true")
    }
  }
}
