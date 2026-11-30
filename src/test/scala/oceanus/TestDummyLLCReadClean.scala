package oceanus

import chisel3._
import chisel3.util._
import chisel3.util.experimental.BoringUtils
import chisel3.simulator.{ChiselSim, HasSimulator}
import freechips.rocketchip.diplomacy._
import freechips.rocketchip.amba.axi4._
import org.chipsalliance.cde.config.Parameters
import xscache.chi._
import xscache.openLLC._

class DummyReadCleanHarness(val rns: Int)(implicit p: Parameters) extends LazyModule {
  val llc = LazyModule(new DummyLLC(rns))
  val memory = AXI4SlaveNode(Seq(AXI4SlavePortParameters(Seq(AXI4SlaveParameters(
    address = Seq(AddressSet(0, 0xffff)), supportsRead = TransferSizes(1,64), supportsWrite = TransferSizes(1,64))), beatBytes=32)))
  memory := llc.axi4node
  lazy val module = new DummyReadCleanHarnessImp(this)
}

class DummyReadCleanHarnessImp(outer: DummyReadCleanHarness) extends LazyModuleImp(outer) {
    val rns = outer.rns
    val llc = outer.llc
    val memory = outer.memory
    val io = IO(new Bundle {
      val rn = Vec(rns, Flipped(new DecoupledPortIO))
      val allowB = Input(Bool())
      val busy = Output(Bool())
      val awCount = Output(UInt(8.W))
      val wCount = Output(UInt(8.W))
      val written = Output(Vec(2, UInt(256.W)))
    })
    for (i <- 0 until rns) {
      val tx = Module(new TransmitterLinkMonitor)
      tx.io.in <> io.rn(i); llc.module.io.rn(i) <> tx.io.out
    }
    val (bus, _) = memory.in.head
    val active = RegInit(false.B); val beat = RegInit(false.B)
    val awCount = RegInit(0.U(8.W)); val wCount = RegInit(0.U(8.W))
    val written = RegInit(VecInit(Seq.fill(2)(0.U(256.W))))
    val pendingB = RegInit(false.B)
    bus.ar.ready := !active
    when(bus.ar.fire) { active := true.B; beat := false.B }
    bus.r.valid := active
    bus.r.bits := 0.U.asTypeOf(bus.r.bits)
    bus.r.bits.data := Mux(beat, "h76543210".U, "h12345678".U)
    bus.r.bits.last := beat
    when(bus.r.fire) { beat := true.B; when(beat) { active := false.B } }
    bus.aw.ready := true.B; bus.w.ready := true.B
    when(bus.aw.fire) { awCount := awCount + 1.U }
    when(bus.w.fire) {
      written(wCount(0)) := bus.w.bits.data
      wCount := wCount + 1.U
      assert(bus.w.bits.strb.andR)
      when(bus.w.bits.last) { pendingB := true.B }
    }
    bus.b.valid := pendingB && io.allowB
    bus.b.bits := 0.U.asTypeOf(bus.b.bits)
    when(bus.b.fire) { pendingB := false.B }
    io.busy := BoringUtils.bore(llc.module.valid)
    io.awCount := awCount; io.wCount := wCount; io.written := written
}

object TestDummyLLCReadClean extends App with ChiselSim {
  utility.Constantin.init(false)
  implicit val simulator: HasSimulator = ReadCleanTestConfig.bounded
  val rns = if(args.contains("--two-rns")) 2 else 1
  simulate(LazyModule(new DummyReadCleanHarness(rns)(ReadCleanTestConfig(rns))).module) { dut =>
    def b(x: Bool) = x.peek().litToBoolean
    def n(x: UInt) = x.peek().litValue
    ReadCleanTestConfig.zero(dut.io)
    dut.reset.poke(true.B); dut.clock.step(5); dut.reset.poke(false.B)
    dut.io.rn.foreach { r => r.rx.dat.ready.poke(true.B); r.rx.rsp.ready.poke(true.B); r.rx.snp.ready.poke(true.B) }
    dut.io.allowB.poke(false.B)
    val dirty = Seq(BigInt("deadbeef12345678",16), BigInt("abcdef9876543210",16))
    val clean = Seq(BigInt("12345678",16), BigInt("76543210",16))
    var cycle = 0
    def step(): Unit = { dut.clock.step(); cycle += 1; assert(cycle < 1500) }
    def waitFor(cond: => Boolean): Unit = { var i=0; while(!cond && i < 150) { step(); i+=1 }; assert(cond, s"timeout cycle=$cycle") }
    for(_ <- 0 until 40) step()
    val ops = if(rns==1) Seq(2, 0x26, 7) else Seq(2)
    for ((op, idx) <- ops.zipWithIndex) {
      val rn = dut.io.rn(0); val req = rn.tx.req.bits
      req.opcode.poke(op.U); req.size.poke(6.U); req.addr.poke((0x1000 + idx * 64).U)
      req.srcID.poke(0.U); req.tgtID.poke(rns.U); req.txnID.poke((idx+1).U); req.expCompAck.poke(true.B)
      req.memAttr.allocate.poke(true.B); req.memAttr.cacheable.poke(true.B); req.memAttr.ewa.poke(true.B); req.snpAttr.poke(true.B)
      rn.tx.req.valid.poke(true.B); waitFor(b(rn.tx.req.ready)); step(); rn.tx.req.valid.poke(false.B)
      if(rns==2) {
        val peer = dut.io.rn(1)
        waitFor(b(peer.rx.snp.valid))
        assert(n(peer.rx.snp.bits.opcode)==2 && b(peer.rx.snp.bits.doNotGoToSD))
        val snptxn=n(peer.rx.snp.bits.txnID); step()
        for(i <- 0 until 2) {
          peer.tx.dat.valid.poke(true.B)
          val d=peer.tx.dat.bits
          d.opcode.poke(1.U); d.txnID.poke(snptxn.U); d.srcID.poke(1.U)
          d.resp.poke(5.U); d.dataID.poke((2*i).U); d.data.poke(dirty(i).U)
          waitFor(b(peer.tx.dat.ready)); step(); peer.tx.dat.valid.poke(false.B)
        }
      }
      val expected = if(rns==2) dirty else clean
      val resp = if(op==7) 2 else 1
      var dbid=BigInt(0)
      for(i <- 0 until 2) {
        waitFor(b(rn.rx.dat.valid))
        val d=rn.rx.dat.bits
        assert(n(d.opcode)==4 && n(d.resp)==resp && n(d.txnID)==idx+1)
        assert(n(d.data)==expected(i) && n(d.dataID)==2*i)
        dbid=n(d.dbID); step()
      }
      rn.tx.rsp.bits.opcode.poke(2.U); rn.tx.rsp.bits.txnID.poke(dbid.U)
      rn.tx.rsp.valid.poke(true.B); waitFor(b(rn.tx.rsp.ready)); step(); rn.tx.rsp.valid.poke(false.B)
      if(rns==2) {
        for(_ <- 0 until 12) step()
        assert(b(dut.io.busy), "dirty write responsibility released before AXI B")
        assert(n(dut.io.awCount)==1 && n(dut.io.wCount)==2)
        assert(dut.io.written.map(n).toSeq==dirty)
      } else assert(n(dut.io.awCount)==0 && n(dut.io.wCount)==0)
      dut.io.allowB.poke(true.B); waitFor(!b(dut.io.busy))
      for(_ <- 0 until 8) step()
      println(s"DUMMYLLC_READ_PASS rns=$rns opcode=$op resp=$resp pd=0 writes=${n(dut.io.awCount)} drained=true")
    }
  }
}
