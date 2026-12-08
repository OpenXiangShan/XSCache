package oceanus

import chisel3._
import chisel3.util._
import chisel3.simulator.{ChiselSim, HasSimulator}
import oceanus.chi._
import oceanus.chi.bundle._
import oceanus.chi.intf.CHIRNFInterface
import oceanus.compactchi._
import oceanus.l2._
import org.chipsalliance.cde.config._
import utility._
import xscache.oceanus.compactchi.{CCHIParameters, CCHIParametersKey}

class MergeAIngressDirectedTop(implicit val p: Parameters) extends Module with HasL2Params {
  val io = IO(new Bundle {
    val slots = Flipped(Vec(paramL2.mshrSize, Valid(new L2TSHRAlloc.PathFromTSHR)))
    val ctrl = new L2TSHRAlloc.PathFromTSHRCtrl
    val log = new Bundle {
      val dump = Input(Bool())
      val clean = Input(Bool())
    }
  })

  val config = new L2TSHRAllocConfig(
    cluster = Seq(Seq(L2TSHRAllocTarget.EVT), Seq(L2TSHRAllocTarget.SNP,
      L2TSHRAllocTarget.EVB, L2TSHRAllocTarget.REQ)),
    resv = Seq((7, L2TSHRResvTarget.L2EVB), (6, L2TSHRResvTarget.L1EVT),
      (5, L2TSHRResvTarget.L3SNP)))
  val alloc = Module(new L2TSHRAlloc(config))
  alloc.io.fromTSHR := io.slots
  alloc.io.fromTSHRCtrl.RXEVT.valid := false.B
  alloc.io.fromTSHRCtrl.RXEVT.bits := 0.U.asTypeOf(alloc.io.fromTSHRCtrl.RXEVT.bits)
  io.ctrl.RXEVT.ready := false.B
  alloc.io.fromTSHRCtrl.RXSNP.valid := false.B
  alloc.io.fromTSHRCtrl.RXSNP.bits := 0.U.asTypeOf(alloc.io.fromTSHRCtrl.RXSNP.bits)
  io.ctrl.RXSNP.ready := false.B
  alloc.io.fromTSHRCtrl.RXEVB.valid := false.B
  alloc.io.fromTSHRCtrl.RXEVB.bits := 0.U.asTypeOf(alloc.io.fromTSHRCtrl.RXEVB.bits)
  io.ctrl.RXEVB.ready := false.B
  alloc.io.fromTSHRCtrl.RXREQ <> io.ctrl.RXREQ
  alloc.io.pfSrcID.foreach(_ := 2.U)

  val timer = WireDefault(0.U(64.W))
  XSLog.collect(timer, true.B, io.log.clean, io.log.dump)
}

object MergeAIngressDirected extends App with ChiselSim {
  implicit val simulator: HasSimulator = HasSimulator.default
  implicit val params: Parameters = new Config((_, _, _) => {
    case L2ParamsKey => L2Params(mshrSize = 8, prefetchMaxSharedTSHRs = Some(4))
    case CHIParametersKey => CHIParameters(issue = EnumCHIIssue.E, nodeIdWidth = 11,
      reqAddrWidth = 48, dataWidth = 256)
    case CCHIParametersKey => CCHIParameters()
    case LogUtilsOptionsKey => LogUtilsOptions(enableDebug = false, enablePerf = true,
      fpgaPlatform = false)
    case PerfCounterOptionsKey => PerfCounterOptions(enablePerfPrint = true,
      enablePerfDB = false, perfLevel = XSPerfLevel.VERBOSE, 0)
  })

  simulate(new MergeAIngressDirectedTop) { dut =>
    val addr = BigInt("12345000", 16)
    def clearSlots(): Unit = dut.io.slots.foreach { slot =>
      slot.valid.poke(false.B)
      slot.bits.poke(0.U.asTypeOf(slot.bits))
    }
    def request(): Unit = {
      dut.io.ctrl.RXREQ.valid.poke(true.B)
      dut.io.ctrl.RXREQ.bits.poke(0.U.asTypeOf(dut.io.ctrl.RXREQ.bits))
      dut.io.ctrl.RXREQ.bits.Addr.poke(addr.U)
      dut.io.ctrl.RXREQ.bits.Opcode.poke(CCHIOpcode.ReadShared.U)
      dut.io.ctrl.RXREQ.bits.SrcID.poke(0.U)
    }
    def activeSlot(index: Int, internalPf: Boolean, busy: Boolean): Unit = {
      clearSlots()
      dut.io.slots(index).valid.poke(true.B)
      dut.io.slots(index).bits.paddr.poke(addr.U)
      dut.io.slots(index).bits.activePrefetch.poke(internalPf.B)
      dut.io.slots(index).bits.busy.REQ.poke(busy.B)
    }

    dut.io.log.clean.poke(true.B); dut.io.log.dump.poke(false.B)
    dut.io.ctrl.RXREQ.valid.poke(false.B)
    dut.reset.poke(true.B); dut.clock.step(2); dut.reset.poke(false.B)
    dut.io.log.clean.poke(false.B); dut.clock.step()

    // Internal prefetch owner + same-PA demand + busy REQ RBE: main bucket.
    activeSlot(0, internalPf = true, busy = true); request(); dut.clock.step(2)
    assert(!dut.io.ctrl.RXREQ.ready.peek().litToBoolean)

    // Same-PA non-prefetch TSHR with busy REQ RBE: comparison bucket.
    activeSlot(1, internalPf = false, busy = true); request(); dut.clock.step(2)
    assert(!dut.io.ctrl.RXREQ.ready.peek().litToBoolean)

    // Reserved same-PA TSHR, even with an empty RBE: residual bucket.
    activeSlot(5, internalPf = true, busy = false); request(); dut.clock.step(2)
    assert(!dut.io.ctrl.RXREQ.ready.peek().litToBoolean)

    // Empty RBE on a non-reserved active-PF TSHR reuses successfully.
    activeSlot(2, internalPf = true, busy = false); request()
    assert(dut.io.ctrl.RXREQ.ready.peek().litToBoolean)
    dut.clock.step()
    dut.io.ctrl.RXREQ.valid.poke(false.B)
    dut.io.log.dump.poke(true.B); dut.clock.step()
    println("MERGEA_INGRESS_DIRECTED_PASS expected=main:2,non_pf_busy:2,other:2")
  }
}

class MergeADownstreamDirectedTop(implicit val p: Parameters) extends Module with HasL2Params {
  val io = IO(new Bundle {
    val txreq = Flipped(Decoupled(new CHIBundleREQ))
    val txrsp = Flipped(Decoupled(new CHIBundleRSP))
    val txdat = Flipped(Decoupled(new CHIBundleDAT))
    val chi = new CHIRNFInterface
    val log = new Bundle {
      val dump = Input(Bool())
      val clean = Input(Bool())
    }
  })
  val link = Module(new L2DownstreamCHI())
  link.io.txreq <> io.txreq
  link.io.txrsp <> io.txrsp
  link.io.txdat <> io.txdat
  link.io.out <> io.chi
  link.io.rxsnp.ready := true.B
  link.io.exitco.foreach(_ := false.B)
  val timer = WireDefault(0.U(64.W))
  XSLog.collect(timer, true.B, io.log.clean, io.log.dump)
}

object MergeADownstreamDirected extends App with ChiselSim {
  implicit val simulator: HasSimulator = HasSimulator.default
  implicit val params: Parameters = new Config((_, _, _) => {
    case L2ParamsKey => L2Params(mshrSize = 8)
    case CHIParametersKey => CHIParameters(issue = EnumCHIIssue.E, nodeIdWidth = 11,
      reqAddrWidth = 48, dataWidth = 256)
    case CCHIParametersKey => CCHIParameters()
    case LogUtilsOptionsKey => LogUtilsOptions(enableDebug = false, enablePerf = true,
      fpgaPlatform = false)
    case PerfCounterOptionsKey => PerfCounterOptions(enablePerfPrint = true,
      enablePerfDB = false, perfLevel = XSPerfLevel.VERBOSE, 0)
  })

  simulate(new MergeADownstreamDirectedTop) { dut =>
    val chi = dut.io.chi
    chi.txlinkactiveack.poke(true.B)
    chi.txreq.lcrdv.poke(false.B); chi.txrsp.lcrdv.poke(false.B); chi.txdat.lcrdv.poke(false.B)
    chi.rxlinkactivereq.poke(false.B); chi.rxsactive.poke(false.B); chi.syscoack.poke(false.B)
    chi.rxsnp.flitpend.poke(false.B); chi.rxsnp.flitv.poke(false.B)
    chi.rxrsp.flitpend.poke(false.B); chi.rxrsp.flitv.poke(false.B)
    chi.rxdat.flitpend.poke(false.B); chi.rxdat.flitv.poke(false.B)
    dut.io.txreq.valid.poke(false.B); dut.io.txreq.bits.poke(0.U.asTypeOf(dut.io.txreq.bits))
    dut.io.txrsp.valid.poke(false.B); dut.io.txrsp.bits.poke(0.U.asTypeOf(dut.io.txrsp.bits))
    dut.io.txdat.valid.poke(false.B); dut.io.txdat.bits.poke(0.U.asTypeOf(dut.io.txdat.bits))
    dut.io.log.clean.poke(true.B); dut.io.log.dump.poke(false.B)
    dut.reset.poke(true.B); dut.clock.step(2); dut.reset.poke(false.B)
    dut.io.log.clean.poke(false.B); dut.clock.step(4)

    assert(chi.txlinkactivereq.peek().litToBoolean, "TX link activation request missing")
    dut.io.txreq.valid.poke(true.B); dut.io.txrsp.valid.poke(true.B); dut.io.txdat.valid.poke(true.B)
    dut.clock.step()
    assert(dut.io.txreq.ready.peek().litToBoolean && dut.io.txrsp.ready.peek().litToBoolean &&
      dut.io.txdat.ready.peek().litToBoolean, "TX queues did not accept test flits")
    dut.io.txreq.valid.poke(false.B); dut.io.txrsp.valid.poke(false.B); dut.io.txdat.valid.poke(false.B)
    dut.clock.step(4) // all three queues wait for their first downstream L-Credit

    chi.txreq.lcrdv.poke(true.B); chi.txrsp.lcrdv.poke(true.B); chi.txdat.lcrdv.poke(true.B)
    dut.clock.step()
    chi.txreq.lcrdv.poke(false.B); chi.txrsp.lcrdv.poke(false.B); chi.txdat.lcrdv.poke(false.B)
    dut.clock.step()
    assert(chi.txreq.flitv.peek().litToBoolean && chi.txrsp.flitv.peek().litToBoolean &&
      chi.txdat.flitv.peek().litToBoolean, "TX flits did not issue after L-Credit return")
    dut.clock.step(4) // link credit returned: no further queue-head stall should accrue
    dut.io.log.dump.poke(true.B); dut.clock.step()
    println("MERGEA_DOWNSTREAM_DIRECTED_PASS channels=TXREQ,TXRSP,TXDAT credit_return=ok")
  }
}
