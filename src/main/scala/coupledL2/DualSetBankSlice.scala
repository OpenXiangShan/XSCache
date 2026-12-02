package xscache.coupledL2

import chisel3._
import chisel3.util._
import freechips.rocketchip.tilelink.TLMessages.{Grant, GrantData}
import org.chipsalliance.cde.config.Parameters
import utility.RRArbiterInit

private[coupledL2] object SetBankArbiter {
  def apply[T <: Data](inputs: Seq[DecoupledIO[T]], output: DecoupledIO[T], last: Seq[Bool]): Bool = {
    require(inputs.length == last.length && inputs.length > 1)
    val arb = Module(new RRArbiterInit(chiselTypeOf(output.bits), inputs.length))
    val locked = RegInit(false.B)
    val owner = RegEnable(arb.io.chosen, output.valid && !locked)
    for ((input, index) <- inputs.zipWithIndex) {
      val eligible = !locked || owner === index.U
      arb.io.in(index).bits := input.bits
      arb.io.in(index).valid := input.valid && eligible
      input.ready := arb.io.in(index).ready && eligible
    }
    output <> arb.io.out
    val packetLast = VecInit(last)(arb.io.chosen)
    when(output.valid) {
      locked := !output.fire || !packetLast
    }
    packetLast
  }

  def singleBeat[T <: Data](inputs: Seq[DecoupledIO[T]], output: DecoupledIO[T]): Unit = {
    apply(inputs, output, inputs.map(_ => true.B))
  }
}

private[coupledL2] class DualSetBankSlice(implicit p: Parameters) extends CHISlice {
  require(cacheParams.enableDualSetBankPipe && setBankId.isEmpty)
  require(mshrsAll <= idsAll)
  require(log2Ceil(mshrsAll) <= TXNID_WIDTH - bankBits - 2,
    "Dual set-bank TxnIDs must fit below the slice and stash flags")

  val lanes = Seq.tabulate(setBankPipeCount) { bank =>
    val params = p.alterPartial { case SetBankIdKey => Some(bank) }
    Module(new Slice()(params))
  }
  val mshrCtl = Module(new MSHRCtl(setBankPipeCount))
  val rxdat = Module(new RXDAT)
  val rxrsp = Module(new RXRSP)
  val refillBuf = Module(new MSHRBuffer(wPorts = 1 + setBankPipeCount, rPorts = setBankPipeCount))
  val releaseBuf = Module(new MSHRBuffer(wPorts = 3 * setBankPipeCount, rPorts = setBankPipeCount))
  for ((lane, bank) <- lanes.zipWithIndex) {
    mshrCtl.io.lanes(bank) <> lane.sharedMSHR.get
    val buffers = lane.sharedBuffers.get
    refillBuf.io.r(bank) := buffers.refillRead
    releaseBuf.io.r(bank) := buffers.releaseRead
    buffers.refillResp := refillBuf.io.resp(bank)
    buffers.releaseResp := releaseBuf.io.resp(bank)
    lane.io.out.rx.dat.valid := false.B
    lane.io.out.rx.dat.bits := DontCare
    lane.io.out.rx.rsp.valid := false.B
    lane.io.out.rx.rsp.bits := DontCare
  }
  rxdat.io.out <> io.out.rx.dat
  rxrsp.io.out <> io.out.rx.rsp
  mshrCtl.io.resps.rxdat := rxdat.io.in
  mshrCtl.io.resps.rxrsp := rxrsp.io.in
  refillBuf.io.w := VecInit(Seq(rxdat.io.refillBufWrite) ++ lanes.map(_.sharedBuffers.get.refillWrite))
  releaseBuf.io.w := VecInit(lanes.flatMap(_.sharedBuffers.get.releaseWrites))
  io_pCrd <> mshrCtl.io.pCrd
  if (cacheParams.replacement == "drrip") {
    val policies = lanes.map(_.drrip.get)
    val psel = RegInit(512.U(10.W))
    val misses = policies.map(_.leaderMiss)
    val inc = PopCount(misses.map(miss => miss.valid && miss.bits))
    val dec = PopCount(misses.map(miss => miss.valid && !miss.bits))
    val increased = psel +& inc
    psel := Mux(increased < dec, 0.U, Mux((increased - dec) > 1023.U, 1023.U, increased - dec))
    policies.foreach(_.useBrrip := psel(9))
  }

  private def dispatch[T <: Data](source: DecoupledIO[T], targets: Seq[DecoupledIO[T]],
    bank: Bool, enable: Bool = true.B): Unit = {
    for ((target, index) <- targets.zipWithIndex) {
      target.bits := source.bits
      target.valid := source.valid && enable && bank === (index == 1).B
    }
    source.ready := enable && Mux(bank, targets(1).ready, targets.head.ready)
  }

  val cAddressBank = setPipeBank(parseAddress(io.in.c.bits.address)._2)
  val cLocked = RegInit(false.B)
  val cOwner = RegEnable(cAddressBank, io.in.c.fire && !cLocked)
  val cBank = Mux(cLocked, cOwner, cAddressBank)
  val cLast = edgeIn.last(io.in.c)
  when(io.in.c.fire) {
    cLocked := !cLast
    assert(cBank === cAddressBank, "TileLink C packet changed set bank")
  }

  val flushRequested = io.l2Flush.map { request =>
    val pending = RegInit(false.B)
    val started = RegInit(false.B)
    val quiet = !cLocked && !io.in.c.valid && !io.out.rx.snp.valid && lanes.map(_.flushIdle.get).reduce(_ && _)
    when(request) { pending := true.B }
    when(pending && quiet) { started := true.B }
    val done = lanes.map(_.io.l2FlushDone.get).reduce(_ && _) && quiet
    when(done) { pending := false.B }
    lanes.foreach(_.io.l2Flush.get := started)
    io.l2FlushDone.get := done
    request || pending
  }.getOrElse(false.B)

  dispatch(io.in.a, lanes.map(_.io.in.a), setPipeBank(parseAddress(io.in.a.bits.address)._2), !flushRequested)
  dispatch(io.in.c, lanes.map(_.io.in.c), cBank)
  dispatch(io.out.rx.snp, lanes.map(_.io.out.rx.snp),
    setPipeBank(parseAddress(Cat(io.out.rx.snp.bits.addr, 0.U(3.W)))._2))

  val sink = io.in.e.bits.sink
  val rspId = io.out.rx.rsp.bits.txnID
  val datId = io.out.rx.dat.bits.txnID
  dispatch(io.in.e, lanes.map(_.io.in.e), sink(0), sink < mshrsAll.U)
  assert(!io.in.e.valid || sink < mshrsAll.U, "TileLink E sink is outside the slice")
  assert(!io.out.rx.rsp.valid || rspId < mshrsAll.U, "RXRSP TxnID is outside the slice")
  assert(!io.out.rx.dat.valid || datId < mshrsAll.U, "RXDAT TxnID is outside the slice")

  val dPorts = lanes.zipWithIndex.map { case (lane, bank) =>
    val port = Wire(chiselTypeOf(lane.io.in.d))
    port <> lane.io.in.d
    val grant = port.bits.opcode === Grant || port.bits.opcode === GrantData
    port.bits.sink := Mux(grant, Cat(lane.io.in.d.bits.sink, bank.U(1.W)), lane.io.in.d.bits.sink)
    assert(!port.valid || !grant || lane.io.in.d.bits.sink < (mshrsAll / 2).U,
      "Local TileLink sink is outside the set bank")
    port
  }
  SetBankArbiter.singleBeat(lanes.map(_.io.in.b), io.in.b)
  SetBankArbiter(dPorts, io.in.d, dPorts.map(port => edgeIn.last(port)))
  SetBankArbiter.singleBeat(lanes.map(_.io.l1Hint), io.l1Hint)
  SetBankArbiter.singleBeat(lanes.map(_.io.out.tx.req), io.out.tx.req)
  SetBankArbiter.singleBeat(lanes.map(_.io.out.tx.rsp), io.out.tx.rsp)
  txDatLast.get := SetBankArbiter(lanes.map(_.io.out.tx.dat), io.out.tx.dat, lanes.map(_.txDatLast.get))

  for ((lane, bank) <- lanes.zipWithIndex) {
    lane.io.sliceId := io.sliceId
    lane.io.in.e.bits.sink := sink >> 1
    io_cdp_triggers.foreach(_(bank) := lane.io_cdp_triggers.get.head)
  }

  io.prefetch.foreach { prefetch =>
    val ports = lanes.map(_.io.prefetch.get)
    dispatch(prefetch.req, ports.map(_.req), setPipeBank(parseAddress(prefetch.req.bits.addr)._2), !flushRequested)
    SetBankArbiter.singleBeat(ports.map(port => Queue(port.train, 1, pipe = true)), prefetch.train)
    SetBankArbiter.singleBeat(ports.map(_.resp), prefetch.resp)
    ports.foreach { port =>
      port.tlb_req.req.valid := false.B
      port.tlb_req.req.bits := DontCare
      port.tlb_req.req_kill := false.B
      port.tlb_req.resp.ready := true.B
    }
    prefetch.tlb_req.req.ready := true.B
    prefetch.tlb_req.resp.valid := false.B
    prefetch.tlb_req.resp.bits := DontCare
    prefetch.tlb_req.pmp_resp := DontCare
    prefetch.recv_addr := 0.U.asTypeOf(prefetch.recv_addr)
  }

  if (enableECC) {
    val reports = lanes.map { lane =>
      val report = Module(new Queue(new L2CacheErrorInfo, 2, pipe = true, flow = true))
      report.io.enq.valid := lane.io.error.valid && lane.io.error.bits.valid
      report.io.enq.bits := lane.io.error.bits
      lane.io.error.ready := true.B
      assert(!report.io.enq.valid || report.io.enq.ready, "Set-bank ECC report queue overflow")
      report.io.deq
    }
    SetBankArbiter.singleBeat(reports, io.error)
  } else {
    lanes.foreach(_.io.error.ready := false.B)
    io.error.valid := false.B
    io.error.bits := 0.U.asTypeOf(io.error.bits)
  }

  val first = lanes.head.io
  val second = lanes(1).io
  io.dirResult.foreach(_ := first.dirResult.get)
  io.pfSent.foreach(_ := first.pfSent.get)
  io.pfStatInMSHR.foreach(_ := first.pfStatInMSHR.get)
  io.replaceRecord.foreach(_ := first.replaceRecord.get)
  io.dataRefill.foreach(_ := first.dataRefill.get)
  io.busContention.foreach(_ := first.busContention.get)
  io.pfMonitorStat.foreach(_ := first.pfMonitorStat.get)
  extraObservation.foreach { observation =>
    observation.dirResult := second.dirResult.get
    observation.pfSent := second.pfSent.get
    observation.pfStatInMSHR := second.pfStatInMSHR.get
    observation.replaceRecord.foreach(_ := second.replaceRecord.get)
    observation.dataRefill.foreach(_ := second.dataRefill.get)
    observation.busContention.foreach(_ := second.busContention.get)
    observation.pfMonitorStat.foreach(_ := second.pfMonitorStat.get)
  }
  io.msStatus.foreach(_ := mshrCtl.io.msStatus.get)
  io.msAlloc.foreach(_ := mshrCtl.io.msAlloc.get)
  io.l2Miss := mshrCtl.io.l2Miss

  private val bank0Events = lanes.head.getPerfEvents
  private val bank1Events = lanes(1).getPerfEvents
  require(bank0Events.map(_._1) == bank1Events.map(_._1))
  val perfEvents = mshrCtl.getPerfEvents ++ bank0Events.zip(bank1Events).map {
    case ((name, count0), (_, count1)) => name -> (count0 + count1)
  }
  generatePerfEvent(Some(perfEvents.indices))
}
