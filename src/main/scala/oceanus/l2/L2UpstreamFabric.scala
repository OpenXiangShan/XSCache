package oceanus.l2

import chisel3._
import chisel3.util._
import oceanus.compactchi._
import oceanus.l2.L2Common._
import org.chipsalliance.cde.config.Parameters

// -- Static connectivity ------------------------------------------------------
// Indices select physical wires. NIDs are protocol values and need not match
// their table indices. All Type-1 ports represent one coherent DCache client.
class L2UpstreamLayout(config: L2Configuration, params: L2Params) {
  val sliceNIDs = config.slices
  val slices = sliceNIDs.indices
  val dcNIDs = config.upstream.type1.map(_.nid)
  val type4NIDs = config.upstream.type4.map(_.nid)
  val portNIDs = dcNIDs ++ type4NIDs

  val paired = params.enablePairedUpTXDAT
  val enableL1Hint = params.enableL1Hint
  val affinity = config.addressSelectedChannels && config.eSAM && slices.size == 4 &&
    dcNIDs.size == 2 && paired && params.blockBytes == 64 && params.physicalAddrWidth == 48
  val separateType4 = affinity && type4NIDs.nonEmpty
  val predecodeReq = affinity && params.enableSpeculativeDirRead
  val predecodeSnp = affinity && params.speculativeSnpDirRead
  require(!affinity || sliceNIDs.distinct.size == 4)

  // Exchange carries PA[6] in the low slice bit. Shared layouts allow every
  // Type-1 source at every slice, but send all probes to the first port.
  def dcChannel(slice: Int): Int = if (affinity) slice % 2 else 0
  def snoopNID(slice: Int): Int = dcNIDs(dcChannel(slice))
  def homeSlices(ch: Int): Seq[Int] = if (affinity) slices.filter(dcChannel(_) == ch) else slices
  def dcSources(slice: Int): Seq[Int] = if (affinity) Seq(dcChannel(slice)) else dcNIDs.indices
  def reqSources(slice: Int): Seq[Int] = dcSources(slice) ++ type4NIDs.indices.map(_ + dcNIDs.size)

  def returnMode: String = if (affinity) "exchange" else if (paired) "paired" else "legacy"
  def sliceNames(indices: Seq[Int]): String = indices.map(i => s"S$i").mkString(",")
}

// -- Physical address mapping ------------------------------------------------
// REQ, EVT and downstream snoops must agree on the home of a physical line.
// Only array accesses replace PA[6] by even parity; protocol addresses stay physical.
object L2AddressMapping {
  def homeHigh(addr: UInt): Bool = VecInit((7 until 48 by 2).map(i => addr(i))).asUInt.xorR

  def homeIndex(addr: UInt, layout: L2UpstreamLayout): UInt = layout.slices.size match {
    case 1 => 0.U
    case 2 => (addr >> 6).xorR
    case 3 =>
      val line = addr >> 6
      val table = VecInit((0 until 49).map(i => (i % 3).U(2.W)))
      val index = line(2, 0) + line(5, 3) + line(8, 6) + line(10, 9) +
                  line(13, 11) + line(16, 14) + line(19, 17) + line(21, 20)
      table(index)
    case 4 if layout.affinity =>
      Cat(homeHigh(addr), addr(6))
    case 4 =>
      // Keep the original full-address parity for the shared layout.
      val even = VecInit((0 until addr.getWidth by 2).map(i => addr(i))).asUInt.xorR
      val odd = VecInit((1 until addr.getWidth by 2).map(i => addr(i))).asUInt.xorR
      Cat(odd, even)
    case count => throw new IllegalArgumentException(s"Unsupported eSAM slice count $count")
  }

  def homeNID(addr: UInt, layout: L2UpstreamLayout): UInt =
    if (layout.slices.size == 1) layout.sliceNIDs.head.U
    else VecInit(layout.sliceNIDs.map(_.U))(homeIndex(addr, layout))

  def localBit(addr: UInt): Bool = VecInit((6 until 48 by 2).map(i => addr(i))).asUInt.xorR
  def indexed(addr: UInt, bit: Bool): UInt = Cat(addr(47, 7), bit, addr(5, 0))
}

// -- Slice boundary ----------------------------------------------------------
// The fabric resolves contention before presenting RSP/DAT. Those two channels
// are consumed unconditionally by the slice; only REQ/EVT can stall on entry.
class L2SliceUpstreamPort(layout: L2UpstreamLayout)(implicit p: Parameters) extends Bundle {
  val UpRXREQ = Flipped(Decoupled(new FlitREQ))
  val reqProbeSetBit = Option.when(layout.predecodeReq)(Input(Bool()))
  val UpRXEVT = Flipped(Decoupled(new FlitEVT))
  val UpRXRSP = Flipped(Valid(new FlitUpRSP))
  val UpRXDAT = Flipped(Valid(new FlitUpDAT))

  val UpTXSNP = Decoupled(new FlitSNP)
  val UpTXRSP = Decoupled(new FlitDnRSP)
  val UpTXDAT = new L2SliceReturnPort(layout)
}

// -- Global upstream routing -------------------------------------------------
// Each destination arbitrates independently. Build only legal source lanes,
// in port table order, so affinity removes wires without changing priority.
class L2UpstreamFabric(layout: L2UpstreamLayout)(implicit p: Parameters) extends Module {
  val io = IO(new Bundle {
    val t1p = Vec(layout.dcNIDs.size, new CCHIInterfaceType1)
    val t4p = Vec(layout.type4NIDs.size, new CCHIInterfaceType4)
    val l1Hint = Vec(layout.dcNIDs.size, Valid(new L2L1Hint))

    val slice = Flipped(Vec(layout.slices.size, new L2SliceUpstreamPort(layout)))
    val returnReset = Input(Reset())
  })

  // REQ/EVT acquire a destination from the SAM. Responses and write data
  // already carry the slice NID supplied by the original transaction.
  private def mapped[T <: Bundle](port: DecoupledIO[T], addr: UInt, target: T => UInt): DecoupledIO[T] = {
    val result = Wire(chiselTypeOf(port))
    result <> port
    target(result.bits) := L2AddressMapping.homeNID(addr, layout)
    result
  }

  private def route[T <: Bundle](name: String, sources: Seq[DecoupledIO[T]], sinks: Seq[DecoupledIO[T]],
                                 nids: Seq[Int], eligible: Int => Seq[Int], target: T => UInt,
                                 alwaysReady: Boolean = false): Unit = {
    require(sinks.size == nids.size)
    val routes = sinks.zipWithIndex.flatMap { case (sink, i) =>
      val candidates = eligible(i).map { j =>
        val source = sources(j)
        val lane = Wire(Decoupled(chiselTypeOf(source.bits)))
        lane.bits := source.bits
        lane.valid := source.valid && target(source.bits) === nids(i).U
        (j, lane)
      }
      if (candidates.size == 1) sink <> candidates.head._2
      else fastArb(candidates.map(_._2), sink, Some(s"${name}_$i"))
      candidates
    }
    sources.zipWithIndex.foreach { case (source, j) =>
      // With Exchange each slice has exactly one RSP/DAT source. Preserve
      // the unconditional ready contract, including cycles with valid low.
      source.ready := (if (alwaysReady) true.B else routes.collect {
        case (`j`, lane) => lane.fire
      }.reduce(_ || _))
    }
  }

  private def accepting[T <: Bundle](sink: ValidIO[T]): DecoupledIO[T] = {
    val input = Wire(Decoupled(chiselTypeOf(sink.bits)))
    input.ready := true.B
    sink.valid := input.valid
    sink.bits := input.bits
    input
  }

  // -- REQ and EVT: physical home lookup --------------------------------
  val requests = (io.t1p.map(_.UpREQ) ++ io.t4p.map(_.UpREQ)).map { port =>
    mapped[FlitREQ](port, port.bits.Addr, _.TgtID)
  }
  val events = io.t1p.map(_.UpEVT).map { port =>
    mapped[FlitEVT](port, port.bits.Addr, _.TgtID)
  }
  if (layout.predecodeReq) {
    // Compute the Exchange set bit per source, in parallel with home selection.
    // Carry it through the same arbiter as the physical flit, including Type-4.
    class RoutedRequest extends Bundle {
      val flit = new FlitREQ
      val setBit = Bool()
    }
    val sources = requests.map { req =>
      val lane = Wire(Decoupled(new RoutedRequest))
      lane.valid := req.valid
      req.ready := lane.ready
      lane.bits.flit := req.bits
      lane.bits.setBit := L2AddressMapping.localBit(req.bits.Addr)
      lane
    }
    val sinks = io.slice.map { slice =>
      val winner = Wire(Decoupled(new RoutedRequest))
      winner.ready := slice.UpRXREQ.ready
      slice.UpRXREQ.valid := winner.valid
      slice.UpRXREQ.bits := winner.bits.flit
      slice.reqProbeSetBit.get := winner.bits.setBit
      winner
    }
    route[RoutedRequest]("UpRXREQ", sources, sinks, layout.sliceNIDs, layout.reqSources, _.flit.TgtID)
  } else {
    route[FlitREQ]("UpRXREQ", requests, io.slice.map(_.UpRXREQ), layout.sliceNIDs, layout.reqSources, _.TgtID)
  }
  route[FlitEVT]("UpRXEVT", events, io.slice.map(_.UpRXEVT), layout.sliceNIDs, layout.dcSources, _.TgtID)

  // -- RSP and DAT: deliver the winning flit to its slice ----------------
  route[FlitUpRSP]("UpRXRSP", io.t1p.map(_.UpRSP), io.slice.map(s => accepting(s.UpRXRSP)),
    layout.sliceNIDs, layout.dcSources, _.TgtID, alwaysReady = layout.affinity)
  route[FlitUpDAT]("UpRXDAT", io.t1p.map(_.UpDAT), io.slice.map(s => accepting(s.UpRXDAT)),
    layout.sliceNIDs, layout.dcSources, _.TgtID, alwaysReady = layout.affinity)

  // -- Probes and completions to Type-1 ports ---------------------------
  // A probe uses the slice's coherent client NID. A completion uses the
  // requester's SrcID. Without affinity only the first port receives probes.
  private def transmit[T <: Bundle](name: String, sources: Seq[DecoupledIO[T]],
                                    sinks: Seq[DecoupledIO[T]], target: T => UInt): Unit = {
    if (layout.affinity) {
      sinks.zipWithIndex.foreach { case (sink, ch) =>
        fastArb(layout.homeSlices(ch).map(sources(_)), sink, Some(s"${name}_$ch"))
      }
    } else {
      route(name, sources, sinks, layout.dcNIDs, layout.homeSlices, target)
    }
  }
  transmit[FlitSNP]("DnSNP", io.slice.map(_.UpTXSNP), io.t1p.map(_.DnSNP), _.TgtID)
  transmit[FlitDnRSP]("DnRSP", io.slice.map(_.UpTXRSP), io.t1p.map(_.DnRSP), _.TgtID)

  // -- Paired or legacy data returns ------------------------------------
  // Only the paired schedulers use the managed reset. Legacy beat arbiters
  // use the same top-level reset as the other channel arbiters.
  val returnFabric = withReset(if (layout.paired) io.returnReset else reset) {
    Module(new L2ReturnFabric(layout))
  }
  io.slice.zip(returnFabric.io.slice).foreach { case (slice, link) => link <> slice.UpTXDAT }
  io.t1p.zip(returnFabric.io.dcPort).foreach { case (port, data) => port.DnDAT <> data }
  io.t4p.zip(returnFabric.io.type4Port).foreach { case (port, data) => port.DnDAT <> data }
  io.l1Hint := returnFabric.io.l1Hint

  // -- Connection summary and routing invariants ------------------------
  println(s"L2UpstreamFabric mode=${layout.returnMode} slices=${layout.sliceNIDs.mkString(",")} " +
    s"Type1=${layout.dcNIDs.mkString(",")} Type4=${layout.type4NIDs.mkString(",")}")
  io.t1p.zipWithIndex.foreach { case (port, ch) =>
    val homes = layout.homeSlices(ch)
    val probes = layout.slices.filter(i => layout.dcChannel(i) == ch)
    val nid = layout.dcNIDs(ch).U
    def legalSlice(target: UInt): Bool = homes.map(i => target === layout.sliceNIDs(i).U).reduce(_ || _)
    println(s"  T1[$ch] nid=${layout.dcNIDs(ch)} REQ/EVT/RSP/DAT -> ${layout.sliceNames(homes)} " +
      s"DnRSP/DnDAT <- ${layout.sliceNames(homes)} DnSNP <- [${layout.sliceNames(probes)}]")
    when (port.UpRSP.valid) { assert(legalSlice(port.UpRSP.bits.TgtID), "UpRXRSP targets an unreachable slice") }
    when (port.UpDAT.valid) { assert(legalSlice(port.UpDAT.bits.TgtID), "UpRXDAT targets an unreachable slice") }
    if (layout.affinity) {
      when (port.UpREQ.valid) { assert(port.UpREQ.bits.SrcID === nid && port.UpREQ.bits.Addr(6) === ch.U) }
      when (port.UpEVT.valid) { assert(port.UpEVT.bits.SrcID === nid && port.UpEVT.bits.Addr(6) === ch.U) }
      when (port.UpRSP.valid) { assert(port.UpRSP.bits.SrcID === nid) }
      when (port.UpDAT.valid) { assert(port.UpDAT.bits.SrcID === nid) }
    }
  }
  layout.type4NIDs.zipWithIndex.foreach { case (nid, port) =>
    println(s"  T4[$port] nid=$nid REQ -> ${layout.sliceNames(layout.slices)} DnDAT <- ${layout.sliceNames(layout.slices)}")
  }
  io.slice.zipWithIndex.foreach { case (slice, i) =>
    when (slice.UpTXRSP.valid) {
      assert(layout.dcSources(i).map(ch => slice.UpTXRSP.bits.TgtID === layout.dcNIDs(ch).U).reduce(_ || _),
        "UpTXRSP targets an unreachable Type-1 port")
    }
    when (slice.UpTXSNP.valid) {
      assert(slice.UpTXSNP.bits.TgtID === layout.snoopNID(i).U)
      if (layout.affinity) assert(slice.UpTXSNP.bits.Addr(3) === layout.dcChannel(i).U)
    }
  }
}

// -- Slice upstream routing --------------------------------------------------
// Keep the payload shared until it reaches the TSHRs. The valid vector selects
// a single consumer by the full upstream TxnID (no slice bits to strip).
class L2UpstreamReply[T <: Bundle](gen: T, count: Int) extends Bundle {
  val bits = Output(gen)
  val valid = Output(Vec(count, Bool()))
}

class L2SliceUpstreamFabric(layout: L2UpstreamLayout, sliceIdx: Int)
                           (implicit val p: Parameters) extends Module with HasL2Params {
  val io = IO(new Bundle {
    val upstream = new L2SliceUpstreamPort(layout)

    val req = Decoupled(new FlitREQ)
    val evt = Decoupled(new FlitEVT)
    val rsp = new L2UpstreamReply(new FlitUpRSP, nMSHR)
    val dat = new L2UpstreamReply(new FlitUpDAT, nMSHR)

    val UpTXSNP = Flipped(Vec(nMSHR, Decoupled(new FlitSNP)))
    val UpTXRSP = Flipped(Vec(nMSHR, Decoupled(new FlitDnRSP)))
    val UpTXDAT = Vec(nMSHR, new L2TSHRReturnPort(layout.paired))
    val allocationOrder = Input(L2TSHRAge.matrix(nMSHR))

    // The module reset is the control leaf. TX arbiters retain their own
    // leaves so this boundary adds no reset stages or independent roots.
    val snpReset = Input(Reset())
    val rspReset = Input(Reset())
    val datReset = Input(Reset())
  })

  println(s"L2SliceUpstreamFabric S$sliceIdx REQ(${paramL2.upRxReqInputMode})/EVT(${paramL2.upRxEvtInputMode}) " +
    s"-> allocator; RSP/DAT pipeline=${paramL2.enableUpRxInputPipeline} TxnID -> $nMSHR TSHRs; " +
    s"TXSNP/TXRSP $nMSHR:1 snoopNID=${layout.snoopNID(sliceIdx)}")

  // -- Address-bearing entries -----------------------------------------
  // Allocation and early Directory admission both observe the same entry.
  io.req <> entryPipeline(io.upstream.UpRXREQ, paramL2.upRxReqInputMode, "up_rxreq_entry_queue")
  io.evt <> entryPipeline(io.upstream.UpRXEVT, paramL2.upRxEvtInputMode, "up_rxevt_entry_queue")

  // -- Responses and write data ----------------------------------------
  private def deliver[T <: Bundle](input: ValidIO[T], reply: L2UpstreamReply[T], txnID: T => UInt): Unit = {
    val valid = if (paramL2.enableUpRxInputPipeline) RegNext(input.valid, false.B) else input.valid
    val bits = if (paramL2.enableUpRxInputPipeline) RegEnable(input.bits, input.valid) else input.bits
    reply.bits := bits
    reply.valid.zipWithIndex.foreach { case (selected, i) => selected := valid && txnID(bits) === i.U }
    assert(!valid || reply.valid.asUInt.orR, "Upstream reply selects no TSHR")
  }
  deliver[FlitUpRSP](io.upstream.UpRXRSP, io.rsp, _.TxnID)
  deliver[FlitUpDAT](io.upstream.UpRXDAT, io.dat, _.TxnID)

  // -- Independent outbound channels -----------------------------------
  withReset(io.snpReset) { fastArb(io.UpTXSNP, io.upstream.UpTXSNP, Some("TSHRsToUpTXSNP")) }
  withReset(io.rspReset) { fastArb(io.UpTXRSP, io.upstream.UpTXRSP, Some("TSHRsToUpTXRSP")) }
  val returnFabric = withReset(io.datReset) {
    Module(new L2SliceReturnFabric(layout, sliceIdx, nMSHR))
  }
  returnFabric.io.allocationOrder := io.allocationOrder
  returnFabric.io.tshr <> io.UpTXDAT
  io.upstream.UpTXDAT <> returnFabric.io.out
}
