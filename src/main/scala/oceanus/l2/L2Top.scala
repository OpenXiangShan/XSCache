package oceanus.l2

import chisel3._
import chisel3.util._
import utility._
import oceanus.compactchi._
import oceanus.l2.L2Common.fastArb
import org.chipsalliance.cde.config.Parameters
import freechips.rocketchip.util.SeqToAugmentedSeq
import oceanus.chi.intf.CHIRNFInterface


sealed trait L2UpstreamPortType
object L2UpstreamPortType {
  case object Type1 extends L2UpstreamPortType
  case object Type4 extends L2UpstreamPortType
}

case class L2UpstreamTableEntry(portType: L2UpstreamPortType, nid: Int)

/* Upstream CCHI port table of an Oceanus L2: which upstream ports are exported
 * and which node ID each of them takes.
 *
 * Multiple Type-1 ports are taken as different upstream sources of the SAME
 * coherent client: they share the single client bit in the Directory (only one
 * Type-1 client is supported for now), and all their node IDs are passed to
 * L2ClientTable translated as the same client.
 *
 * Multiple Type-1 ports must have disjoint line ownership. Exchange uses
 * Type-1 table order as the PA[6] channel number and checks it on REQ/EVT.
 *
 * Snoop contract when affinity is disabled: every slice sends all snoops to
 * the first Type-1 port in table order (io.t1p(0)), even for lines acquired
 * through another port. The upstream client must handle snoops for all banks
 * there or forward them by address to the owning bank. Independent per-bank
 * snoop receivers alone cannot satisfy this contract. */
class L2UpstreamTable(val entries: Seq[L2UpstreamTableEntry]) {
  require(entries.nonEmpty, "L2UpstreamTable must contain at least one entry")
  require(entries.map(_.nid).distinct.size == entries.size,
    s"Duplicated node ID in L2UpstreamTable: ${entries.map(_.nid).mkString(", ")}")
  require(entries.exists(_.portType == L2UpstreamPortType.Type1),
    "L2UpstreamTable must contain at least one Type-1 port (the coherent upstream client)")

  val type1 = entries.filter(_.portType == L2UpstreamPortType.Type1)
  val type4 = entries.filter(_.portType == L2UpstreamPortType.Type4)
}

object L2UpstreamTable {
  def defaults = new L2UpstreamTable(Seq(
    L2UpstreamTableEntry(L2UpstreamPortType.Type1, 0),
    L2UpstreamTableEntry(L2UpstreamPortType.Type4, 4),
    L2UpstreamTableEntry(L2UpstreamPortType.Type4, 5)
  ))
}

class L2Configuration(
  val nodeId: Int,
  val eSAM: Boolean,
  val slices: Seq[Int],
  val upstream: L2UpstreamTable = L2UpstreamTable.defaults,
  // Four-slice, dual-channel DCache clients select their port with PA[6].
  // Set this to false for clients using a different channel selection rule.
  // With multiple Type-1 ports, see the shared snoop contract in L2UpstreamTable.
  val addressSelectedChannels: Boolean = true
) {
  def sliceNum = slices.size
}

class L2Top(val config: L2Configuration)(implicit val p: Parameters) extends Module with HasL2Params {

  require(config.eSAM, "L1 internal SAM not supported yet for Downstream CHI RXSNP link")
  private val layout = new L2UpstreamLayout(config, paramL2)

  val io = IO(new Bundle {
    val t1p = Vec(layout.dcNIDs.size, new CCHIInterfaceType1)
    val t4p = Vec(layout.type4NIDs.size, new CCHIInterfaceType4)

    val l1Hint = Vec(layout.dcNIDs.size, Valid(new L2L1Hint))

    val chi = new CHIRNFInterface
    val resetDft = if (paramL2.hasMbist) Some(Input(new DFTResetSignals)) else None
  })

  private val managedReset = if (paramL2.bypassResetGen) {
    println("reset tree timing might fail")
    reset
  } else {
    withReset(reset.asAsyncReset) {
      val resetGen = Module(new ResetGen(3))
      resetGen.dft := io.resetDft.getOrElse(0.U.asTypeOf(new DFTResetSignals))
      resetGen.o_reset
    }
  }

  // -- Upstream CCHI and slice connections -------------------------------
  // The channel arbiters run on the top reset. Paired return schedulers
  // release with the slices after the managed reset has synchronized.
  val upstreamFabric = Module(new L2UpstreamFabric(layout))
  upstreamFabric.io.returnReset := managedReset
  upstreamFabric.io.t1p <> io.t1p
  upstreamFabric.io.t4p <> io.t4p
  io.l1Hint := upstreamFabric.io.l1Hint

  val slices = Seq.tabulate(config.sliceNum) { i =>
    withReset(managedReset) {
      Module(new L2TSHRCtrl(config.sliceNum, i, config.slices(i), config.nodeId, Some(layout)))
    }
  }
  slices.zipWithIndex.foreach { case (slice, i) =>
    upstreamFabric.io.slice(i) <> slice.io.upstream
    slice.io.consts.sliceIdx := i.U
    slice.io.consts.sliceNID := config.slices(i).U
    slice.io.consts.nodeId := config.nodeId.U
    slice.io.consts.clientNID := layout.snoopNID(i).U
  }

  // - Downstream CHI Link
  val chiLink = withReset(managedReset) {
    Module(new L2DownstreamCHI(predecodeSnp = layout.predecodeSnp))
  }

  fastArb(slices.map(_.io.DnTXREQ), chiLink.io.txreq, Some("CHI_TXREQ"))
  fastArb(slices.map(_.io.DnTXRSP), chiLink.io.txrsp, Some("CHI_TXRSP"))
  fastArb(slices.map(_.io.DnTXDAT), chiLink.io.txdat, Some("CHI_TXDAT"))

  // CHI carries PA[47:3]. Exchange routes by physical index; the existing
  // shared multi-slice interface assumes that slice NIDs equal indices.
  val snoopAddress = chiLink.io.rxsnp.bits.Addr.get << 3
  val rxsnpSliceId = Wire(UInt(log2Ceil(config.sliceNum).W))
  if (layout.predecodeSnp) {
    // Only the high home bit is hashed. PA[6] still identifies the DCache bank.
    rxsnpSliceId := Cat(chiLink.io.snpHomeHigh.get, snoopAddress(6))
    when (chiLink.io.rxsnp.valid) {
      assert(rxsnpSliceId === L2AddressMapping.homeIndex(snoopAddress, layout))
    }
  } else {
    rxsnpSliceId := (if (layout.affinity || config.sliceNum == 1) L2AddressMapping.homeIndex(snoopAddress, layout)
                     else L2AddressMapping.homeNID(snoopAddress, layout))
  }

  slices.zipWithIndex.foreach { case (slice, i) => {
    slice.io.DnRXSNP.bits := chiLink.io.rxsnp.bits
    slice.io.snpProbeSetBit.foreach(_ := chiLink.io.snpProbeSetBit.get)
    slice.io.DnRXSNP.valid := chiLink.io.rxsnp.valid && rxsnpSliceId === i.U
  }}
  chiLink.io.rxsnp.ready := slices.map(_.io.DnRXSNP.ready)(rxsnpSliceId)

  slices.foreach { case (slice) => {
    slice.io.DnRXRSP.bits := chiLink.io.rxrsp.bits
    slice.io.DnRXRSP.valid := chiLink.io.rxrsp.valid && slice.routeSliceFromTxnID(chiLink.io.rxrsp.bits.TxnID.get)
  }}

  slices.foreach { case (slice) => {
    slice.io.DnRXDAT.bits := chiLink.io.rxdat.bits
    slice.io.DnRXDAT.valid := chiLink.io.rxdat.valid && slice.routeSliceFromTxnID(chiLink.io.rxdat.bits.TxnID.get)
  }}

  chiLink.io.exitco.foreach(_ := false.B) // TODO: Export when implement L2 Power Down

  io.chi <> chiLink.io.out

  // -- Coherent client lookup
  val clientTable = withReset(managedReset) { Module(new L2ClientTable(config.sliceNum, layout.dcNIDs)) }

  clientTable.io.queryEVT.zip(slices.map(_.io.toClientTableEVT)).foreach { case (sinks, sources) => {
    sinks.zip(sources).foreach { case (sink, source) => sink := source }
  }}

  clientTable.io.queryREQ.zip(slices.map(_.io.toClientTableREQ)).foreach { case (sinks, sources) => {
    sinks.zip(sources).foreach { case (sink, source) => sink := source }
  }}

  clientTable.io.clientsEVT.zip(slices.map(_.io.fromClientTableEVT)).foreach { case (sources, sinks) => {
    sinks.zip(sources).foreach { case (sink, source) => sink := source }
  }}

  clientTable.io.clientsREQ.zip(slices.map(_.io.fromClientTableREQ)).foreach { case (sources, sinks) => {
    sinks.zip(sources).foreach { case (sink, source) => sink := source }
  }}

  // -- Downstream protocol credits
  val pCreditPool = withReset(managedReset) { Module(new L2PCreditPool(config.sliceNum)) }

  pCreditPool.io.pCrdGrant := chiLink.io.pCrdGrant

  pCreditPool.io.mshrQuery.zip(slices.map(_.io.toPCreditPool)).foreach { case (sinks, sources) => {
    sinks.zip(sources).foreach { case (sink, source) => sink := source }
  }}

  pCreditPool.io.mshrGrant.zip(slices.map(_.io.fromPCreditPool)).foreach { case (sources, sinks) => {
    sinks.zip(sources).foreach { case (sink, source) => sink := source }
  }}
}
