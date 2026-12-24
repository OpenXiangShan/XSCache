package oceanus.l2

import chisel3._
import chisel3.util._
import oceanus.compactchi.{FlitDnDAT, FlitDnDATWithoutData}
import org.chipsalliance.cde.config.Parameters
import xscache.oceanus.compactchi.HasCCHIParameters

// The hint names the original L1 request, not the returning TSHR's DBID.
// CCHI always returns the lower half first, so no keyword selector is needed.
class L2L1Hint(implicit val p: Parameters) extends Bundle with HasCCHIParameters {
  val txnId = UInt(paramCCHI.TxnID_Width.W)
}

class L2DataOffer(implicit val p: Parameters) extends Bundle with HasCCHIParameters {
  val target = UInt(paramCCHI.UpstreamNodeID_Width.W)
  val txnId = UInt(paramCCHI.TxnID_Width.W)
}

// Narrow slice-to-top nominations. Local selection holds the TSHR identity;
// global selection holds the slice identity. No payload travels on this path.
class L2DataSchedule(implicit p: Parameters) extends Bundle {
  val ordinary = Valid(new L2DataOffer)
  val direct = Valid(new L2DataOffer)
  val bookDirect = Input(Bool())
  val bookOrdinary = Input(Bool())
}

// Keep each slice's beat and its scheduling feedback on the same link.
// A booking reserves a future pair. Only data.fire transfers a beat now.
class L2ReturnLink(implicit p: Parameters) extends Bundle {
  val data = Decoupled(new FlitDnDAT)
  val schedule = new L2DataSchedule
}

// One TSHR lane, viewed from the local scheduler. Only the header follows
// the beat owner. Both payload halves are available for flat selection.
class L2UpTXDATLane(implicit val p: Parameters) extends Bundle with HasCCHIParameters {
  val valid  = Input(Bool())
  val ready  = Output(Bool())
  val header = Input(new FlitDnDATWithoutData)
  val lower  = Input(UInt(paramCCHI.Data_Width.W))
  val upper  = Input(UInt(paramCCHI.Data_Width.W))

  val prepare = Input(Bool())
  val pair    = Input(Bool())
  val launch  = Input(Bool())
  val direct  = Input(Bool())
}

// Combinational round-robin helpers. Each arbiter owns its mask register
// and advances it only when its selection is consumed or retained locally.
object L2UpTXDAT {
  def select(req: UInt, mask: UInt): UInt = {
    val above = req & mask
    PriorityEncoderOH(Mux(above.orR, above, req))
  }

  def nextMask(winner: UInt): UInt = {
    VecInit((0 until winner.getWidth).map(i => if (i == 0) false.B else winner(i - 1, 0).orR)).asUInt
  }
}

// Each local scheduler can offer two candidates, send one beat and book
// at most one future line per cycle. Exchange uses separate schedulers for
// DCache and Type-4 traffic. A booking retains the TSHR, not a copy of its data.
class L2UpTXDATLocal(numTSHRs: Int)(implicit p: Parameters) extends Module {
  val io = IO(new Bundle {
    val tshr = Vec(numTSHRs, new L2UpTXDATLane)
    val schedule = new L2DataSchedule
    val UpTXDAT = Decoupled(new FlitDnDAT)
  })

  // -- Reservation and beat ownership --------------------------------
  // A booking at H advances through S1/S2/S3. Its lower beat is due at
  // H+3; the accepted lower beat locks the same TSHR for the upper beat.
  val reservation_s1_oh = RegInit(0.U(numTSHRs.W))
  val reservation_s2_oh = RegInit(0.U(numTSHRs.W))
  val reservation_s3_oh = RegInit(0.U(numTSHRs.W))
  reservation_s2_oh := reservation_s1_oh
  reservation_s3_oh := reservation_s2_oh
  val reservation_busy = reservation_s1_oh | reservation_s2_oh | reservation_s3_oh
  val beat_upper_owner_oh = RegInit(0.U(numTSHRs.W))

  // -- Ordinary lookahead --------------------------------------------
  // Prepare includes the last beat being issued this cycle. Select now
  // so an unreserved pair can fire as soon as both beats become valid.
  val ordinary_prepare = VecInit(io.tshr.map(_.prepare)).asUInt
  val ordinary_candidates = ordinary_prepare & ~reservation_busy
  val ordinary_rr_mask = RegInit(0.U(numTSHRs.W))
  val ordinary_owner_oh = RegInit(0.U(numTSHRs.W))
  val ordinary_select_oh = L2UpTXDAT.select(ordinary_candidates, ordinary_rr_mask)
  val ordinary_fire = io.UpTXDAT.fire && !beat_upper_owner_oh.orR && !reservation_s3_oh.orR

  when (!ordinary_owner_oh.orR && ordinary_candidates.orR) {
    ordinary_rr_mask := L2UpTXDAT.nextMask(ordinary_select_oh)
  }
  when (io.schedule.bookOrdinary || ordinary_fire) {
    ordinary_owner_oh := 0.U
  }.elsewhen (!ordinary_owner_oh.orR) {
    ordinary_owner_oh := ordinary_select_oh
  }

  // -- Direct DS hits -------------------------------------------------
  // The DS launch is already one-hot. With no backlog a qualified hit
  // bypasses priority selection. Retain a losing offer until it is booked;
  // contention must not turn a direct hit into an unhinted ordinary line.
  val direct_eligible = VecInit(io.tshr.map(_.direct)).asUInt
  val direct_launch_oh = VecInit(io.tshr.map(_.launch)).asUInt
  val direct_candidates = direct_eligible & ~reservation_busy & ~beat_upper_owner_oh
  val direct_has_backlog = RegNext(direct_candidates.orR, false.B)
  val direct_bypass = !direct_has_backlog && (direct_eligible & direct_launch_oh).orR
  val direct_rr_mask = RegInit(0.U(numTSHRs.W))
  val direct_pending_oh = RegInit(0.U(numTSHRs.W))
  val direct_select_oh = L2UpTXDAT.select(direct_candidates, direct_rr_mask)
  val direct_owner_oh = Mux(direct_pending_oh.orR, direct_pending_oh, direct_launch_oh)

  when (!direct_pending_oh.orR && direct_candidates.orR && !direct_bypass) {
    direct_rr_mask := L2UpTXDAT.nextMask(direct_select_oh)
  }
  when (io.schedule.bookDirect) {
    direct_pending_oh := 0.U
  }.elsewhen (!direct_pending_oh.orR) {
    direct_pending_oh := Mux(direct_bypass, direct_launch_oh, direct_select_oh)
  }

  // -- Slice nominations and global booking feedback ------------------
  private def offer(dest: ValidIO[L2DataOffer], selected: UInt, valid: Bool): Unit = {
    dest.valid := valid
    dest.bits.target := Mux1H(selected, io.tshr.map(_.header.TgtID))
    dest.bits.txnId := Mux1H(selected, io.tshr.map(_.header.TxnID))
  }
  offer(io.schedule.ordinary, ordinary_owner_oh, ordinary_owner_oh.orR)
  offer(io.schedule.direct, direct_owner_oh, direct_pending_oh.orR || direct_bypass)
  reservation_s1_oh := Mux(io.schedule.bookDirect, direct_owner_oh,
                        Mux(io.schedule.bookOrdinary, ordinary_owner_oh, 0.U))

  // -- Beat selection and flat payload mux ----------------------------
  // Priority: finish an existing pair, honor a due booking, then serve
  // ordinary traffic. Only an actual transfer advances the beat phase.
  val beat_owner_oh = Mux(beat_upper_owner_oh.orR, beat_upper_owner_oh,
                      Mux(reservation_s3_oh.orR, reservation_s3_oh, ordinary_owner_oh))
  io.UpTXDAT.valid := beat_owner_oh.orR
  io.UpTXDAT.bits.excludeAs[FlitDnDATWithoutData](_.Data) :<= Mux1H(beat_owner_oh, io.tshr.map(_.header))
  io.tshr.zipWithIndex.foreach { case (lane, i) =>
    lane.ready := beat_owner_oh(i) && io.UpTXDAT.ready
  }

  // Keep the phase flags parallel to the one-hot owners. This avoids a
  // serial beat mux on each TSHR's wide data path.
  val beat_upper_valid = RegInit(false.B)
  val reservation_due_valid = RegNext(reservation_s2_oh.orR, false.B)
  when (io.UpTXDAT.fire) {
    beat_upper_owner_oh := Mux(beat_upper_owner_oh.orR, 0.U, beat_owner_oh)
    beat_upper_valid := !beat_upper_valid
  }
  val beat_lower_select_oh = reservation_s3_oh |
    Mux(beat_upper_valid || reservation_due_valid, 0.U, ordinary_owner_oh)
  val beat_upper_select_oh = beat_upper_owner_oh
  io.UpTXDAT.bits.Data := Mux1H(beat_lower_select_oh, io.tshr.map(_.lower)) |
                          Mux1H(beat_upper_select_oh, io.tshr.map(_.upper))

  // -- Local invariants ------------------------------------------------
  val pair_ready = VecInit(io.tshr.map(_.pair)).asUInt
  assert((ordinary_owner_oh & ~pair_ready) === 0.U)
  assert((direct_pending_oh & ~direct_candidates) === 0.U)
  assert(PopCount(direct_launch_oh) <= 1.U)
  assert(!(io.schedule.bookDirect && io.schedule.bookOrdinary))
  assert(beat_upper_valid === beat_upper_owner_oh.orR && reservation_due_valid === reservation_s3_oh.orR)
  when (reservation_s3_oh.orR) {
    assert(!beat_upper_owner_oh.orR && io.UpTXDAT.fire && (pair_ready & reservation_s3_oh).orR)
  }
  when (io.UpTXDAT.valid) {
    assert(PopCount(Cat(beat_upper_select_oh, beat_lower_select_oh)) === 1.U)
    assert(PopCount(beat_owner_oh) === 1.U && Mux1H(beat_owner_oh, io.tshr.map(_.valid)))
    assert(io.UpTXDAT.bits.DataID === beat_upper_owner_oh.orR.asUInt)
  }
}

// One global scheduler per return domain. The local scheduler retains the TSHR;
// this module retains the matching slice identity for each destination.
// In port_* vectors the index selects the port and each one-hot bit selects
// a slice. In slice_* vectors the index selects the slice directly.
class L2UpTXDATGlobal(numSlices: Int, portNIDs: Seq[Int], numHintPorts: Int, precise: Boolean)
                     (implicit p: Parameters) extends Module {
  private val numPorts = portNIDs.size
  val io = IO(new Bundle {
    val slice = Flipped(Vec(numSlices, Decoupled(new FlitDnDAT)))
    val schedule = Flipped(Vec(numSlices, new L2DataSchedule))

    val port = Vec(numPorts, Decoupled(new FlitDnDAT))
    val l1Hint = Vec(numHintPorts, Valid(new L2L1Hint))
  })

  private def matches(nid: Int, offer: ValidIO[L2DataOffer]): Bool =
    offer.valid && offer.bits.target === nid.U

  // -- Port reservations and slice availability -----------------------
  // H: book a pair. H+1/S1: block adjacent bookings. H+2/S2: block
  // ordinary starts that would overlap. H+3/S3: send D0. H+4: send D1.
  private def emptyOwners = VecInit(Seq.fill(numPorts)(0.U(numSlices.W)))
  val port_booking_oh = Wire(Vec(numPorts, UInt(numSlices.W)))
  val port_winner_oh = Wire(Vec(numPorts, UInt(numSlices.W)))
  val port_accept_oh = Wire(Vec(numPorts, UInt(numSlices.W)))
  val port_reservation_s1_oh = RegInit(emptyOwners)
  val port_reservation_s2_oh = RegInit(emptyOwners)
  val port_reservation_s3_oh = RegInit(emptyOwners)
  val port_upper_owner_oh = RegInit(emptyOwners)

  port_reservation_s1_oh := port_booking_oh
  port_reservation_s2_oh := port_reservation_s1_oh
  port_reservation_s3_oh := port_reservation_s2_oh

  val slice_busy_s1 = port_reservation_s1_oh.reduce(_ | _)
  val slice_busy_s2 = port_reservation_s2_oh.reduce(_ | _)
  val slice_busy_s3 = port_reservation_s3_oh.reduce(_ | _)
  val slice_occupied = port_upper_owner_oh.reduce(_ | _) | slice_busy_s2 | slice_busy_s3
  val slice_booked = port_booking_oh.reduce(_ | _)
  val slice_use_ordinary = Wire(Vec(numSlices, Bool()))

  // -- Per-slice class selection and fairness -------------------------
  // Ordinary pairs normally transmit immediately. If a reservation blocks
  // the next start, or a blocked pair has waited eight cycles, allow it to
  // compete for H+3. Limit consecutive ordinary bookings to two while a
  // direct offer waits. A lost arbitration retries the same class.
  if (precise) {
    val slice_wait_count = RegInit(VecInit(Seq.fill(numSlices)(0.U(4.W))))
    val slice_ordinary_streak = RegInit(VecInit(Seq.fill(numSlices)(0.U(2.W))))
    val slice_retry = RegInit(VecInit(Seq.fill(numSlices)(false.B)))
    val slice_retry_ordinary = Reg(Vec(numSlices, Bool()))

    io.schedule.zipWithIndex.foreach { case (link, s) =>
      val next_busy = slice_busy_s2(s) || portNIDs.indices.map { j =>
        matches(portNIDs(j), link.ordinary) && port_reservation_s2_oh(j).orR
      }.reduce(_ || _)
      val unavailable = slice_occupied(s) || portNIDs.indices.map { j =>
        matches(portNIDs(j), link.ordinary) && (port_upper_owner_oh(j).orR ||
          port_reservation_s2_oh(j).orR || port_reservation_s3_oh(j).orR)
      }.reduce(_ || _)
      val urgent = link.ordinary.valid && (next_busy || (slice_wait_count(s)(3) && unavailable))
      slice_use_ordinary(s) := Mux(slice_retry(s), slice_retry_ordinary(s),
        urgent && (!slice_ordinary_streak(s)(1) || !link.direct.valid))
      slice_retry(s) := (slice_use_ordinary(s) || link.direct.valid) && !slice_booked(s)
      slice_retry_ordinary(s) := slice_use_ordinary(s)

      val immediate = io.slice(s).ready && !io.slice(s).bits.DataID.orR && !slice_busy_s3(s)
      when (immediate || link.bookOrdinary || !link.ordinary.valid) {
        slice_wait_count(s) := 0.U
      }.elsewhen (!slice_wait_count(s)(3)) {
        slice_wait_count(s) := slice_wait_count(s) + 1.U
      }
      when (link.bookDirect || !link.direct.valid) {
        slice_ordinary_streak(s) := 0.U
      }.elsewhen (link.bookOrdinary && !slice_ordinary_streak(s)(1)) {
        slice_ordinary_streak(s) := slice_ordinary_streak(s) + 1.U
      }
    }
  } else {
    slice_use_ordinary.foreach(_ := false.B)
  }

  // Booking reserves a future pair; ready acknowledges a beat sent now.
  // These are independent events and can belong to different TSHRs.
  io.schedule.zipWithIndex.foreach { case (link, s) =>
    io.slice(s).ready := port_accept_oh.map(_(s)).reduce(_ || _)
    link.bookDirect := slice_booked(s) && !slice_use_ordinary(s)
    link.bookOrdinary := slice_booked(s) && slice_use_ordinary(s)
    assert(!link.ordinary.valid || portNIDs.map(matches(_, link.ordinary)).reduce(_ || _))
    assert(!link.direct.valid || portNIDs.take(numHintPorts).map(matches(_, link.direct)).foldLeft(false.B)(_ || _))
    assert(PopCount(port_winner_oh.map(_(s))) <= 1.U)
    assert(PopCount(port_booking_oh.map(_(s))) <= 1.U)
  }

  // -- Per-port arbitration -------------------------------------------
  val port_booking_rr_mask = RegInit(emptyOwners)
  val port_ordinary_rr_mask = RegInit(emptyOwners)
  val port_ordinary_oh = Wire(Vec(numPorts, UInt(numSlices.W)))
  val port_held_oh = Option.when(!precise)(RegInit(emptyOwners))
  val port_fixed_route_oh = Option.when(precise)(RegInit(emptyOwners))

  io.port.zipWithIndex.foreach { case (port, j) =>
    val nid = portNIDs(j)
    val booking_candidates = VecInit(io.schedule.zipWithIndex.map { case (link, s) =>
      !slice_busy_s1(s) && Mux(slice_use_ordinary(s), matches(nid, link.ordinary), matches(nid, link.direct))
    }).asUInt
    val book = booking_candidates.orR && !port_reservation_s1_oh(j).orR
    val booking_select_oh = L2UpTXDAT.select(booking_candidates, port_booking_rr_mask(j))
    port_booking_oh(j) := Mux(book, booking_select_oh, 0.U)
    when (book) { port_booking_rr_mask(j) := L2UpTXDAT.nextMask(booking_select_oh) }

    // An immediate pair needs this cycle and the next on both the port
    // and the slice. With hints off the sink may stall: hold the winner.
    val ordinary_candidates = VecInit(io.schedule.zipWithIndex.map { case (link, s) =>
      !slice_occupied(s) && !slice_use_ordinary(s) && matches(nid, link.ordinary)
    }).asUInt
    val free = !port_upper_owner_oh(j).orR && !port_reservation_s2_oh(j).orR && !port_reservation_s3_oh(j).orR
    val ordinary_req = Mux(free, ordinary_candidates, 0.U)
    val ordinary_select_oh = L2UpTXDAT.select(ordinary_req, port_ordinary_rr_mask(j))
    val ordinary_fire = free && port.fire
    if (precise) {
      port_ordinary_oh(j) := ordinary_select_oh
    } else {
      val held = port_held_oh.get(j)
      port_ordinary_oh(j) := Mux(held.orR, held, ordinary_select_oh)
      held := Mux(ordinary_fire, 0.U, port_ordinary_oh(j))
      assert((port_ordinary_oh(j) & ~ordinary_req) === 0.U)
    }
    when (ordinary_fire) { port_ordinary_rr_mask(j) := L2UpTXDAT.nextMask(port_ordinary_oh(j)) }

    // -- Beat ownership and payload routing ---------------------------
    val upper = port_upper_owner_oh(j)
    val due = port_reservation_s3_oh(j)
    val winner = port_winner_oh(j)
    winner := Mux(upper.orR, upper, Mux(due.orR, due, port_ordinary_oh(j)))
    port.valid := winner.orR
    port.bits := Mux1H(winner, io.slice.map(_.bits))
    port_accept_oh(j) := Mux(port.ready, winner, 0.U)
    when (port.fire) { upper := Mux(upper.orR, 0.U, winner) }

    // D1 and reserved D0 have known routes one cycle ahead. OR in the
    // same-cycle ordinary winner without adding a data pipeline stage.
    val first = port.fire && !upper.orR
    port_fixed_route_oh.foreach { route =>
      route(j) := Mux(first, winner, port_reservation_s2_oh(j))
      val payload_route_oh = route(j) | port_ordinary_oh(j)
      assert(payload_route_oh === winner)
      port.bits.Data := Mux1H(payload_route_oh, io.slice.map(_.bits.Data))
    }

    // -- Pair integrity and precise Type-1 hints ----------------------
    when (port.valid) {
      assert(port.bits.TgtID === nid.U && port.bits.DataID === upper.orR.asUInt)
      assert(Mux1H(winner, io.slice.map(_.valid)))
      if (precise) assert(port.ready, "Precise L1 hints require continuously accepting return ports")
    }
    val id = Cat(port.bits.TxnID, port.bits.SrcID, port.bits.DBID)
    val first_id = RegEnable(id, first)
    when (upper.orR) { assert(port.valid && id === first_id) }

    // Only direct bookings make a promise to L1. Ordinary reservations
    // use the same pipeline without generating a hint.
    if (j < numHintPorts) {
      val hint = io.l1Hint(j)
      hint.valid := (port_booking_oh(j) & ~slice_use_ordinary.asUInt).orR
      hint.bits.txnId := Mux1H(port_booking_oh(j), io.schedule.map(_.direct.bits.txnId))
      val hint_due = ShiftRegister(hint.valid, 3, false.B, true.B)
      val hint_txn = ShiftRegister(hint.bits.txnId, 3)
      when (hint_due) { assert(first && port.bits.TxnID === hint_txn) }
      when (RegNext(hint_due, false.B)) { assert(port.fire && upper.orR) }
    }
  }
}

// Exchange assigns each slice to one DCache channel at elaboration. Channel
// numbers index the Type-1 port table; the NIDs need not be consecutive.
case class L2ReturnLayout(dcNIDs: Seq[Int], type4NIDs: Seq[Int]) {
  require(dcNIDs.size == 2)

  val slices = 0 until 4
  val hasType4 = type4NIDs.nonEmpty

  def dcChannel(slice: Int): Int = slice % 2
  def homeSlices(ch: Int): Seq[Int] = slices.filter(dcChannel(_) == ch)
}

// Each slice can send one DCache beat and one Type-4 beat in parallel.
// The TSHRs retain both halves of each line until their beats are accepted.
class L2SliceReturnFabric(layout: L2ReturnLayout, sliceIdx: Int, numTSHRs: Int)
                         (implicit p: Parameters) extends Module {
  val io = IO(new Bundle {
    val tshr = Vec(numTSHRs, new L2UpTXDATLane)
    val dc = new L2ReturnLink
    val type4 = Option.when(layout.hasType4)(new L2ReturnLink)
  })

  // -- Independent local schedulers -----------------------------------
  val dcScheduler = Module(new L2UpTXDATLocal(numTSHRs))
  io.dc.data <> dcScheduler.io.UpTXDAT
  io.dc.schedule <> dcScheduler.io.schedule

  val type4Scheduler = Option.when(layout.hasType4)(Module(new L2UpTXDATLocal(numTSHRs)))
  type4Scheduler.foreach { scheduler =>
    io.type4.get.data <> scheduler.io.UpTXDAT
    io.type4.get.schedule <> scheduler.io.schedule
  }

  // -- TSHR destination and beat acceptance ---------------------------
  // Decode TgtID on the nomination path so the wide payload can feed both
  // selectors directly. Only DCache can nominate a direct DS hit for a hint.
  private val dcNID = layout.dcNIDs(layout.dcChannel(sliceIdx))
  io.tshr.zipWithIndex.foreach { case (lane, i) =>
    val toDC = lane.header.TgtID === dcNID.U
    val toType4 = layout.type4NIDs.map(nid => lane.header.TgtID === nid.U).foldLeft(false.B)(_ || _)
    val dc = dcScheduler.io.tshr(i)
    val type4 = type4Scheduler.map(_.io.tshr(i))

    (dc +: type4.toSeq).foreach { input =>
      input.valid  := lane.valid
      input.header := lane.header
      input.lower  := lane.lower
      input.upper  := lane.upper
      input.pair   := lane.pair
    }

    dc.prepare := toDC && lane.prepare
    dc.direct  := toDC && lane.direct
    dc.launch  := toDC && lane.launch

    type4.foreach { input =>
      input.prepare := toType4 && lane.prepare
      input.direct  := false.B
      input.launch  := false.B
    }

    // A single TSHR can advance on only one return path per cycle.
    val type4Ready = type4.map(_.ready).getOrElse(false.B)
    lane.ready := dc.ready || type4Ready
    assert(!(dc.ready && type4Ready))
    when (lane.prepare || lane.direct) { assert(toDC ^ toType4) }
  }
}

// Only selected beats and nominations cross the slice boundary. Each global
// scheduler returns bookings and beat acknowledgements to its own local lanes.
class L2ReturnFabric(layout: L2ReturnLayout, enableL1Hint: Boolean)
                    (implicit p: Parameters) extends Module {
  val io = IO(new Bundle {
    val dc = Flipped(Vec(layout.slices.size, new L2ReturnLink))
    val type4 = Option.when(layout.hasType4)(Flipped(Vec(layout.slices.size, new L2ReturnLink)))

    val dcPort = Vec(layout.dcNIDs.size, Decoupled(new FlitDnDAT))
    val type4Port = Vec(layout.type4NIDs.size, Decoupled(new FlitDnDAT))
    val l1Hint = Vec(layout.dcNIDs.size, Valid(new L2L1Hint))
  })

  // -- DCache: S0/S2 to DC0, S1/S3 to DC1 ----------------------------
  // Each channel books its own port and emits the corresponding L1 hint.
  val dcScheduler = layout.dcNIDs.zipWithIndex.map { case (nid, ch) =>
    Module(new L2UpTXDATGlobal(layout.homeSlices(ch).size, Seq(nid), 1, enableL1Hint))
  }
  dcScheduler.zipWithIndex.foreach { case (scheduler, ch) =>
    layout.homeSlices(ch).zipWithIndex.foreach { case (slice, i) =>
      scheduler.io.slice(i) <> io.dc(slice).data
      scheduler.io.schedule(i) <> io.dc(slice).schedule
    }
    io.dcPort(ch) <> scheduler.io.port(0)
    io.l1Hint(ch) := scheduler.io.l1Hint(0)
  }

  // -- Type-4: ICache and PTW share all four slices --------------------
  // These ports never receive hints and may stall independently of DCache.
  io.type4.foreach { links =>
    val type4Scheduler = Module(new L2UpTXDATGlobal(links.size, layout.type4NIDs, 0, precise = false))
    links.zipWithIndex.foreach { case (link, i) =>
      type4Scheduler.io.slice(i) <> link.data
      type4Scheduler.io.schedule(i) <> link.schedule
    }
    io.type4Port <> type4Scheduler.io.port
  }
}
