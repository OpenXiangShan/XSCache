package oceanus.l2

import chisel3._
import chisel3.util._
import oceanus.compactchi.{FlitDnDAT, FlitDnDATWithoutData}
import oceanus.l2.L2Common.fastArb
import org.chipsalliance.cde.config.Parameters
import utility.{PerfCounterOptionsKey, XSPerfAccumulate}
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
  val preferOrdinary = Output(Bool())
  val directPressure = Output(Bool())
  val refill = Valid(new L2L1Hint)
  val allowRefill = Input(Bool())
  val bookDirect = Input(Bool())
  val bookOrdinary = Input(Bool())
}

// Keep each slice's beat and its scheduling feedback on the same link.
// A booking reserves a future pair. Only data.fire transfers a beat now.
class L2ReturnLink(paired: Boolean)(implicit p: Parameters) extends Bundle {
  val data = Decoupled(new FlitDnDAT)
  val schedule = Option.when(paired)(new L2DataSchedule)
}

// The primary link serves all clients except in Exchange, where it is
// dedicated to the slice's owning DCache channel.
class L2SliceReturnPort(layout: L2UpstreamLayout)(implicit p: Parameters) extends Bundle {
  val primary = new L2ReturnLink(layout.paired)
  val type4 = Option.when(layout.separateType4)(new L2ReturnLink(paired = true))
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
  val refill  = Input(Bool())
  val refillBook = Output(Bool())
}

// Legacy arbitration consumes a complete beat. Paired scheduling sees the
// two buffer halves directly, so no beat mux precedes local selection.
class L2TSHRReturnPort(paired: Boolean)(implicit p: Parameters) extends Bundle {
  val beat = Option.when(!paired)(Flipped(Decoupled(new FlitDnDAT)))
  val lane = Option.when(paired)(new L2UpTXDATLane)

  def connect(tshr: L2TSHR): Unit = {
    beat.foreach(_ <> tshr.io.UpTXDAT)
    lane.foreach { input =>
      input.valid   := tshr.io.UpTXDAT.valid
      input.header  := tshr.io.UpTXDAT.bits
      input.lower   := tshr.io.UpTXDAT_lower.get
      input.upper   := tshr.io.UpTXDAT_upper.get
      input.prepare := tshr.io.UpTXDAT_prepare.get
      input.pair    := tshr.io.UpTXDAT_pair.get
      input.launch  := tshr.io.UpTXDAT_launch.get
      input.direct  := tshr.io.UpTXDAT_direct.get
      input.refill  := tshr.io.UpTXDAT_refill.get
      tshr.io.UpTXDAT_refill_book.get := input.refillBook
      tshr.io.UpTXDAT.ready := input.ready
    }
  }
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

// Each local scheduler can offer three candidates, send one beat and book
// at most one future line per cycle. Exchange uses separate schedulers for
// DCache and Type-4 traffic. A booking retains the TSHR, not a copy of its data.
class L2UpTXDATLocal(numTSHRs: Int, precise: Boolean)(implicit p: Parameters) extends Module {
  val io = IO(new Bundle {
    val allocationOrder = Input(L2TSHRAge.matrix(numTSHRs))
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
  val ordinary_owner_oh = RegInit(0.U(numTSHRs.W))
  // Charge service at nomination. A held offer keeps its owner while
  // other candidates age, even if the global scheduler is backpressured.
  val ordinary_select_oh = L2TSHRAge.oldestWaiting(ordinary_candidates, !ordinary_owner_oh.orR)
  val ordinary_fire = io.UpTXDAT.fire && !beat_upper_owner_oh.orR && !reservation_s3_oh.orR

  when (io.schedule.bookOrdinary || ordinary_fire) {
    ordinary_owner_oh := 0.U
  }.elsewhen (!ordinary_owner_oh.orR) {
    ordinary_owner_oh := ordinary_select_oh
  }

  // -- Direct DS hits -------------------------------------------------
  // Both DS banks can launch together. Pick one eligible owner per
  // destination; losing lines remain direct candidates until booked.
  val direct_eligible = VecInit(io.tshr.map(_.direct)).asUInt
  val ds_launch = VecInit(io.tshr.map(_.launch)).asUInt
  val direct_candidates = direct_eligible & ~reservation_busy & ~beat_upper_owner_oh
  val direct_has_backlog = RegNext(direct_candidates.orR, false.B)
  val direct_launch = ds_launch & direct_candidates
  val direct_launch_oh = if (p(L2ParamsKey).enableDualBank) {
    L2TSHRAge.oldest(direct_launch, io.allocationOrder)
  } else direct_launch
  val direct_bypass = !direct_has_backlog && direct_launch.orR
  val direct_pending_oh = RegInit(0.U(numTSHRs.W))
  val direct_select_oh = L2TSHRAge.oldest(direct_candidates, io.allocationOrder)
  val direct_owner_oh = Mux(direct_pending_oh.orR, direct_pending_oh, direct_launch_oh)

  when (io.schedule.bookDirect) {
    direct_pending_oh := 0.U
  }.elsewhen (!direct_pending_oh.orR) {
    direct_pending_oh := Mux(direct_bypass, direct_launch_oh, direct_select_oh)
  }

  // -- Competition between ordinary and direct lines ------------------
  // Count time eligible, including time behind an earlier nominee. A
  // withdrawn or served line must not donate its wait to the next line.
  private def waitAge(candidates: UInt, owner: UInt, served: UInt): UInt = {
    val cycles = RegInit(VecInit(Seq.fill(numTSHRs)(0.U(7.W))))
    for (i <- 0 until numTSHRs) {
      when (!candidates(i) || served(i)) {
        cycles(i) := 0.U
      }.elsewhen (!cycles(i).andR) {
        cycles(i) := cycles(i) + 1.U
      }
    }
    Mux1H(owner, cycles)
  }

  if (precise) {
    // Only two decisions cross the slice boundary. Counts and ages refer
    // to the same preceding cycle. A launch bypass has no prior backlog,
    // hence age zero; keep the DS launch out of the score comparison.
    val ordinary_age = waitAge(ordinary_candidates, ordinary_owner_oh,
      Mux(ordinary_fire || io.schedule.bookOrdinary, ordinary_owner_oh, 0.U))
    val direct_age = waitAge(direct_candidates, direct_pending_oh,
      Mux(io.schedule.bookDirect, direct_owner_oh, 0.U))
    // Capture at most eight lanes per counter on the late S4 path.
    // Sum the partial counts in parallel with the nominee's age mux.
    // Both refer to exactly the same candidates as the prior cycle.
    def registeredLoad(candidates: UInt): UInt = {
      val groups = candidates.asBools.grouped(8).toSeq
      val counts = groups.map(group => RegNext(PopCount(group), 0.U))
      val total = VecInit(counts.map(_.pad(4))).reduceTree(_ +& _)
      total(log2Ceil(numTSHRs + 1) - 1, 0)
    }
    val ordinary_load = registeredLoad(ordinary_candidates)
    val direct_load = registeredLoad(direct_candidates)
    io.schedule.preferOrdinary := (ordinary_age +& ordinary_load) >= (direct_age +& direct_load)
    io.schedule.directPressure := direct_load >= 8.U
  } else {
    io.schedule.preferOrdinary := false.B
    io.schedule.directPressure := false.B
  }

  // -- Slice nominations and global booking feedback ------------------
  private def offer(dest: ValidIO[L2DataOffer], selected: UInt, valid: Bool): Unit = {
    dest.valid := valid
    dest.bits.target := Mux1H(selected, io.tshr.map(_.header.TgtID))
    dest.bits.txnId := Mux1H(selected, io.tshr.map(_.header.TxnID))
  }
  offer(io.schedule.ordinary, ordinary_owner_oh, ordinary_owner_oh.orR)
  offer(io.schedule.direct, direct_owner_oh, direct_pending_oh.orR || direct_bypass)

  // One registered downstream flit can finish at most one demand. Its
  // original L1 ID comes from the saved REQ, never from the downstream ID.
  val refill_oh = VecInit(io.tshr.map(_.refill)).asUInt
  io.schedule.refill.valid := refill_oh.orR
  io.schedule.refill.bits.txnId := Mux1H(refill_oh, io.tshr.map(_.header.TxnID))
  // A single downstream flit can nominate only one TSHR. Apply the slot
  // permit locally in parallel with global selection, without an RX round trip.
  val refill_booked = Mux(io.schedule.allowRefill, refill_oh, 0.U)
  io.tshr.zipWithIndex.foreach { case (lane, i) => lane.refillBook := refill_booked(i) }
  assert(PopCount(refill_oh) <= 1.U)
  assert(!(refill_booked.orR && (io.schedule.bookOrdinary || io.schedule.bookDirect)))
  assert((refill_booked & (reservation_busy | ordinary_owner_oh | beat_upper_owner_oh)) === 0.U)
  reservation_s1_oh := Mux(io.schedule.bookDirect, direct_owner_oh,
                        Mux(io.schedule.bookOrdinary, ordinary_owner_oh, 0.U)) | refill_booked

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
  assert(PopCount(ds_launch) <= (if (p(L2ParamsKey).enableDualBank) 2.U else 1.U))
  assert(PopCount(direct_launch_oh) <= 1.U)
  assert(direct_launch_oh.orR === direct_launch.orR)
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

  // Exchange has one port per scheduler, so use the DCache NID, not the local port index.
  private val perfEnabled = p.lift(PerfCounterOptionsKey).exists(_.enablePerfPrint)
  private def count(nid: Int, name: String, event: Bool): Unit =
    XSPerfAccumulate(s"UpTXDAT_dcache_${nid}_$name", event)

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

  // Only a dedicated, always-ready DCache domain can book a refill.
  // Direct and ordinary arbitration, retry and fairness keep priority.
  val refill_booking_oh = WireDefault(emptyOwners)
  val refill_available = WireDefault(false.B)
  if (precise && numPorts == 1 && numHintPorts == 1) {
    val offers = VecInit(io.schedule.map(_.refill.valid)).asUInt
    // Let a direct-hit burst drain before inserting new refill reservations.
    // Cover the entire H..D1 window, independently per DCache channel.
    // Pure miss streams keep competing for spare slots even with many
    // outstanding half-lines: their losers benefit from ordinary bookings.
    val direct = io.schedule.map(_.direct.valid).reduce(_ || _)
    val recent_direct = RegInit(0.U(4.W))
    recent_direct := Cat(recent_direct(2, 0), direct)
    refill_available := !port_reservation_s1_oh(0).orR && !port_booking_oh(0).orR && !recent_direct.orR
    refill_booking_oh(0) := Mux(refill_available, offers, 0.U)
    assert(PopCount(offers) <= 1.U)

    // Each refill offers once. Attribute a lost slot to the first blocker;
    // the direct guard only costs a slot that would otherwise be free.
    // A rejected refill may still be hinted later as an ordinary booking.
    if (perfEnabled) {
      val nid = portNIDs.head
      val offered = offers.orR
      val adjacent = port_reservation_s1_oh(0).orR
      val booked = port_booking_oh(0).orR
      count(nid, "refill_offers", offered)
      count(nid, "refill_blocked_adjacent", offered && adjacent)
      count(nid, "refill_blocked_booking", offered && !adjacent && booked)
      count(nid, "refill_blocked_guard", offered && !adjacent && !booked && recent_direct.orR)
    }
  }
  for (j <- 0 until numPorts) {
    port_reservation_s1_oh(j) := port_booking_oh(j) | refill_booking_oh(j)
  }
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
  // compete for H+3. Break a tie in favor of the urgent ordinary pair.
  // Under competition, cap streaks at four direct or two ordinary
  // bookings. A lost arbitration retries the same class.
  if (precise) {
    val slice_wait_count = RegInit(VecInit(Seq.fill(numSlices)(0.U(4.W))))
    val slice_direct_streak = RegInit(VecInit(Seq.fill(numSlices)(0.U(3.W))))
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
      val allow_ordinary = !slice_ordinary_streak(s)(1) && (link.preferOrdinary || slice_direct_streak(s)(2))
      slice_use_ordinary(s) := Mux(slice_retry(s), slice_retry_ordinary(s),
        urgent && (allow_ordinary || !link.direct.valid))
      slice_retry(s) := (slice_use_ordinary(s) || link.direct.valid) && !slice_booked(s)
      slice_retry_ordinary(s) := slice_use_ordinary(s)

      val immediate = io.slice(s).ready && !io.slice(s).bits.DataID.orR && !slice_busy_s3(s)
      when (immediate || link.bookOrdinary || !link.ordinary.valid) {
        slice_wait_count(s) := 0.U
        slice_direct_streak(s) := 0.U
      }.otherwise {
        when (!slice_wait_count(s)(3)) { slice_wait_count(s) := slice_wait_count(s) + 1.U }
        when (link.bookDirect && !slice_direct_streak(s)(2)) {
          slice_direct_streak(s) := slice_direct_streak(s) + 1.U
        }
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
    link.allowRefill := refill_available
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

  // Select the original L1 ID in parallel with booking arbitration. A slice
  // can nominate both classes while sending a different TSHR's beat today.
  val slice_booking_txn = io.schedule.zipWithIndex.map { case (link, s) =>
    Mux(slice_use_ordinary(s), link.ordinary.bits.txnId, link.direct.bits.txnId)
  }

  io.port.zipWithIndex.foreach { case (port, j) =>
    val nid = portNIDs(j)
    val booking_candidates = VecInit(io.schedule.zipWithIndex.map { case (link, s) =>
      !slice_busy_s1(s) && Mux(slice_use_ordinary(s), matches(nid, link.ordinary), matches(nid, link.direct))
    }).asUInt
    val book = booking_candidates.orR && !port_reservation_s1_oh(j).orR
    val booking_rr_oh = L2UpTXDAT.select(booking_candidates, port_booking_rr_mask(j))
    val booking_select_oh = if (precise && numSlices == 2 && numPorts == 1) {
      // Two homes share one DCache. A uniquely congested home can take
      // two extra bookings before the other home gets its normal turn.
      val pressure = VecInit(io.schedule.map(_.directPressure)).asUInt
      val extra = RegInit(0.U(2.W))
      val override_rr = booking_candidates.andR && pressure.xorR && !(pressure & booking_rr_oh).orR && extra < 2.U
      when (book) { extra := Mux(override_rr, extra + 1.U, 0.U) }
      Mux(override_rr, pressure, booking_rr_oh)
    } else booking_rr_oh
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

    // Direct, ordinary and refill bookings guarantee D0 at H+3 and D1 at H+4.
    // Immediate ordinary pairs have no advance notice and never wait for a hint.
    if (j < numHintPorts) {
      val hint = io.l1Hint(j)
      hint.valid := precise.B && (book || refill_booking_oh(j).orR)
      hint.bits.txnId := Mux1H(port_booking_oh(j), slice_booking_txn) |
        Mux1H(refill_booking_oh(j), io.schedule.map(_.refill.bits.txnId))
      val hint_due = ShiftRegister(hint.valid, 3, false.B, true.B)
      val hint_txn = ShiftRegister(hint.bits.txnId, 3)
      assert(hint_due === due.orR)
      when (hint_due) { assert(first && port.bits.TxnID === hint_txn) }
      when (RegNext(hint_due, false.B)) { assert(port.fire && upper.orR) }

      if (perfEnabled) {
        // Measure coverage on accepted D0s, including hints issued before
        // the measurement window. D1 and stalled beats never count again.
        count(nid, "lines", first)
        count(nid, "hinted_lines", first && hint_due)
        count(nid, "unhinted_lines", first && !hint_due)

        // Classify the winning booking at H, independently of today's beat.
        val ordinary = (port_booking_oh(j) & slice_use_ordinary.asUInt).orR
        count(nid, "hints", hint.valid)
        count(nid, "hints_direct", hint.valid && book && !ordinary)
        count(nid, "hints_ordinary", hint.valid && ordinary)
        count(nid, "hints_refill", hint.valid && refill_booking_oh(j).orR)
      }
    }
  }
}

// -- Local return paths ------------------------------------------------------
// Keep all wide payload selection inside the slice. Each scheduler holds the
// identity of its TSHR until both beats have been accepted.
class L2SliceReturnFabric(layout: L2UpstreamLayout, sliceIdx: Int, numTSHRs: Int)
                         (implicit p: Parameters) extends Module {
  val io = IO(new Bundle {
    val allocationOrder = Input(L2TSHRAge.matrix(numTSHRs))
    val tshr = Vec(numTSHRs, new L2TSHRReturnPort(layout.paired))
    val out = new L2SliceReturnPort(layout)
  })

  val primaryNIDs = if (layout.affinity) Seq(layout.snoopNID(sliceIdx)) else layout.portNIDs
  println(s"L2SliceReturnFabric S$sliceIdx ${layout.returnMode} $numTSHRs TSHRs -> " +
    s"primary[${primaryNIDs.mkString(",")}]" +
    (if (layout.separateType4) s" + type4[${layout.type4NIDs.mkString(",")}]" else ""))

  if (!layout.paired) {
    // Legacy mode arbitrates each beat, without a schedule or reservations.
    fastArb(io.tshr.map(_.beat.get), io.out.primary.data, Some("TSHRsToUpTXDAT"))
  } else if (!layout.affinity) {
    val sharedScheduler = Module(new L2UpTXDATLocal(numTSHRs, layout.enableL1Hint))
    sharedScheduler.io.allocationOrder := io.allocationOrder
    sharedScheduler.io.tshr.zip(io.tshr).foreach { case (input, port) => input <> port.lane.get }
    io.out.primary.data <> sharedScheduler.io.UpTXDAT
    io.out.primary.schedule.get <> sharedScheduler.io.schedule
  } else {
    // -- Independent local schedulers -----------------------------------
    val dcScheduler = Module(new L2UpTXDATLocal(numTSHRs, layout.enableL1Hint))
    dcScheduler.io.allocationOrder := io.allocationOrder
    io.out.primary.data <> dcScheduler.io.UpTXDAT
    io.out.primary.schedule.get <> dcScheduler.io.schedule

    val type4Scheduler = Option.when(layout.separateType4)(Module(new L2UpTXDATLocal(numTSHRs, precise = false)))
    type4Scheduler.foreach { scheduler =>
      // The Type-4 lane never nominates a direct hit.
      scheduler.io.allocationOrder := 0.U
      io.out.type4.get.data <> scheduler.io.UpTXDAT
      io.out.type4.get.schedule.get <> scheduler.io.schedule
    }

    // -- TSHR destination and beat acceptance ---------------------------
    // Decode TgtID on the nomination path so the wide payload can feed both
    // selectors directly. Only DCache can nominate a direct DS hit for a hint.
    val dcNID = layout.dcNIDs(layout.dcChannel(sliceIdx))
    io.tshr.zipWithIndex.foreach { case (port, i) =>
      val lane = port.lane.get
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
      dc.refill  := toDC && lane.refill
      lane.refillBook := dc.refillBook

      type4.foreach { input =>
        input.prepare := toType4 && lane.prepare
        input.direct  := false.B
        input.launch  := false.B
        input.refill  := false.B
      }

      // A single TSHR can advance on only one return path per cycle.
      val type4Ready = type4.map(_.ready).getOrElse(false.B)
      lane.ready := dc.ready || type4Ready
      assert(!(dc.ready && type4Ready))
      when (lane.prepare || lane.direct) { assert(toDC ^ toType4) }
    }
  }
}

// -- Global return paths -----------------------------------------------------
// Each scheduler sees only the slice links that can reach its destinations.
// Keep the port table order for the shared and legacy arbitration modes.
class L2ReturnFabric(layout: L2UpstreamLayout)(implicit p: Parameters) extends Module {
  val io = IO(new Bundle {
    val slice = Flipped(Vec(layout.slices.size, new L2SliceReturnPort(layout)))
    val dcPort = Vec(layout.dcNIDs.size, Decoupled(new FlitDnDAT))
    val type4Port = Vec(layout.type4NIDs.size, Decoupled(new FlitDnDAT))
    val l1Hint = Vec(layout.dcNIDs.size, Valid(new L2L1Hint))
  })

  private val ports = io.dcPort.toSeq ++ io.type4Port.toSeq
  println(s"L2ReturnFabric mode=${layout.returnMode} hints=${layout.enableL1Hint}")
  if (!layout.affinity) {
    println(s"  shared ${layout.sliceNames(layout.slices)} -> NIDs [${layout.portNIDs.mkString(",")}]")
  }

  if (!layout.paired) {
    // Legacy: a per-port arbiter acknowledges only the winning slice.
    io.l1Hint := 0.U.asTypeOf(io.l1Hint)
    val data = io.slice.map(_.primary.data)
    val candidates = ports.zipWithIndex.map { case (port, j) =>
      val inputs = data.map { source =>
        val input = Wire(Decoupled(new FlitDnDAT))
        input.bits := source.bits
        input.valid := source.valid && source.bits.TgtID === layout.portNIDs(j).U
        input
      }
      fastArb(inputs, port, Some(s"DnDAT_$j"))
      inputs
    }
    data.zipWithIndex.foreach { case (source, i) =>
      source.ready := candidates.map(_(i).fire).reduce(_ || _)
      assert(!source.valid || layout.portNIDs.map(n => source.bits.TgtID === n.U).reduce(_ || _),
        "UpTXDAT targets an unknown upstream port")
    }
  } else if (!layout.affinity) {
    // Shared: one beat per slice, with Type-1 destinations first for hints.
    val sharedScheduler = Module(new L2UpTXDATGlobal(
      layout.slices.size, layout.portNIDs, layout.dcNIDs.size, layout.enableL1Hint))
    io.slice.zipWithIndex.foreach { case (link, i) =>
      sharedScheduler.io.slice(i) <> link.primary.data
      sharedScheduler.io.schedule(i) <> link.primary.schedule.get
    }
    ports.zip(sharedScheduler.io.port).foreach { case (port, data) => port <> data }
    io.l1Hint := sharedScheduler.io.l1Hint
  } else {
    // Exchange: each DCache has its own reservations, feedback and hints.
    val dcScheduler = layout.dcNIDs.zipWithIndex.map { case (nid, ch) =>
      Module(new L2UpTXDATGlobal(layout.homeSlices(ch).size, Seq(nid), 1, layout.enableL1Hint))
    }
    dcScheduler.zipWithIndex.foreach { case (scheduler, ch) =>
      val homes = layout.homeSlices(ch)
      println(s"  dcScheduler_$ch ${layout.sliceNames(homes)} -> T1[$ch] nid=${layout.dcNIDs(ch)}")
      homes.zipWithIndex.foreach { case (slice, i) =>
        scheduler.io.slice(i) <> io.slice(slice).primary.data
        scheduler.io.schedule(i) <> io.slice(slice).primary.schedule.get
      }
      io.dcPort(ch) <> scheduler.io.port(0)
      io.l1Hint(ch) := scheduler.io.l1Hint(0)
    }

    // ICache and PTW share all slices, with no hints or DCache backpressure.
    if (layout.separateType4) {
      println(s"  type4Scheduler ${layout.sliceNames(layout.slices)} -> Type4 [${layout.type4NIDs.mkString(",")}]")
      val type4Scheduler = Module(new L2UpTXDATGlobal(layout.slices.size, layout.type4NIDs, 0, precise = false))
      io.slice.zipWithIndex.foreach { case (link, i) =>
        type4Scheduler.io.slice(i) <> link.type4.get.data
        type4Scheduler.io.schedule(i) <> link.type4.get.schedule.get
      }
      io.type4Port <> type4Scheduler.io.port
    }
  }
}
