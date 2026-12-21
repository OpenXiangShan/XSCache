package oceanus.l2

import chisel3._
import chisel3.util._
import oceanus.compactchi.FlitDnDAT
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

object L2UpTXDAT {
  // One-hot round robin. The caller advances only on a successful choice.
  private def choose(req: UInt, advance: Bool, hold: Boolean = false): UInt = {
    val mask = RegInit(0.U(req.getWidth.W))
    val above = req & mask
    val selected = PriorityEncoderOH(Mux(above.orR, above, req))
    val winner = if (hold) {
      val held = RegInit(0.U(req.getWidth.W))
      val owner = Mux(held.orR, held, selected)
      held := Mux(advance, 0.U, owner)
      assert((owner & ~req) === 0.U)
      owner
    } else selected
    when (advance) {
      mask := VecInit((0 until req.getWidth).map(i => if (i == 0) false.B else winner(i-1, 0).orR)).asUInt
    }
    winner
  }

  def local(tshrs: Seq[L2TSHR], out: DecoupledIO[FlitDnDAT], link: L2DataSchedule)
           (implicit p: Parameters): Unit = {
    val lanes = tshrs.map(_.io.UpTXDAT)
    val n = lanes.size
    val tail = RegInit(0.U(n.W))
    val booked = RegInit(VecInit(Seq.fill(3)(0.U(n.W))))
    val reserved = booked.reduce(_ | _)
    val direct = VecInit(tshrs.map(_.io.UpTXDAT_direct.get)).asUInt
    val pairs = VecInit(tshrs.map(_.io.UpTXDAT_pair.get)).asUInt
    val first = out.fire && !tail.orR
    val ordinaryTaken = link.bookOrdinary || (first && !booked(2).orR)
    // Select ordinary lines while the final half is being scheduled. The
    // winner becomes visible in exactly the same cycle as its first beat.
    val prepare = VecInit(tshrs.map(_.io.UpTXDAT_prepare.get)).asUInt
    val launch = VecInit(tshrs.map(_.io.UpTXDAT_launch.get)).asUInt
    val normalOH = RegInit(0.U(n.W))
    val queuedOH = RegInit(0.U(n.W))
    val nextNormal = choose(prepare & ~reserved, !normalOH.orR && (prepare & ~reserved).orR)
    when (ordinaryTaken) { normalOH := 0.U }
      .elsewhen (!normalOH.orR) { normalOH := nextNormal }

    // Only one DS read launches per slice. It bypasses the queued selector
    // without a priority tree. If not booked, capture a persistent nominee.
    val pending = direct & ~reserved & ~tail
    val backlog = RegNext(pending.orR, false.B)
    val fast = !backlog && (direct & launch).orR
    val nextDirect = choose(pending, !queuedOH.orR && pending.orR && !fast)
    val directOH = Mux(queuedOH.orR, queuedOH, launch)
    when (link.bookDirect) { queuedOH := 0.U }
      .elsewhen (!queuedOH.orR) { queuedOH := Mux(fast, launch, nextDirect) }

    def offer(dest: ValidIO[L2DataOffer], selected: UInt, valid: Bool): Unit = {
      dest.valid := valid
      dest.bits.target := Mux1H(selected, lanes.map(_.bits.TgtID))
      dest.bits.txnId := Mux1H(selected, lanes.map(_.bits.TxnID))
    }
    offer(link.ordinary, normalOH, normalOH.orR)
    offer(link.direct, directOH, queuedOH.orR || fast)
    assert((normalOH & ~pairs) === 0.U)
    assert((queuedOH & ~pending) === 0.U)
    assert(PopCount(launch) <= 1.U)

    // Bookings at H are due at H+3. The same selected TSHR drives H+4.
    booked(0) := Mux(link.bookDirect, directOH, Mux(link.bookOrdinary, normalOH, 0.U))
    booked(1) := booked(0)
    booked(2) := booked(1)
    val owner = Mux(tail.orR, tail, Mux(booked(2).orR, booked(2), normalOH))
    out.valid := owner.orR
    out.bits := Mux1H(owner, lanes.map(_.bits))
    // Register phase flags alongside the held owner and reservation. A
    // complete pair consumes the same slot on the following cycle.
    val upperValid = RegInit(false.B)
    when (out.fire) { upperValid := !upperValid }
    val dueValid = RegNext(booked(1).orR, false.B)
    assert(upperValid === tail.orR && dueValid === booked(2).orR)
    val upperSel = tail
    val lowerSel = booked(2) | Mux(upperValid || dueValid, 0.U, normalOH)
    when (out.valid) { assert(PopCount(Cat(upperSel,lowerSel)) === 1.U) }

    out.bits.Data := Mux1H(lowerSel, tshrs.map(_.io.UpTXDAT_lower.get)) | Mux1H(upperSel, tshrs.map(_.io.UpTXDAT_upper.get))

    lanes.zipWithIndex.foreach { case (lane, i) => lane.ready := owner(i) && out.ready }
    when (out.fire) { tail := Mux(tail.orR, 0.U, owner) }
    assert(!(link.bookDirect && link.bookOrdinary))
    assert(!booked(2).orR || (!tail.orR && out.fire && (pairs & booked(2)).orR))
    when (out.valid) {
      assert(PopCount(owner) === 1.U && Mux1H(owner, lanes.map(_.valid)))
      assert(out.bits.DataID === tail.orR.asUInt)
    }
  }

  def global(slices: Seq[L2TSHRCtrl], ports: Seq[(DecoupledIO[FlitDnDAT], Int)],
             hints: Seq[ValidIO[L2L1Hint]], precise: Boolean): Unit = {
    val n = slices.size
    val links = slices.map(_.io.UpTXDAT_schedule.get)
    val inputs = slices.map(_.io.UpTXDAT)
    val booking = Wire(Vec(ports.size, UInt(n.W)))
    val sending = Wire(Vec(ports.size, UInt(n.W)))
    val accept = Wire(Vec(ports.size, UInt(n.W)))
    val reserved = RegInit(VecInit(Seq.fill(3)(VecInit(Seq.fill(ports.size)(0.U(n.W))))))
    val tail = RegInit(VecInit(Seq.fill(ports.size)(0.U(n.W))))
    val busy = reserved.map(_.reduce(_ | _))
    val occupied = tail.reduce(_ | _) | busy(1) | busy(2)
    val booked = booking.reduce(_ | _)
    val useOrdinary = Wire(Vec(n, Bool()))
    reserved(0) := booking
    reserved(1) := reserved(0)
    reserved(2) := reserved(1)

    def matches(port: Int, offer: ValidIO[L2DataOffer]): Bool =
      offer.valid && offer.bits.target === port.U

    links.zipWithIndex.foreach { case (link, s) =>
      val ordinary = link.ordinary
      val direct = link.direct
      val done = accept.map(_(s)).reduce(_ || _)
      inputs(s).ready := done
      link.bookDirect := booked(s) && !useOrdinary(s)
      link.bookOrdinary := booked(s) && useOrdinary(s)
      assert(!ordinary.valid || ports.map(p => matches(p._2, ordinary)).reduce(_ || _))
      assert(!direct.valid || ports.take(hints.size).map(p => matches(p._2, direct)).reduce(_ || _))
      assert(PopCount(sending.map(_(s))) <= 1.U)
      assert(PopCount(booking.map(_(s))) <= 1.U)

      if (precise) {
        // A pair starting next cycle already precludes ordinary service until
        // H+3. Let the waiting line compete now for that slot. Bound repeated
        // bypass by either class and keep the nomination stable until booked.
        val nextBusy = busy(1)(s) || ports.indices.map { j =>
          matches(ports(j)._2, ordinary) && reserved(1)(j).orR
        }.reduce(_ || _)
        val unavailable = occupied(s) || ports.indices.map { j =>
          matches(ports(j)._2, ordinary) && (tail(j).orR || reserved(1)(j).orR || reserved(2)(j).orR)
        }.reduce(_ || _)
        val waitCount = RegInit(0.U(4.W))
        val streak = RegInit(0.U(2.W))
        val retry = RegInit(false.B)
        val retriedOrdinary = Reg(Bool())
        val immediate = done && !inputs(s).bits.DataID.orR && !busy(2)(s)
        val urgent = ordinary.valid && (nextBusy || (waitCount(3) && unavailable))
        useOrdinary(s) := Mux(retry, retriedOrdinary, urgent && (!streak(1) || !direct.valid))
        retry := (useOrdinary(s) || direct.valid) && !booked(s)
        retriedOrdinary := useOrdinary(s)
        when (immediate || link.bookOrdinary || !ordinary.valid) { waitCount := 0.U }
          .elsewhen (!waitCount(3)) { waitCount := waitCount + 1.U }
        when (link.bookDirect || !direct.valid) { streak := 0.U }
          .elsewhen (link.bookOrdinary && !streak(1)) { streak := streak + 1.U }
      } else {
        useOrdinary(s) := false.B
      }
    }

    ports.zipWithIndex.foreach { case ((port, nid), j) =>
      // Adjacent bookings would overlap. A booking two cycles ago is safe
      // for H+3, but its two data slots exclude an ordinary start at H.
      val future = VecInit(links.zipWithIndex.map { case (link, s) =>
        !busy(0)(s) && Mux(useOrdinary(s), matches(nid, link.ordinary), matches(nid, link.direct))
      }).asUInt
      val book = future.orR && !reserved(0)(j).orR
      booking(j) := Mux(book, choose(future, book), 0.U)
      val now = VecInit(links.zipWithIndex.map { case (link, s) =>
        !occupied(s) && !useOrdinary(s) && matches(nid, link.ordinary)
      }).asUInt
      val free = !tail(j).orR && !reserved(1)(j).orR && !reserved(2)(j).orR
      val ordinary = choose(Mux(free, now, 0.U), free && port.fire, hold = !precise)
      val winner = Mux(tail(j).orR, tail(j), Mux(reserved(2)(j).orR, reserved(2)(j), ordinary))
      sending(j) := winner
      port.valid := winner.orR
      port.bits := Mux1H(winner, inputs.map(_.bits))
      if (precise) {
        // At H-1 a previously accepted first beat owns H; otherwise a
        // reservation in stage 1 is due at H. Ordinary ownership is still
        // selected in H for immediate service. No extra cycle or data flop.
        val fixedRoute = RegNext(Mux(port.fire && !tail(j).orR, winner, reserved(1)(j)), 0.U(n.W))
        val payloadRoute = fixedRoute | ordinary
        assert(payloadRoute === winner)
        port.bits.Data := Mux1H(payloadRoute, inputs.map(_.bits.Data))
      }

      accept(j) := Mux(port.ready, winner, 0.U)
      when (port.fire) { tail(j) := Mux(tail(j).orR, 0.U, winner) }
      when (port.valid) {
        assert(port.bits.TgtID === nid.U && port.bits.DataID === tail(j).orR.asUInt)
        assert(Mux1H(winner, inputs.map(_.valid)))
        if (precise) assert(port.ready, "Precise L1 hints require continuously accepting return ports")
      }
      val first = port.fire && !tail(j).orR
      val id = Cat(port.bits.TxnID, port.bits.SrcID, port.bits.DBID)
      val firstId = RegEnable(id, first)
      when (tail(j).orR) { assert(port.valid && id === firstId) }
      if (j < hints.size) {
        val hint = hints(j)
        hint.valid := (booking(j) & ~useOrdinary.asUInt).orR
        hint.bits.txnId := Mux1H(booking(j), links.map(_.direct.bits.txnId))
        val due = ShiftRegister(hint.valid, 3, false.B, true.B)
        val txn = ShiftRegister(hint.bits.txnId, 3)
        when (due) { assert(first && port.bits.TxnID === txn) }
        when (RegNext(due, false.B)) { assert(port.fire && tail(j).orR) }
      }
    }
  }
}
