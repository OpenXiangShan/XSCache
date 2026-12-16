// Intent (audit-fix-1): share the production pre-arbitration filtering with a
// directed harness covering simultaneous disabled/enabled TSHRs and slices.
package oceanus.l2

import chisel3._
import chisel3.util._
import utility.{FastArbiter, XSPerfAccumulate, XSPerfReference}
import org.chipsalliance.cde.config.Parameters

object L2PrefetchTrainSelect {
  def enabled(in: ValidIO[L2PrefetchTrain]): Bool =
    in.valid && in.bits.trainEnable.getOrElse(true.B)
  def local(in: Seq[ValidIO[L2PrefetchTrain]]): ValidIO[L2PrefetchTrain] = {
    val out = Wire(Valid(chiselTypeOf(in.head.bits)))
    val candidates = in.map(enabled)
    out.valid := candidates.reduce(_ || _)
    out.bits := PriorityMux(candidates.zip(in.map(_.bits)))
    out
  }
}

class L2PrefetchTrainArb(inputs: Int, sideband: Boolean, buffered: Boolean = false)(implicit p: Parameters) extends Module {
  val io = IO(new Bundle {
    val in = Flipped(Vec(inputs, Valid(new L2PrefetchTrain(sideband))))
    val out = Decoupled(new L2PrefetchTrain(sideband))
    val admitted = Output(Vec(inputs, Valid(new L2PrefetchTrain(sideband))))
    val pending = Output(Vec(inputs, Valid(new L2PrefetchTrain(sideband))))
  })
  io.admitted := 0.U.asTypeOf(io.admitted)
  io.pending := 0.U.asTypeOf(io.pending)
  val arb = Module(new FastArbiter(new L2PrefetchTrain(sideband), inputs))
  // One entry per slice before arbitration, matching coupledL2 MainPipe.
  // Pipeline(s.train) in coupledL2 uses pipe=true and flow=false: a
  // serviced entry can be replaced on the same edge without a throughput bubble.
  val queues = if (buffered) Seq.fill(inputs)(Module(new Queue(new L2PrefetchTrain(sideband), 1, pipe=true, flow=false))) else Nil
  // Four-slice experiment: prefer a simultaneous refill unless it would
  // prevent an older entry from firing within five successful services.
  // Empty slots and same-edge replacements start at age zero. A stall
  // changes neither the age of a retained entry nor the tie-break state.
  val selection = if (buffered && inputs == 4 && sideband) {
    val age = RegInit(VecInit(Seq.fill(4)(0.U(3.W))))
    val pending = VecInit(queues.map(_.io.deq.valid)).asUInt
    val incoming = VecInit(io.in.map(L2PrefetchTrainSelect.enabled)).asUInt
    // j entries with at most j turns left must take the next j turns.
    // The tight groups are nested, so use the smallest such group.
    val groups = (1 to 4).map { j =>
      val group = VecInit(age.map(_ >= (5-j).U)).asUInt & pending
      (PopCount(group) >= j.U) -> group
    }
    val allowed = PriorityMux(groups :+ (true.B -> pending))
    // If every contender has already waited, serve the oldest first. With a
    // fresh contender, rotate across eligible conflicts. Without conflicts,
    // choose the oldest eligible entry, breaking equal ages cyclically after the last actual grant.
    val eligible = allowed & incoming
    val pool = Mux(eligible.orR, eligible, allowed)
    val oldest = VecInit((0 until 4).map { i =>
      pool(i) && !(0 until 4).map(j => pool(j) && age(j) > age(i)).reduce(_ || _)
    }).asUInt
    val fresh = VecInit(age.map(_ === 0.U)).asUInt
    val contested = Mux((eligible & fresh).orR, eligible, oldest & incoming)
    val pick = WireDefault(contested)
    // Each exact tie set has its own cyclic order. Singleton turns,
    // normal service and stalls cannot disturb another set's grant history.
    for (m <- 1 until 16 if Integer.bitCount(m) > 1) {
      val ring = (0 until 4).filter(i => (m & (1<<i)) != 0)
      val next = RegInit((1 << ring.head).U(4.W))
      when (contested === m.U && (pending & incoming) =/= incoming) {
        pick := next
        when (arb.io.out.fire) {
          next := Mux1H(ring.zip(ring.tail :+ ring.head).map { case (i,j) => next(i) -> (1 << j).U(4.W) })
        }
      }
    }
    // Keep score for complete collisions. A partial refill has a different
    // set of full slots and must not consume a complete collision's turn.
    for (m <- 1 until 16 if Integer.bitCount(m) > 1) {
      val lanes = (0 until 4).filter(i => (m & (1<<i)) != 0)
      val score = RegInit(VecInit(Seq.fill(4)(0.U(2.W))))
      val start = RegInit(0.U(2.W))
      val least = VecInit((0 until 4).map { i =>
        contested(i) && !lanes.map(j => contested(j) && score(j) < score(i)).reduce(_ || _)
      }).asUInt
      val suffix = least & ("b1111".U(4.W) << start)(3,0)
      val grant = PriorityEncoderOH(Mux(suffix.orR, suffix, least))
      when (incoming === m.U && (pending & incoming) === m.U && contested.orR) {
        pick := grant
        when (arb.io.out.fire) {
          val inc = lanes.map(i => Mux(grant(i) && score(i) =/= 3.U, score(i) + 1.U, score(i)))
          val common = inc.map(_.orR).reduce(_ && _)
          lanes.zip(inc).foreach { case (i,n) => score(i) := n - common.asUInt }
          when (pending === incoming || PopCount(least) > 1.U) { start := OHToUInt(grant) +% 1.U }
        }
      }
    }
    val normalStart = RegInit(0.U(2.W))
    when (arb.io.out.fire) { normalStart := arb.io.chosen +% 1.U }
    val normalSuffix = oldest & ("b1111".U(4.W) << normalStart)(3,0)
    val normalPick = PriorityEncoderOH(Mux(normalSuffix.orR, normalSuffix, oldest))
    val grantMask = Mux(contested.orR, pick, normalPick)
    when (arb.io.out.fire) {
      for (i <- 0 until 4) {
        age(i) := Mux(pending(i) && !queues(i).io.deq.fire, age(i) + 1.U, 0.U)
      }
    }
    Some(grantMask)
  } else None
  arb.io.in.zip(io.in).zipWithIndex.foreach { case ((sink, source), i) =>
    if (buffered) {
      queues(i).io.enq.valid := L2PrefetchTrainSelect.enabled(source)
      queues(i).io.enq.bits := source.bits
      selection match {
        case Some(mask) =>
          sink.valid := queues(i).io.deq.valid && mask(i)
          sink.bits := queues(i).io.deq.bits
          queues(i).io.deq.ready := sink.ready && mask(i)
        case None => sink <> queues(i).io.deq
      }
      io.admitted(i).valid := queues(i).io.enq.fire
      io.admitted(i).bits := source.bits
      io.pending(i).valid := queues(i).io.deq.valid
      io.pending(i).bits := queues(i).io.deq.bits
      XSPerfAccumulate(s"slice${i}_train_queue_enq", queues(i).io.enq.fire)
      XSPerfAccumulate(s"slice${i}_train_queue_drop", queues(i).io.enq.valid && !queues(i).io.enq.ready)
      XSPerfAccumulate(s"slice${i}_train_arb_unselected", queues(i).io.deq.valid && !queues(i).io.deq.ready)
      XSPerfReference(s"slice${i}_train_pending", queues(i).io.count)

    } else {
      sink.valid := L2PrefetchTrainSelect.enabled(source)
      sink.bits := source.bits
    }
  }
  io.out <> arb.io.out
  // In buffered mode these are waiting service opportunities, not losses.
  if (buffered) {
    val rawConcurrent = PopCount(io.in.map(L2PrefetchTrainSelect.enabled))
    XSPerfAccumulate("slice_train_raw_concurrent_unselected", rawConcurrent - rawConcurrent.orR.asUInt)
    XSPerfAccumulate("slice_train_arb_unselected", PopCount(queues.map(_.io.deq.valid)) - arb.io.out.valid.asUInt)
    XSPerfAccumulate("slice_train_arb_fire", arb.io.out.fire)
  }
}
