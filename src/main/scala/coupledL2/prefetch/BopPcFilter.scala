// SPDX-License-Identifier: MulanPSL-2.0
package xscache.coupledL2.prefetch

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import utility.{ParallelPriorityEncoder, ParallelPriorityMux, XORFold, XSPerfAccumulate}
import xscache.coupledL2.BopOrigin
import xscache.coupledL2.utils.PseudoLRU

class BopLookup(
  implicit p: Parameters)
    extends PrefetchBundle {
  val line = UInt(vaddrBitsOpt.get.W)
  val load = Bool()
  val store = Bool()
  val l1pf = Bool()
}

object BopPcKey {
  val width = 16

  private def mix(value: UInt): UInt = {
    val mix24 = value ^ (value >> 24)
    val mix12 = mix24 ^ (mix24 >> 12)
    mix12 ^ (mix12 >> 6)
  }

  // XOR folding is linear. Fold the PC once on L1 region allocation and mix
  // in the signed offset at L2, where the two actual issue offsets are known.
  private def fold(value: UInt): UInt = Cat(XORFold(value >> 6, 10), value(5, 0))

  def foldPc(pc: UInt): UInt = fold(mix(pc >> 1))

  def trigger(pc: UInt, origin: UInt): UInt = {
    val salt = MuxLookup(origin, 0.U(6.W))(Seq(BopOrigin.stream -> 0x15.U, BopOrigin.stride -> 0x2a.U))
    Mux(origin === BopOrigin.load, foldPc(pc), pc(width - 1, 0)) ^ salt
  }

  def apply(trigger: UInt, offset: SInt): UInt = {
    require(offset.getWidth == 10)
    val d = offset.asUInt
    trigger ^ fold(d ^ (d >> 4) ^ (d << 7) ^ (d << 13))
  }

  def target(line: UInt): UInt = mix(line)(20, 0)
}

private[prefetch] class BopPcFeedback extends Bundle {
  val owner = UInt(BopPcKey.width.W)
  val useful = Bool()
}

private[prefetch] class BopQualityEntry extends Bundle {
  val valid = Bool()
  val tag = UInt(10.W)
  val useful = UInt(6.W)
  val unused = UInt(6.W)
  val resolved = UInt(5.W)
  val state = UInt(2.W)

  def blocked: Bool = state === 2.U

  // State 0 collects the first eight outcomes. Open (1) and blocked (2)
  // use opposite sides of the K10 hysteresis band.
  private def decide(previous: UInt, good: UInt, bad: UInt): UInt = {
    val limit = (good << 3) +& (good << 1)
    MuxCase(
      1.U(2.W),
      Seq(
        (previous === 0.U && (good +& bad) < 8.U) -> 0.U,
        (previous === 2.U) -> Mux((bad +& 4.U) <= limit, 1.U, 2.U),
        (bad >= limit + 4.U) -> 2.U
      )
    )
  }

  def update(feedback: BopPcFeedback): BopQualityEntry = {
    val next = Wire(new BopQualityEntry)
    // At most 31 carried outcomes plus 32 new ones fit in six bits.
    val good = useful + feedback.useful
    val bad = unused + (!feedback.useful)
    val decay = resolved.andR
    val decision = decide(state, good, bad)
    next.valid := true.B
    next.tag := feedback.owner(15, 6)
    next.useful := Mux(decay, good >> 1, good)
    next.unused := Mux(decay, bad >> 1, bad)
    next.resolved := resolved + 1.U
    next.state := Mux(decay, decide(decision, good >> 1, bad >> 1), decision)
    next
  }
}

private[prefetch] class BopQualityTable extends Module {
  val io = IO(new Bundle {
    val keys = Input(Vec(2, UInt(BopPcKey.width.W)))
    val candidates = Input(UInt(2.W))
    val feedback = Flipped(Valid(new BopPcFeedback))
    val blocked = Output(UInt(2.W))
    val conflict = Output(Bool())
  })

  // 64 sets of four 30-bit entries. Predictions see committed state.
  // One read per bank, with both lanes sharing a row on a same-set probe.
  val rows = Reg(Vec(64, Vec(4, new BopQualityEntry)))
  val plru = RegInit(VecInit(Seq.fill(64)(0.U(3.W))))
  val sets = io.keys.map(_(5, 0))
  val banks = sets.map(_(1, 0))
  io.conflict := io.candidates.andR && banks(0) === banks(1) && sets(0) =/= sets(1)
  val reads = VecInit((0 until 4).map { bank =>
    val bankRows = VecInit((bank until 64 by 4).map(i => rows(i)))
    val index = Mux(io.candidates(0) && banks(0) === bank.U, sets(0), sets(1))
    bankRows(index(5, 2))
  })
  val hits = VecInit(io.keys.indices.map { lane =>
    val row = reads(banks(lane))
    row.map(e => e.valid && e.tag === io.keys(lane)(15, 6) && e.blocked).reduce(_ || _)
  })
  io.blocked := io.candidates & hits.asUInt & Cat(!io.conflict, true.B)

  // Re-probe by key at resolution. A replaced owner must never update the
  // new occupant of its old way. Only feedback changes the PLRU tree.
  val set = io.feedback.bits.owner(5, 0)
  val row = rows(set)
  val matches = VecInit(row.map(e => e.valid && e.tag === io.feedback.bits.owner(15, 6))).asUInt
  val empty = VecInit(row.map(e => !e.valid)).asUInt
  val policy = new PseudoLRU(4)
  val victim = Mux(empty.orR, PriorityEncoderOH(empty), policy.get_replace_OH(plru(set)))
  val select = Mux(matches.orR, matches, victim)
  val old = Mux(matches.orR, Mux1H(matches, row), 0.U.asTypeOf(new BopQualityEntry))
  val updated = old.update(io.feedback.bits)
  when(io.feedback.valid) {
    rows(set)(OHToUInt(select)) := updated
    plru(set) := policy.get_next_state(plru(set), OHToUInt(select))
  }
  when(reset.asBool) {
    rows.flatten.foreach(_.valid := false.B)
  }
}

private[prefetch] class BopShadowEntry extends Bundle {
  val active = Bool()
  val tag = UInt(16.W)
  val stamp = UInt(5.W)
  val owner = UInt(BopPcKey.width.W)

  // Once resolved, reuse the timestamp for a pending bit and the outcome.
  // This lets simultaneous hits and expirations drain through one write port.
  def pending: Bool = !active && stamp(1)
  def free:    Bool = !active && !stamp(1)
}

private[prefetch] class BopShadowTable(
  implicit p: Parameters)
    extends BOPModule {
  val io = IO(new Bundle {
    val lookups = Input(Vec(banks, new BopLookup))
    val creditL1 = Input(Bool())
    val sample = Flipped(Valid(new Bundle {
      val target = UInt(21.W)
      val owner = UInt(BopPcKey.width.W)
    }))
    val feedback = Valid(new BopPcFeedback)
  })

  val rows = Reg(Vec(32, Vec(4, new BopShadowEntry)))
  val loads = RegInit(0.U(13.W))
  val nextLoads = loads + PopCount(io.lookups.map(_.load))
  loads := nextLoads

  // Each timestamp represents the midpoint of a 256-load bucket. All
  // entries born in it expire 4096 loads after that midpoint, modulo 8192.
  val dueStamp = loads(12, 8) ^ 16.U
  val crossing = !loads(7) && nextLoads(7)
  val targets = io.lookups.map(l => BopPcKey.target(l.line))
  val credits = io.lookups.map(l => l.load || l.store || (l.l1pf && io.creditL1))
  val hits = io.lookups.indices.map { bank =>
    val target = targets(bank)
    val row = rows(target(4, 0))
    // Ascending bank order. A match on the deadline load still earns credit.
    val priorLoads = if (bank == 0) 0.U else PopCount(io.lookups.take(bank).map(_.load))
    val pastDeadline = !loads(7) && (loads + priorLoads)(7)
    val alreadyUsed = (0 until bank).map(i => credits(i) && targets(i) === target).foldLeft(false.B)(_ || _)
    VecInit(row.map { e =>
      e.active && e.tag === target(20, 5) && !alreadyUsed && !(pastDeadline && e.stamp === dueStamp)
    }).asUInt
  }

  val entries = rows.flatten
  val pending = entries.map(_.pending)
  val retiring = ParallelPriorityEncoder(pending)
  io.feedback.valid := VecInit(pending).asUInt.orR
  io.feedback.bits.owner := ParallelPriorityMux(pending, entries.map(_.owner))
  io.feedback.bits.useful := ParallelPriorityMux(pending, entries.map(_.stamp(0)))

  val target = io.sample.bits.target
  val sampleSet = target(4, 0)
  val sampleRow = rows(sampleSet)
  val available = VecInit(sampleRow.map(_.free)).asUInt
  val allocate = PriorityEncoderOH(available)
  // Settle previous observations before sampling, even for the same target.
  val consumed = targets.indices.map(i => credits(i) && targets(i) === target).reduce(_ || _)
  val duplicate = !consumed && sampleRow.map { e =>
    e.active && e.tag === target(20, 5) && !(crossing && e.stamp === dueStamp)
  }.reduce(_ || _)
  val insert = io.sample.valid && !duplicate && available.orR
  for ((row, set) <- rows.zipWithIndex) {
    val used = io.lookups.indices.map { i =>
      Mux(credits(i) && targets(i)(4, 0) === set.U, hits(i), 0.U)
    }.reduce(_ | _)
    val expired = VecInit(row.map(e => e.active && crossing && e.stamp === dueStamp)).asUInt
    for ((entry, way) <- row.zipWithIndex) {
      when(reset.asBool) {
        entry.active := false.B
        entry.stamp := 0.U
      }.elsewhen(used(way) || expired(way)) {
        entry.active := false.B
        entry.stamp := Cat(true.B, used(way))
      }.elsewhen(io.feedback.valid && retiring === (set * 4 + way).U) {
        entry.stamp := 0.U
      }.elsewhen(insert && sampleSet === set.U && allocate(way)) {
        entry.active := true.B
        entry.tag := target(20, 5)
        entry.stamp := nextLoads(12, 8)
        entry.owner := io.sample.bits.owner
      }
    }
  }

  def countHits(kind: BopLookup => Bool): UInt =
    PopCount(io.lookups.indices.map(i => kind(io.lookups(i)) && hits(i).orR))

  XSPerfAccumulate("pc_feedback_load", countHits(_.load))
  XSPerfAccumulate("pc_feedback_store", countHits(_.store))
  XSPerfAccumulate("pc_feedback_l1pf_seen", countHits(_.l1pf))
  XSPerfAccumulate("pc_feedback_expired", io.feedback.valid && !io.feedback.bits.useful)
  XSPerfAccumulate("pc_duplicate_target", io.sample.valid && duplicate)
  XSPerfAccumulate("pc_shadow_insert", insert)
  XSPerfAccumulate("pc_shadow_full", io.sample.valid && !duplicate && !available.orR)
}

private[prefetch] class BopPcFilter(
  implicit p: Parameters)
    extends BOPModule {
  val io = IO(new Bundle {
    val enable = Input(Bool())
    val creditL1 = Input(Bool())
    val lookups = Input(Vec(banks, new BopLookup))
    val pc = Input(UInt(pcBitOpt.get.W))
    val origin = Input(UInt(2.W))
    val candidates = Input(UInt(2.W))
    val offsets = Input(Vec(2, SInt(offsetWidth.W)))
    val targets = Input(Vec(2, UInt(noOffsetAddrBits.W)))
    val blocked = Output(UInt(2.W))
  })

  val quality = Module(new BopQualityTable)
  val shadow = Module(new BopShadowTable)
  val eligible = io.origin =/= BopOrigin.unknown && io.pc.orR
  val trigger = BopPcKey.trigger(io.pc, io.origin)
  quality.io.keys := VecInit(io.offsets.map(offset => BopPcKey(trigger, offset)))
  quality.io.candidates := Mux(eligible, io.candidates, 0.U)
  quality.io.feedback := shadow.io.feedback
  io.blocked := Mux(io.enable, quality.io.blocked, 0.U)

  // Advance xorshift32 once per eligible trigger, including suppressed
  // requests and the secondary lane on a quality bank conflict.
  val random = RegInit("h9831cae7".U(32.W))
  val x13 = random ^ (random << 13)(31, 0)
  val x17 = x13 ^ (x13 >> 17)
  val nextRandom = x17 ^ (x17 << 5)(31, 0)
  val probe = eligible && io.candidates.orR
  when(probe) {
    random := nextRandom
  }
  val lane = Mux(io.candidates.andR, nextRandom(31), io.candidates(1))
  shadow.io.lookups := io.lookups
  shadow.io.creditL1 := io.creditL1
  shadow.io.sample.valid := probe && !nextRandom(4, 0).orR
  shadow.io.sample.bits.owner := quality.io.keys(lane)
  shadow.io.sample.bits.target := BopPcKey.target(io.targets(lane))

  for ((source, name) <- Seq(BopOrigin.load -> "load", BopOrigin.stream -> "stream", BopOrigin.stride -> "stride")) {
    val valid = io.origin === source
    XSPerfAccumulate(s"pc_${name}_candidates", Mux(valid, PopCount(io.candidates), 0.U))
    XSPerfAccumulate(s"pc_${name}_blocked", Mux(valid, PopCount(io.blocked), 0.U))
  }
  XSPerfAccumulate("pc_bypass_candidates", Mux(!eligible, PopCount(io.candidates), 0.U))
  XSPerfAccumulate("pc_blocked_primary", io.blocked(0))
  XSPerfAccumulate("pc_blocked_secondary", io.blocked(1))
  XSPerfAccumulate("pc_bank_conflict", quality.io.conflict)
  XSPerfAccumulate("pc_shadow_sample", shadow.io.sample.valid)
}
