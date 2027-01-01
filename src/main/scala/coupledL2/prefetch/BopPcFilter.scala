// SPDX-License-Identifier: MulanPSL-2.0
package xscache.coupledL2.prefetch

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import utility.{MemReqSource, XORFold, XSPerfAccumulate}
import xscache.coupledL2.{BopOrigin, TaskBundle}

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

  def owner() = Valid(UInt(width.W))

  // Only L2 BOP Hints use the otherwise idle task PC field for {valid, owner}.
  // An actual PC on another request must never be interpreted as a sample.
  def readOwner(task: TaskBundle) = {
    val packed = task.pc.get
    require(packed.getWidth > width)
    val result = Wire(owner())
    result.valid := task.reqSource === MemReqSource.Prefetch2L2BOP.id.U && packed(width)
    result.bits := packed(width - 1, 0)
    result
  }

  def index(h: UInt): UInt = h(7, 0) ^ (h(11, 8) << 2)
}

object BopSample {
  // One local set in each of eight regions per slice. The upper three
  // set bits identify the region, the lower bits are fixed by this hash.
  def selected(set: UInt, bank: Int): Bool = {
    val bits = set.getWidth - 3
    if (bits <= 0) true.B
    else {
      val folded = set ^ (set.pad(7) >> 6)
      folded(bits - 1, 0) === ((bank * 91) & ((1 << bits) - 1)).U
    }
  }

  def selectedLine(line: UInt, setBits: Int, bankBits: Int): Bool = {
    val set = line(bankBits + setBits - 1, bankBits)
    if (bankBits == 0) selected(set, 0)
    else VecInit((0 until (1 << bankBits)).map(i => selected(set, i)))(line(bankBits - 1, 0))
  }
}

// The directory can retire an old sample and install its successor on
// the same tag write. A merge in RequestBuffer is independent of this port.
class BopLineEvent(implicit p: Parameters) extends PrefetchBundle {
  val set = UInt(setBits.W)
  val way = UInt(wayBits.W)
  val clear = Bool()
  val unused = Bool()
  val install = BopPcKey.owner()
  val load = Bool()
  val store = Bool()
  val l1pf = Bool()
}

class BopSampleEvents(implicit p: Parameters) extends PrefetchBundle {
  val line = new BopLineEvent
  val merge = BopPcKey.owner()
  val mergeL1 = Bool()
}

private[prefetch] class BopPcFeedback extends Bundle {
  val owner = UInt(BopPcKey.width.W)
  val useful = Bool()
}

private[prefetch] class BopQualityEntry extends Bundle {
  val tag = UInt(8.W)
  val score = UInt(6.W)

  def valid: Bool = score.orR
  def blocked: Bool = score(5)
}

private[prefetch] class BopQualityTable extends Module {
  val io = IO(new Bundle {
    val keys = Input(Vec(2, UInt(BopPcKey.width.W)))
    val candidates = Input(UInt(2.W))
    val feedback = Flipped(Valid(new BopPcFeedback))
    val blocked = Output(UInt(2.W))
    val conflict = Output(Bool())
  })

  // Four banks, 64 rows each. A same-set probe shares both comparators'
  // input row. On a conflict the secondary request bypasses filtering.
  val rows = Reg(Vec(256, Vec(2, new BopQualityEntry)))
  val lru = RegInit(VecInit(Seq.fill(256)(false.B)))
  val sets = io.keys.map(BopPcKey.index)
  val banks = sets.map(_(1, 0))
  io.conflict := io.candidates.andR && banks(0) === banks(1) && sets(0) =/= sets(1)
  val reads = VecInit((0 until 4).map { bank =>
    val bankRows = VecInit((bank until 256 by 4).map(i => rows(i)))
    val index = Mux(io.candidates(0) && banks(0) === bank.U, sets(0), sets(1))
    bankRows(index(7, 2))
  })
  val hits = VecInit(io.keys.indices.map { lane =>
    val row = reads(banks(lane))
    row.map(e => e.blocked && e.tag === io.keys(lane)(15, 8)).reduce(_ || _)
  })
  io.blocked := io.candidates & hits.asUInt & Cat(!io.conflict, true.B)

  // Re-probe at settlement. A sample can outlive its quality entry.
  // Score zero denotes an empty way, so all live scores saturate at one.
  val set = BopPcKey.index(io.feedback.bits.owner)
  val tag = io.feedback.bits.owner(15, 8)
  val row = rows(set)
  val matches = VecInit(row.map(e => e.valid && e.tag === tag)).asUInt
  val victim = row(0).valid && (!row(1).valid || lru(set))
  val way = Mux(matches.orR, matches(1), victim)
  val score = Mux(matches.orR, row(way).score, 24.U(6.W))
  val good = Mux(score > 10.U, score - 10.U, 1.U)
  val bad = Mux(score.andR, score, score + 1.U)
  when(io.feedback.valid) {
    rows(set)(way).tag := tag
    rows(set)(way).score := Mux(io.feedback.bits.useful, good, bad)
    lru(set) := !way
  }
  when(reset.asBool) {
    rows.flatten.foreach(_.score := 0.U)
  }
}

private[prefetch] class BopSampleTable(implicit p: Parameters) extends BOPModule {
  val io = IO(new Bundle {
    val events = Input(Vec(banks, new BopSampleEvents))
    val creditL1 = Input(Bool())
    val feedback = Valid(new BopPcFeedback)
  })

  // A sampled slot is identified by the physical slice, set and actual
  // directory way. The owner is valid only until the first use or removal.
  val events = RegNext(io.events, 0.U.asTypeOf(io.events))
  val lines = Wire(Vec(banks, Valid(new BopPcFeedback)))
  val merges = Wire(Vec(banks, Valid(new BopPcFeedback)))
  val installs = Wire(Vec(banks, Bool()))
  for ((event, bank) <- events.zipWithIndex) {
    val rows = Reg(Vec(8, Vec(cacheParams.ways, BopPcKey.owner())))
    val line = event.line
    val sampled = BopSample.selected(line.set, bank)
    val region = line.set.pad(3).head(3)
    val entry = rows(region)(line.way)
    val used = line.load || line.store || (line.l1pf && io.creditL1)
    lines(bank).valid := sampled && entry.valid && (used || line.unused)
    lines(bank).bits.owner := entry.bits
    lines(bank).bits.useful := used
    installs(bank) := sampled && line.install.valid
    when(sampled && (used || line.clear)) {
      entry := line.install
    }
    when(reset.asBool) {
      rows.flatten.foreach(_.valid := false.B)
    }

    merges(bank).valid := event.merge.valid && (!event.mergeL1 || io.creditL1)
    merges(bank).bits.owner := event.merge.bits
    merges(bank).bits.useful := true.B
  }

  // The directory and merge ports cannot be backpressured. Pack a burst
  // in cycle order, then bank order, and drain one update per cycle.
  val inputs = lines.zip(merges).flatMap { case (line, merge) => Seq(line, merge) }
  val depth = 16
  val pending = Reg(Vec(depth, new BopPcFeedback))
  val count = RegInit(0.U(log2Ceil(depth + 1).W))
  io.feedback.valid := count.orR
  io.feedback.bits := pending(0)
  val remaining = count - io.feedback.valid
  when(io.feedback.valid) {
    for (i <- 1 until depth) {
      pending(i - 1) := pending(i)
    }
  }
  for ((input, i) <- inputs.zipWithIndex) {
    val index = remaining + PopCount(inputs.take(i).map(_.valid))
    when(input.valid && index < depth.U) {
      pending(index(log2Ceil(depth) - 1, 0)) := input.bits
    }
  }
  val nextCount = remaining +& PopCount(inputs.map(_.valid))
  count := Mux(nextCount > depth.U, depth.U, nextCount)

  def countHits(kind: BopLineEvent => Bool): UInt =
    PopCount(events.indices.map(i => lines(i).valid && kind(events(i).line)))

  XSPerfAccumulate("pc_sample_insert", PopCount(installs))
  XSPerfAccumulate("pc_feedback_load", countHits(_.load))
  XSPerfAccumulate("pc_feedback_store", countHits(_.store))
  XSPerfAccumulate("pc_feedback_l1pf_seen", countHits(_.l1pf))
  XSPerfAccumulate("pc_feedback_merge", PopCount(merges.map(_.valid)))
  XSPerfAccumulate("pc_feedback_unused", countHits(_.unused))
  XSPerfAccumulate("pc_feedback_dropped", Mux(nextCount > depth.U, nextCount - depth.U, 0.U))
}

private[prefetch] class BopPcFilter(implicit p: Parameters) extends BOPModule {
  val io = IO(new Bundle {
    val enable = Input(Bool())
    val creditL1 = Input(Bool())
    val events = Input(Vec(banks, new BopSampleEvents))
    val pc = Input(UInt(pcBitOpt.get.W))
    val origin = Input(UInt(2.W))
    val candidates = Input(UInt(2.W))
    val offsets = Input(Vec(2, SInt(offsetWidth.W)))
    val targets = Input(Vec(2, Valid(UInt((setBits + bankBits).W))))
    val owners = Output(Vec(2, BopPcKey.owner()))
    val blocked = Output(UInt(2.W))
    val deferred = Output(UInt(2.W))
  })

  val quality = Module(new BopQualityTable)
  val samples = Module(new BopSampleTable)
  val eligible = io.origin =/= BopOrigin.unknown && io.pc.orR
  val trigger = BopPcKey.trigger(io.pc, io.origin)
  quality.io.keys := VecInit(io.offsets.map(offset => BopPcKey(trigger, offset)))
  quality.io.candidates := Mux(eligible, io.candidates, 0.U)
  samples.io.events := io.events
  samples.io.creditL1 := io.creditL1
  quality.io.feedback := samples.io.feedback

  // Always issue probes to sampled physical sets, even for blocked keys.
  // Across a page boundary only the translation can identify the L2 set.
  val suppress = Mux(io.enable, quality.io.blocked, 0.U)
  val known = VecInit(io.targets.map(_.valid)).asUInt
  val sampled = VecInit(io.targets.map(t => BopSample.selectedLine(t.bits, setBits, bankBits))).asUInt
  io.blocked := suppress & known & ~sampled
  io.deferred := suppress & ~known
  for ((owner, i) <- io.owners.zipWithIndex) {
    owner.valid := quality.io.candidates(i) && (!known(i) || sampled(i))
    owner.bits := quality.io.keys(i)
  }

  for ((source, name) <- Seq(BopOrigin.load -> "load", BopOrigin.stream -> "stream", BopOrigin.stride -> "stride")) {
    val valid = io.origin === source
    XSPerfAccumulate(s"pc_${name}_candidates", Mux(valid, PopCount(io.candidates), 0.U))
    XSPerfAccumulate(s"pc_${name}_blocked", Mux(valid, PopCount(io.blocked), 0.U))
  }
  XSPerfAccumulate("pc_bypass_candidates", Mux(!eligible, PopCount(io.candidates), 0.U))
  XSPerfAccumulate("pc_blocked_primary", io.blocked(0))
  XSPerfAccumulate("pc_blocked_secondary", io.blocked(1))
  XSPerfAccumulate("pc_block_deferred", PopCount(io.deferred))
  XSPerfAccumulate("pc_bank_conflict", quality.io.conflict)
}
