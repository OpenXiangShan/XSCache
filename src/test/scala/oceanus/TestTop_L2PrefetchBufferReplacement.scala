package oceanus

import chisel3._
import chisel3.simulator.{ChiselSim, HasSimulator}
import oceanus.l2._
import org.chipsalliance.cde.config.Parameters
import utility.Constantin

/** Observe selection/state without forcing any RTL state or changing its IO. */
class PrefetchBufferReplacementTop(entries: Int)(implicit p: Parameters)
    extends L2PrefetchBuffer(entries, 2) {
  val selection = IO(Output(UInt(entries.W)))
  val installing = IO(Output(Bool()))
  val randomState = IO(Output(UInt(16.W)))
  selection := target
  installing := install
  randomState := random
}

/** Real storage checks: slot priority, data, tags, permission and provenance. */
object TestTop_L2PrefetchBufferReplacement extends App with ChiselSim {
  Constantin.init(false)
  implicit val simulator: HasSimulator = PFSimulator.bounded
  val entries = args.find(_.startsWith("--entries=")).map(_.drop(10).toInt).getOrElse(3)
  require(Set(1, 2, 3, 128, 256)(entries))
  assert(L2Params().prefetchBufferEntries == 0, "PrefetchBuffer must be opt-in")
  simulate(new PrefetchBufferReplacementTop(entries)(PrefetchBufferTestParams(entries))) { dut =>
    val base = BigInt("1234567800", 16)
    def pa(i: Int): BigInt = base + 64 * i
    def data(i: Int): BigInt = (BigInt(i + 1) << 480) | (BigInt(i + 7) << 256) | (i + 123)
    def state: BigInt = dut.randomState.peek().litValue
    def selected: Int = {
      val mask = dut.selection.peek().litValue
      assert(mask.bitCount == 1, s"selection must be one-hot: $mask")
      mask.lowestSetBit
    }
    def idle(): Unit = {
      dut.io.fill.valid.poke(false.B)
      dut.io.fill.bits.poke(0.U.asTypeOf(dut.io.fill.bits))
      dut.io.lookup.foreach { q => q.valid.poke(false.B); q.bits.poke(0.U) }
      dut.io.consume.foreach(_.poke(false.B))
      dut.io.rxsnp.valid.poke(false.B)
      dut.io.rxsnp.bits.poke(0.U.asTypeOf(dut.io.rxsnp.bits))
      dut.io.fill.ready.expect(true.B)
    }
    def offer(i: Int, unique: Boolean = true): Unit = {
      dut.io.fill.valid.poke(true.B)
      dut.io.fill.bits.blockPA.poke((pa(i) >> 6).U)
      dut.io.fill.bits.data.poke(data(i).U)
      dut.io.fill.bits.unique.poke(unique.B)
      dut.io.fill.bits.snoopedInvalidation.poke(false.B)
      dut.io.fill.bits.pfSource.poke(L2PfSource.PBOP.U)
      dut.io.fill.bits.pfDepth.poke(1.U)
    }
    def snoop(i: Int, op: Int): Unit = {
      dut.io.rxsnp.valid.poke(true.B)
      dut.io.rxsnp.bits.Opcode.get.poke(op.U)
      dut.io.rxsnp.bits.Addr.get.poke(((pa(i) + 40) >> 3).U)
    }
    def check(i: Int, hit: Boolean, unique: Boolean = true, port: Int = 0): Unit = {
      dut.io.lookup(port).valid.poke(true.B)
      dut.io.lookup(port).bits.poke((pa(i) >> 6).U)
      dut.io.result(port).hit.expect(hit.B)
      if (hit) {
        dut.io.result(port).line.data.expect(data(i).U)
        dut.io.result(port).line.unique.expect(unique.B)
        dut.io.result(port).line.pfSource.expect(L2PfSource.PBOP.U)
        dut.io.result(port).line.pfDepth.expect(1.U)
      }
    }
    def commit(drop: Boolean, replacement: Boolean = false): Unit = {
      dut.io.fill.ready.expect(true.B)
      dut.io.dropped.expect(drop.B)
      dut.installing.expect((!drop).B)
      val before = state
      dut.clock.step(); idle()
      assert((state != before) == replacement, "LFSR advances only on a full installed replacement")
    }
    def full(unique: Boolean = true): Unit = {
      idle(); dut.reset.poke(true.B); dut.clock.step(4); dut.reset.poke(false.B)
      assert(state == 1, "fixed reset seed")
      for (i <- 0 until entries) {
        offer(i, unique)
        assert(selected == i, "A: lowest free slot first, as in ded4d5e")
        commit(false)
        check(i, true, unique)
        dut.io.occupancy.expect((i + 1).U)
      }
    }
    val fresh = entries + 1
    for (unique <- Seq(false, true)) {
      full(unique)
      // A non-consuming lookup does not reserve a victim.
      val victim = selected
      check(victim, true, unique)
      offer(fresh); commit(false, replacement = true)
      check(victim, false); check(fresh, true)
      for (i <- 0 until entries if i != victim) check(i, true, unique)
      dut.io.occupancy.expect(entries.U)
      // E: duplicates never refresh data, permission, provenance or PRNG state.
      offer(fresh, false)
      dut.io.fill.bits.data.poke(999.U)
      dut.io.fill.bits.pfSource.poke(L2PfSource.CDP.U)
      dut.io.fill.bits.pfDepth.poke(3.U)
      commit(true); check(fresh, true)
      for (i <- 0 until entries if i != victim) check(i, true, unique)
      offer(fresh + 1); dut.io.fill.bits.snoopedInvalidation.poke(true.B)
      commit(true); check(fresh + 1, false); check(fresh, true)
      for (i <- 0 until entries if i != victim) check(i, true, unique)
      dut.io.occupancy.expect(entries.U)
    }
    for (port <- 0 until 2) {
      full()
      val removed = entries - 1
      check(removed, true, port = port); dut.io.consume(port).poke(true.B)
      offer(fresh)
      assert(selected == removed, "B: same-cycle consumption reuses its released slot")
      commit(false)
      check(removed, false); check(fresh, true)
      for (i <- 0 until removed) check(i, true)
      dut.io.occupancy.expect(entries.U)
      full()
      check(removed, true, port = port); dut.io.consume(port).poke(true.B)
      offer(removed); commit(true) // duplicate + same-PA consumption still kills fill
      check(removed, false)
      dut.io.occupancy.expect((entries - 1).U)
      offer(fresh)
      assert(selected == removed, "A: already invalid slot wins")
      commit(false)
    }
    val invalidating = Seq(0x07, 0x15, 0x09, 0x0a, 0x05, 0x06, 0x17, 0x16)
    for (op <- invalidating) {
      full()
      val removed = entries - 1
      snoop(removed, op); check(removed, false)
      offer(fresh)
      assert(selected == removed, "B: same-cycle invalidation reuses its released slot")
      commit(false)
      check(removed, false); check(fresh, true)
      for (i <- 0 until removed) check(i, true)
      dut.io.occupancy.expect(entries.U)
      full()
      snoop(fresh, op); offer(fresh); commit(true)
      check(fresh, false)
      for (i <- 0 until entries) check(i, true)
      dut.io.occupancy.expect(entries.U)
    }
    val downgrading = Seq(0x02, 0x04, 0x01, 0x11, 0x12, 0x14)
    for (op <- downgrading) {
      full()
      val victim = selected
      snoop(victim, op); check(victim, true, unique = false)
      dut.clock.step(); idle()
      check(victim, true, unique = false); dut.io.occupancy.expect(entries.U)
      offer(fresh); commit(false, replacement = true); check(victim, false); check(fresh, true)
      full()
      // The old victim's downgrade must not overwrite the incoming UC bit.
      val sameCycleVictim = selected
      snoop(sameCycleVictim, op); offer(fresh); commit(false, replacement = true)
      check(fresh, true); check(sameCycleVictim, false)
      for (i <- 0 until entries if i != sameCycleVictim) check(i, true)
      if (entries > 1) {
        full()
        val v = selected
        val other = (v + 1) % entries
        snoop(other, op); offer(fresh); commit(false, replacement = true)
        check(v, false); check(fresh, true)
        check(other, true, unique = false)
        dut.io.occupancy.expect(entries.U)
      }
    }
    // C/D: track physical slots independently from RTL storage through IO lookups.
    // Replay with idle cycles and rejected fills interleaved: event sequence must match.
    val lowBitVictims = scala.collection.mutable.ArrayBuffer.empty[Int]
    def sequence(gaps: Boolean): Vector[Int] = {
      full()
      val resident = Array.tabulate(entries)(identity)
      (0 until 48).map { k =>
        if (gaps) {
          val before = state
          dut.clock.step((k % 5) + 1)
          assert(state == before, "idle must not advance LFSR")
          offer(resident(0)); commit(true)
          offer(fresh + 100 + k); dut.io.fill.bits.snoopedInvalidation.poke(true.B); commit(true)
          offer(fresh + 100 + k); snoop(fresh + 100 + k, 0x09); commit(true)
        }
        val incoming = fresh + 2 + k
        val victim = selected
        if (!gaps) lowBitVictims += (state.toInt & (entries - 1))
        assert(victim >= 0 && victim < entries)
        val evicted = resident(victim)
        check(evicted, true)
        offer(incoming); commit(false, replacement = true)
        check(evicted, false); check(incoming, true)
        resident(victim) = incoming
        resident.foreach(i => check(i, true))
        dut.io.occupancy.expect(entries.U)
        victim
      }.toVector
    }
    val victims = sequence(false)
    assert(victims == sequence(true), "fixed seed and replacement events reproduce the same victims")
    if (entries > 1) assert(victims.distinct.size > 1 && victims.exists(_ != 0), "D: fixed victim regression")
    println(s"PFBUF_RANDOM_VICTIMS entries=$entries slots=${victims.mkString(",")}")
    if (entries == 128 || entries == 256) {
      def metrics(slots: Seq[Int]): (Int, Int) = {
        val pairs = slots.zip(slots.drop(1))
        val repeats = pairs.count { case (a, b) => a == b }
        val shifts = pairs.count { case (a, b) => b == ((2 * a) & (entries - 1)) || b == ((2 * a + 1) & (entries - 1)) }
        (repeats, shifts)
      }
      val (repeats, shifts) = metrics(victims)
      val transitions = victims.size - 1
      // Make "almost all" explicit: 75% or more shift-related pairs fails.
      println(s"PFBUF_FOLD_DISPERSION entries=$entries samples=${victims.size} distinct=${victims.distinct.size} adjacentRepeats=$repeats leftShiftPairs=$shifts/$transitions failAtPercent=75")
      assert(repeats == 0, "D: adjacent equal victims, including repeated slot zero")
      assert(shifts * 4 < transitions * 3, "D: victims retain the low-bit left-shift correlation")
      val (oldRepeats, oldShifts) = metrics(lowBitVictims.toVector)
      assert(oldRepeats > 0 && oldShifts * 4 >= transitions * 3,
        "D: strengthened checks must reject the previous raw-low-bit mapping")
      println(s"PFBUF_FOLD_OLD_MAPPING_REJECTED adjacentRepeats=$oldRepeats leftShiftPairs=$oldShifts/$transitions")
    }
    if (entries == 256) {
      // Track a complete LFSR period at full occupancy using fresh block PAs.
      full()
      val counts = Array.fill(entries)(0)
      val period = (1 << 16) - 1
      for (k <- 0 until period) {
        val r = state.toInt
        assert(r != 0 && (k == 0 || r != 1), "unexpected LFSR period")
        val f = (r & 255) ^ (r >> 8)
        val slot = selected
        assert(slot == (f ^ (f >> 3)), "victim must use both LFSR bytes")
        counts(slot) += 1
        offer(fresh + k)
        commit(false, replacement = true)
      }
      assert(state == 1 && counts(0) == 255 && counts.tail.forall(_ == 256))
      dut.io.occupancy.expect(entries.U)
      println(s"PFBUF_FULL_PERIOD_PASS events=$period slots=${counts.count(_ > 0)} min=${counts.min} max=${counts.max}")
    }
    println(s"PFBUF_REPLACEMENT_PASS entries=$entries A-free B-remove C-install D-random-repeatable E-guards clean-SC/UC invalidating/downgrading-snoops event-gated-LFSR")
  }
}
