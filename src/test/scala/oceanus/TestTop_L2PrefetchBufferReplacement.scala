package oceanus

import chisel3._
import chisel3.simulator.{ChiselSim, HasSimulator}
import oceanus.l2._
import utility.Constantin

/** Black-box replacement checks: data, tags, permission and provenance. */
object TestTop_L2PrefetchBufferReplacement extends App with ChiselSim {
  Constantin.init(false)
  implicit val simulator: HasSimulator = PFSimulator.bounded
  val entries = args.find(_.startsWith("--entries=")).map(_.drop(10).toInt).getOrElse(3)
  require(entries == 1 || entries == 3)
  simulate(new L2PrefetchBuffer(entries, 2)(PrefetchBufferTestParams(entries))) { dut =>
    val base = BigInt("1234567800", 16)
    def pa(i: Int): BigInt = base + 64 * i
    def data(i: Int): BigInt = (BigInt(i + 1) << 480) | (BigInt(i + 7) << 256) | (i + 123)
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
    def commit(drop: Boolean): Unit = {
      dut.io.fill.ready.expect(true.B)
      dut.io.dropped.expect(drop.B)
      dut.clock.step(); idle()
    }
    def full(unique: Boolean = true): Unit = {
      idle(); dut.reset.poke(true.B); dut.clock.step(4); dut.reset.poke(false.B)
      for (i <- 0 until entries) { offer(i, unique); commit(false) }
      dut.io.occupancy.expect(entries.U)
    }
    val fresh = entries + 1
    for (unique <- Seq(false, true)) {
      full(unique)
      // Merely looking up a victim does not reserve it. Consumers snapshot on
      // the execution edge; a non-consuming query must observe the new tags.
      check(0, true, unique)
      offer(fresh); commit(false)
      check(0, false); check(fresh, true)
      for (i <- 1 until entries) check(i, true, unique)
      dut.io.occupancy.expect(entries.U)
      // Full-buffer duplicates do not refresh data, permission or provenance.
      offer(fresh, false)
      dut.io.fill.bits.data.poke(999.U)
      dut.io.fill.bits.pfSource.poke(L2PfSource.CDP.U)
      dut.io.fill.bits.pfDepth.poke(3.U)
      commit(true); check(fresh, true)
      for (i <- 1 until entries) check(i, true, unique)
      // A cancelled return must not evict any resident even when full.
      offer(fresh + 1); dut.io.fill.bits.snoopedInvalidation.poke(true.B)
      commit(true); check(fresh + 1, false); check(fresh, true)
      for (i <- 1 until entries) check(i, true, unique)
      dut.io.occupancy.expect(entries.U)
    }
    for (port <- 0 until 2) {
      full()
      val removed = entries - 1
      check(removed, true, port = port); dut.io.consume(port).poke(true.B)
      offer(fresh); commit(false)
      check(removed, false); check(fresh, true)
      for (i <- 0 until removed) check(i, true)
      dut.io.occupancy.expect(entries.U)
      full()
      check(removed, true, port = port); dut.io.consume(port).poke(true.B)
      offer(removed); commit(true) // duplicate + same-PA consumption still kills fill
      check(removed, false)
      dut.io.occupancy.expect((entries - 1).U)
    }
    val invalidating = Seq(0x07, 0x15, 0x09, 0x0a, 0x05, 0x06, 0x17, 0x16)
    for (op <- invalidating) {
      full()
      val removed = entries - 1
      snoop(removed, op); check(removed, false)
      offer(fresh); commit(false)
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
      snoop(0, op); check(0, true, unique = false)
      dut.clock.step(); idle()
      check(0, true, unique = false); dut.io.occupancy.expect(entries.U)
      offer(fresh); commit(false); check(0, false); check(fresh, true)
      full()
      // The old victim's downgrade must not overwrite the incoming UC bit.
      snoop(0, op); offer(fresh); commit(false)
      check(fresh, true); check(0, false)
      for (i <- 1 until entries) check(i, true)
      if (entries > 1) {
        full()
        snoop(entries - 1, op); offer(fresh); commit(false)
        check(0, false); check(fresh, true)
        check(entries - 1, true, unique = false)
        dut.io.occupancy.expect(entries.U)
      }
    }
    println(s"PFBUF_REPLACEMENT_PASS entries=$entries clean-SC/UC fixed-victim released-slot-first duplicate cancellation invalidating/downgrading-snoops")
  }
}
