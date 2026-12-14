package oceanus

import chisel3._
import chisel3.simulator.{ChiselSim, HasSimulator}
import oceanus.l2._
import org.chipsalliance.cde.config.Parameters
import utility.Constantin

class PrefetchBufferReplacementTop()(implicit p: Parameters) extends L2PrefetchBuffer(p(L2ParamsKey).prefetchBufferEntries, 2, 2) {
  val selection = IO(Output(UInt(entries.W)))
  val installing = IO(Output(Bool()))
  val randomState = IO(Output(UInt(16.W)))
  selection := target
  installing := install
  randomState := random
}

object TestTop_L2PrefetchBufferReplacement extends App with ChiselSim {
  Constantin.init(false)
  implicit val simulator: HasSimulator = PFSimulator.bounded
  simulate(new PrefetchBufferReplacementTop()(PrefetchBufferTestParams())) { d =>
    def n(x: UInt): BigInt = x.peek().litValue
    def b(x: Bool): Boolean = x.peek().litToBoolean
    def idle(): Unit = {
      d.io.fill.valid.poke(false.B); d.io.fill.bits.poke(0.U)
      d.io.lookup.foreach { q => q.valid.poke(false.B); q.bits.poke(0.U) }
      d.io.remove.foreach { q => q.valid.poke(false.B); q.bits.poke(0.U) }
      d.io.rxsnp.valid.poke(false.B); d.io.rxsnp.bits.poke(0.U.asTypeOf(d.io.rxsnp.bits))
    }
    def fill(pa: Int): Unit = { d.io.fill.valid.poke(true.B); d.io.fill.bits.poke(pa.U) }
    def query(pa: Int, port: Int=0): Boolean = {
      d.io.lookup(port).valid.poke(true.B); d.io.lookup(port).bits.poke(pa.U); b(d.io.hit(port))
    }
    def snoop(pa: Int, op: Int): Unit = {
      d.io.rxsnp.valid.poke(true.B); d.io.rxsnp.bits.Opcode.get.poke(op.U)
      d.io.rxsnp.bits.Addr.get.poke((pa*8).U)
    }
    idle(); d.reset.poke(true.B); d.clock.step(4); d.reset.poke(false.B)
    val seed=n(d.randomState)
    assert(d.entries == 256 && d.io.occupancy.getWidth == 9)
    val model=Array.fill(d.entries)(-1)
    for(i <- model.indices) {
      fill(i+1000); assert(n(d.selection)==(BigInt(1)<<i)); model(i)=i+1000
      d.clock.step(); idle(); assert(n(d.randomState)==seed,"free inserts must not advance LFSR")
    }
    val slots=scala.collection.mutable.ArrayBuffer.empty[Int]
    for(i <- 0 until 4096) {
      val r=n(d.randomState).toInt
      val f=(r & 255) ^ (r >> 8)
      val expected=f^(f>>3)
      fill(i+2000); assert(n(d.selection)==(BigInt(1)<<expected)); slots+=expected
      model(expected)=i+2000; d.clock.step(); idle()
    }
    assert(slots.toSet == model.indices.toSet && slots.sliding(2).count(x=>x(0)==x(1)) < 64,
      s"random victim distribution distinct=${slots.distinct.size}")
    for(pa <- model) assert(query(pa) && query(pa,1))
    val state=n(d.randomState);fill(model(0));d.io.dropped.expect(true.B);d.clock.step();idle()
    assert(n(d.randomState)==state,"duplicates must not advance LFSR")
    d.io.remove(0).valid.poke(true.B); d.io.remove(0).bits.poke(model(5).U)
    assert(!query(model(5)),"clear precedes lookup")
    fill(9000);assert(n(d.selection)==(BigInt(1)<<5));d.clock.step();idle()
    assert(n(d.randomState)==state && query(9000),"same-cycle clear slot beats random victim")
    model(5)=9000
    val invalid=Seq(0x07,0x15,0x09,0x0a,0x05,0x06,0x17,0x16)
    val other=Seq(0x00,0x01,0x02,0x03,0x04,0x08,0x11,0x12,0x13,0x14,0x0b,0x0c,0x10)
    for(op <- other) {
      snoop(9000,op);assert(query(9000));d.clock.step();idle();assert(query(9000))
    }
    for(op <- invalid) {
      fill(9000); d.clock.step(); idle(); snoop(9000,op)
      assert(!query(9000)); fill(9000); d.io.dropped.expect(true.B);d.clock.step();idle()
      assert(!query(9000)); fill(9000);d.clock.step();idle();assert(query(9000))
    }
    // Lookup never consumes or changes a row.
    for(_ <- 0 until 20) { assert(query(9000));d.clock.step() }
    d.io.occupancy.expect(d.entries.U)
    println(s"HISTORY_STORAGE_PASS entries=${d.entries} folded-victims=${slots.size} distinct=${slots.distinct.size} invalid-first duplicate clear-query clear-fill snoop-classification nonconsuming")
  }
}
