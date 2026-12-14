package oceanus

import chisel3._
import chisel3.util._
import chisel3.simulator.{ChiselSim, HasSimulator}
import oceanus.compactchi.FlitREQ
import oceanus.l2._
import oceanus.l2.L2Common.arb
import org.chipsalliance.cde.config.Parameters
import utility._

/** The production gate and arbiters, with a real history table and a controlled
  * allocator sink. No pokes/forces into production registers or ready signals.
  */
class PrefetchAdmissionTop(implicit val p: Parameters) extends Module with HasL2Params {
  val io = IO(new Bundle {
    val remote = Flipped(Decoupled(new FlitREQ))
    val pf = Flipped(Vec(3, Decoupled(new FlitREQ)))
    val mixed = Decoupled(new FlitREQ)
    val fill = Flipped(Decoupled(UInt(42.W)))
    val clear = Flipped(Valid(UInt(42.W)))
    val q = Output(Bool())
    val h = Output(Bool())
    val e = Output(Bool())
  })
  val history = Module(new L2PrefetchBuffer(paramL2.prefetchBufferEntries, 1, 1))
  val gate = Module(new L2PrefetchAdmission)
  arb(io.pf.toSeq, gate.io.in)
  arb(Seq(io.remote, gate.io.out), io.mixed)
  history.io.lookup(0) := gate.io.lookup
  gate.io.hit := history.io.hit(0)
  history.io.fill <> io.fill
  history.io.remove(0) := io.clear
  history.io.rxsnp := 0.U.asTypeOf(history.io.rxsnp)
  io.q := gate.io.in.fire
  io.h := gate.io.filtered
  io.e := gate.io.out.fire
  XSLog.collect(0.U(64.W), false.B, false.B, false.B)
}

object TestTop_L2PrefetchAdmission extends App with ChiselSim {
  Constantin.init(false)
  val filtering = !args.contains("--filter-off")
  implicit val simulator: HasSimulator = PFSimulator.bounded
  simulate(new PrefetchAdmissionTop()(PrefetchBufferTestParams(filtering))) { d =>
    def b(x: Bool): Boolean = x.peek().litToBoolean
    def n(x: UInt): BigInt = x.peek().litValue
    d.io.remote.valid.poke(false.B)
    d.io.remote.bits.poke(0.U.asTypeOf(d.io.remote.bits))
    d.io.pf.foreach { x => x.valid.poke(false.B); x.bits.poke(0.U.asTypeOf(x.bits)) }
    d.io.mixed.ready.poke(false.B)
    d.io.clear.valid.poke(false.B); d.io.clear.bits.poke(0.U)
    d.io.fill.valid.poke(false.B); d.io.fill.bits.poke(0.U)
    d.reset.poke(true.B); d.clock.step(4); d.reset.poke(false.B)
    val base = 0x10000
    // Demand and all three prefetch routes address a resident history record.
    d.io.fill.valid.poke(true.B); d.io.fill.bits.poke((base >> 6).U)
    d.clock.step(); d.io.fill.valid.poke(false.B)
    var q = 0; var h = 0; var e = 0; var simultaneous = 0
    for (miss <- Seq(false, true); remote <- Seq(false, true);
         ready <- Seq(false, true); mask <- 0 until 8; repeat <- 0 until 4) {
      d.io.remote.valid.poke(remote.B); d.io.remote.bits.Addr.poke(base.U)
      d.io.mixed.ready.poke(ready.B)
      d.io.pf.zipWithIndex.foreach { case (x, i) =>
        x.valid.poke(((mask & (1 << i)) != 0).B)
        x.bits.Addr.poke((base + (if (miss) 64 else 0)).U)
        x.bits.TxnID.poke((i + 1).U)
      }
      val chosen = (0 until 3).find(i => (mask & (1 << i)) != 0)
      val hit = filtering && !miss && chosen.nonEmpty
      val admitted = chosen.nonEmpty && !hit && !remote && ready
      d.io.remote.ready.expect(ready.B)
      d.io.mixed.valid.expect((remote || (chosen.nonEmpty && !hit)).B)
      d.io.h.expect(hit.B); d.io.e.expect(admitted.B)
      d.io.q.expect((hit || admitted).B)
      d.io.pf.zipWithIndex.foreach { case (x, i) =>
        assert((b(x.valid) && b(x.ready)) == (chosen.contains(i) && (hit || admitted)))
      }
      if (remote) assert(n(d.io.mixed.bits.Addr) == base)
      else if (admitted) assert(n(d.io.mixed.bits.TxnID) == chosen.get + 1)
      if (b(d.io.q)) q += 1
      if (b(d.io.h)) h += 1
      if (b(d.io.e)) e += 1
      if (hit && remote && ready) simultaneous += 1
      assert(q == h + e)
      d.clock.step()
    }
    // Clear suppresses OLD lookup and fill on the same edge. A fresh fill
    // after that edge may recreate the row; lookup never consumes the row.
    d.io.remote.valid.poke(false.B); d.io.mixed.ready.poke(false.B)
    d.io.pf.foreach(_.valid.poke(false.B)); d.io.pf(0).valid.poke(true.B)
    d.io.pf(0).bits.Addr.poke(base.U)
    d.io.clear.valid.poke(true.B); d.io.clear.bits.poke((base >> 6).U)
    d.io.fill.valid.poke(true.B); d.io.fill.bits.poke((base >> 6).U)
    d.io.h.expect(false.B); d.io.q.expect(false.B); d.clock.step()
    d.io.clear.valid.poke(false.B); d.io.fill.valid.poke(false.B)
    d.io.h.expect(false.B); d.clock.step()
    d.io.fill.valid.poke(true.B); d.clock.step(); d.io.fill.valid.poke(false.B)
    d.io.h.expect(filtering.B)
    assert(!filtering || simultaneous > 0)
    println(s"ADMISSION_PASS filter=$filtering Q=$q H=$h E=$e simultaneous=$simultaneous priorities miss-backpressure clear-lookup-fill")
  }
}
