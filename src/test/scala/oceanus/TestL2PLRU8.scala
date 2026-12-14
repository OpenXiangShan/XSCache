package oceanus

import chisel3._
import chisel3.simulator.{ChiselSim, HasSimulator}
import oceanus.l2._
import org.chipsalliance.cde.config.Parameters
import utility.{Constantin, XSLog}
import xscache.oceanus.compactchi.{CCHIParameters, CCHIParametersKey}

// Reproduce the explicit upstream DRRIP setting and the DefaultConfig L2 geometry.
object TestL2PLRU8Elaboration extends App {
  Constantin.init(false)
  val enabled = !args.contains("--drrip")
  implicit val p: Parameters = PrefetchBufferTestParams(0).alterPartial {
    case L2ParamsKey => L2Params(ways = 8, sets = 1024, mshrSize = 32,
      enableDataECC = true, replacement = "drrip")
    case CCHIParametersKey => CCHIParameters(WayIndex_Width = 3)
  }
  val ports = new L2UpstreamTable(Seq(
    L2UpstreamTableEntry(L2UpstreamPortType.Type1, 0),
    L2UpstreamTableEntry(L2UpstreamPortType.Type1, 1),
    L2UpstreamTableEntry(L2UpstreamPortType.Type4, 4),
    L2UpstreamTableEntry(L2UpstreamPortType.Type4, 5)))
  val config = if (enabled) new L2Configuration(0, true, 0 until 4, upstream = ports,
    pfSrcID = 2, bopEnable = true, pfRecvEnable = true, pfCtrlEnable = true,
    pfTlbEnable = true, pfTrainEnable = true, vbopStubEnable = true, cdpStubEnable = true)
  else new L2Configuration(0, true, Seq(0), use8WayPLRU = false)
  class CheckedTop extends Module {
    val cache = Module(new L2Top(config))
    val io = IO(cache.io.cloneType)
    io <> cache.io
    XSLog.collect(0.U(64.W), false.B, false.B, false.B)
    cache.slices.foreach { slice =>
      val d = slice.directory
      require(d.useDRRIP == !enabled && d.originBits.isDefined == !enabled)
      require(d.replRegs.length == 1024 && d.replRegs.head.getWidth == (if (enabled) 7 else 16))
      require(d.paramL2.prefetchBufferEntries == 0 && slice.prefetchBuffer.isEmpty)
      require(slice.tshrs.forall(t => t.useDRRIP == !enabled &&
        t.vPipeEVT.paramL2.replacement == d.paramL2.replacement))
      println(s"L2_POLICY slice=${slice.sliceIdx} replacement=${d.paramL2.replacement} bits=${d.replBits} pfbuf=0")
    }
  }
  val fir = _root_.circt.stage.ChiselStage.emitCHIRRTL(new CheckedTop)
  val width = if (enabled) 7 else 16
  require(fir.contains(s"regreset replRegs : UInt<$width>[1024]"))
  println(s"L2_POLICY_PASS slices=${config.sliceNum} ways=8 sets=1024 bits=$width")
}

// Exercise the real directory, SRAM, arbitration, response and refill lock table.
object TestL2PLRU8 extends App with ChiselSim {
  Constantin.init(false)
  implicit val simulator: HasSimulator = PFSimulator.bounded
  val params = PrefetchBufferTestParams(0).alterPartial {
    case L2ParamsKey => L2Params(ways = 8, sets = 8, mshrSize = 16, replacement = "plru")
    case CCHIParametersKey => CCHIParameters(WayIndex_Width = 3)
    case L2SliceDirPlruProbeEnableKey => true
  }
  simulate(new Directory()(params)) { d =>
    val dbg = d.io.debugRetry.get
    val ent = d.io.evtRelTrain.get
    val req = d.io.toDir
    val rsp = d.io.fromDir
    def addr(tag: Int): UInt = (tag << 9).U
    def state = dbg.replRegs(0).peek().litValue.toInt
    def locks = dbg.blockRefillLocked(0).peek().litValue.toInt
    // Independent reference: each half has two pair bits and one direction bit.
    var expected = 0
    def touch(w: Int): Unit = {
      val half = (w / 4) * 3
      val path = Seq(6, half + 2, half + (w % 4) / 2)
      for ((bit, shift) <- path.zip(Seq(2, 1, 0))) {
        if (((w >> shift) & 1) == 0) expected |= 1 << bit
        else expected &= ~(1 << bit)
      }
      assert(state == expected, s"way=$w expected=$expected got=$state")
    }
    def victim: Int = {
      val h = expected >> 6
      val pair = (expected >> (3*h + 2)) & 1
      4*h + 2*pair + ((expected >> (3*h + pair)) & 1)
    }
    req.zipWithIndex.foreach { case (r, i) =>
      r.poke(0.U.asTypeOf(r))
      r.TSHRID.poke(i.U)
      d.io.tshrIdle(i).poke(false.B)
    }
    ent.poke(0.U.asTypeOf(ent))
    d.reset.poke(true.B)
    d.clock.step(3)
    d.reset.poke(false.B)
    d.clock.step(9)

    def reserve(id: Int, tag: Int, chosen: Int, actual: Int): Unit = {
      val before = locks
      val r = req(id)
      r.PADDR.poke(addr(tag))
      r.ReplRd.poke(true.B)
      rsp(id).ReplRdArbComp.expect(true.B)
      d.clock.step()
      r.ReplRd.poke(false.B)
      d.clock.step()
      dbg.replWay.expect(victim.U)
      dbg.chosenWay.expect(chosen.U)
      dbg.freeWayMaskS3.expect((255 ^ before).U)
      rsp(id).ReplRdResp.expect((actual >= 0).B)
      rsp(id).ReplRdRetryAck.expect((actual < 0).B)
      if (actual >= 0) {
        assert((before & (1 << actual)) == 0)
        rsp(id).REPL.way.expect(actual.U)
        d.clock.step()
        touch(actual)
        assert(locks == (before | (1 << actual)))
      } else {
        d.clock.step()
        assert(before == 255 && locks == before && state == expected)
      }
    }
    def fill(id: Int, tag: Int, w: Int): Unit = {
      val before = locks
      val r = req(id)
      r.PADDR.poke(addr(tag))
      r.WAY.poke(w.U)
      r.DirWb.poke(true.B)
      r.TAG_WEN.poke(true.B)
      r.META.state.poke(L2Directory.MetaState.S)
      r.META_WEN.state.poke(true.B)
      rsp(id).DirWbArbComp.expect(true.B)
      d.clock.step()
      r.DirWb.poke(false.B)
      assert(locks == before)
      d.clock.step()
      assert(locks == (before & ~(1 << w)) && state == expected)
    }
    for (w <- 0 until 8) {
      reserve(0, w+1, w, w)
      fill(0, w+1, w)
    }
    assert(victim == 0)
    val hits = Seq(0, 4, 2, 6, 1, 5, 3, 7, 4, 1, 0, 7, 2)
    def hitBurst(ways: Seq[Int], tagFor: Int => Int = _ + 1): Unit = {
      for (cycle <- 0 until ways.size + 2) {
        req(0).DirRd.poke((cycle < ways.size).B)
        if (cycle < ways.size) {
          req(0).PADDR.poke(addr(tagFor(ways(cycle))))
          rsp(0).DirRdArbComp.expect(true.B)
        }
        if (cycle >= 2) {
          rsp(0).DirRdResp.expect(true.B)
          rsp(0).META.hit.expect(true.B)
          rsp(0).META.way.expect(ways(cycle-2).U)
        }
        d.clock.step()
        if (cycle >= 2) touch(ways(cycle-2))
      }
    }
    hitBurst(hits)
    req(0).PADDR.poke(addr(99))
    req(0).DirRd.poke(true.B)
    d.clock.step()
    req(0).DirRd.poke(false.B)
    d.clock.step()
    rsp(0).META.hit.expect(false.B)
    d.clock.step()
    assert(state == expected)
    ent.valid.poke(true.B)
    ent.bits.way.poke(victim.U)
    d.clock.step()
    ent.valid.poke(false.B)
    assert(state == expected)
    req(0).DirRel.poke(true.B)
    req(0).WAY.poke(victim.U)
    rsp(0).DirRelArbComp.expect(true.B)
    d.clock.step()
    req(0).DirRel.poke(false.B)
    assert(state == expected)
    val order = (0 until 8).map { id =>
      val w = victim
      reserve(id, 20+id, w, w)
      w
    }
    assert(order.distinct.size == 8)
    reserve(8, 30, victim, -1)
    order.zipWithIndex.foreach { case (w, id) => fill(id, 20+id, w) }

    // Steer PLRU back to the locked victim by touching its siblings.
    val locked = victim
    reserve(0, 40, locked, locked)
    hitBurst(Seq(1, 2, 4).map(locked ^ _), w => 20 + order.indexOf(w))
    assert(victim == locked)
    val fallback = if (locked == 0) 1 else 0
    reserve(1, 41, locked, fallback)
    fill(0, 40, locked)
    fill(1, 41, fallback)

    // Leave invalid 2 locked, with valid 0 and invalid 3 both free.
    d.reset.poke(true.B)
    d.clock.step(3)
    d.reset.poke(false.B)
    d.clock.step(9)
    expected = 0
    for (w <- 0 until 2) {
      reserve(0, w+1, w, w)
      fill(0, w+1, w)
    }
    reserve(0, 3, 2, 2)
    reserve(1, 4, 2, 0)
    fill(0, 3, 2)
    fill(1, 4, 0)
    assert(locks == 0)
    println("L2_PLRU8_PASS hits=16 invalidPriority lockedInvalidFallback lockedPlruFallback fullSet allLockedRetry release entrance")
  }
}
