package xscache.coupledL2.prefetch.compoundBop

import chisel3._
import chisel3.simulator.scalatest.ChiselSim
import org.chipsalliance.cde.config.{Config, Parameters}
import org.scalatest.flatspec.AnyFlatSpec
import utility.{PerfCounterOptions, PerfCounterOptionsKey, XSPerfLevel}

object CompoundBOPUnitTestParams {
  def fourOffsets: CompoundBOPParameters = CompoundBOPParameters(
    vbop = CompoundBOPDomainParameters(Seq(1, 5, -8), 1, 0, useDelayOut = true),
    pbop = CompoundBOPDomainParameters(Seq(-1), 1, 0, useDelayOut = false),
    bankNum = 4,
    maxTestNum = 2,
    teacherTestQueueEntries = 4,
    rrTableEntries = 16,
    rrTagBits = 4,
    roundMax = 2,
    scoreMax = 1,
    fallbackBadScore = 0
  )

  def fiveOffsets: CompoundBOPParameters = CompoundBOPParameters(
    vbop = CompoundBOPDomainParameters(Seq(1, 5, -8), 1, 0, useDelayOut = true),
    pbop = CompoundBOPDomainParameters(Seq(-1, -2), 1, 0, useDelayOut = false),
    bankNum = 4,
    maxTestNum = 2,
    teacherTestQueueEntries = 4,
    rrTableEntries = 16,
    rrTagBits = 4,
    roundMax = 2,
    scoreMax = 24,
    fallbackBadScore = 0
  )

  def pressure: CompoundBOPParameters = CompoundBOPParameters(
    vbop = CompoundBOPDomainParameters(Seq(1, 5, 9, 13, -8), 1, 0, useDelayOut = true),
    pbop = CompoundBOPDomainParameters(Seq(-1, -2, -3, -4), 1, 0, useDelayOut = false),
    bankNum = 4,
    maxTestNum = 2,
    teacherTestQueueEntries = 4,
    rrTableEntries = 16,
    rrTagBits = 4,
    roundMax = 1,
    scoreMax = 24,
    fallbackBadScore = 0
  )
}

class TeacherTestQueueTest extends AnyFlatSpec with ChiselSim {
  behavior of "TeacherTestQueue"

  it should "preserve order across bypass, conflict deferral, and atomic backpressure" in {
    val params = CompoundBOPUnitTestParams.fourOffsets
    val addrBits = 32

    simulate(new TeacherTestQueue(params, addrBits)) { dut =>
      def driveBatch(valid: Boolean, values: Seq[(Int, Int)]): Unit = {
        dut.io.enq.valid.poke(valid.B)
        dut.io.enq.bits.count.poke(values.size.U)
        for (lane <- 0 until params.maxTestNum) {
          val (addr, ptr) = values.lift(lane).getOrElse((0, 0))
          dut.io.enq.bits.tests(lane).addr.poke(addr.U)
          dut.io.enq.bits.tests(lane).ptr.poke(ptr.U)
        }
      }

      def expectHead(values: Seq[(Int, Int)]): Unit = {
        for (lane <- 0 until params.maxTestNum) {
          dut.io.deq(lane).valid.expect((lane < values.size).B)
          values.lift(lane).foreach { case (addr, ptr) =>
            dut.io.deq(lane).bits.addr.expect(addr.U)
            dut.io.deq(lane).bits.ptr.expect(ptr.U)
          }
        }
      }

      dut.reset.poke(true.B)
      driveBatch(valid = false, Seq.empty)
      dut.io.popCount.poke(0.U)
      dut.clock.step(2)
      dut.reset.poke(false.B)

      // An invalid input does not constrain the unused payload.
      dut.io.enq.valid.poke(false.B)
      dut.io.enq.bits.count.poke(3.U)
      dut.clock.step()

      // An empty queue exposes the current batch directly. A fully accepted batch leaves no stored entry.
      driveBatch(valid = true, Seq(10 -> 0, 20 -> 1))
      dut.io.popCount.poke(2.U)
      dut.io.enq.ready.expect(true.B)
      expectHead(Seq(10 -> 0, 20 -> 1))
      dut.clock.step()
      driveBatch(valid = false, Seq.empty)
      dut.io.popCount.poke(0.U)
      dut.io.count.expect(0.U)

      // A partially accepted bypass stores the unissued suffix exactly once.
      driveBatch(valid = true, Seq(10 -> 0, 20 -> 1))
      dut.io.popCount.poke(1.U)
      dut.io.enq.ready.expect(true.B)
      dut.clock.step()
      driveBatch(valid = false, Seq.empty)
      dut.io.popCount.poke(0.U)
      dut.io.count.expect(1.U)
      expectHead(Seq(20 -> 1))

      // New tests append behind stored tests and never become visible in front of them.
      driveBatch(valid = true, Seq(30 -> 2, 40 -> 3))
      dut.io.popCount.poke(0.U)
      dut.io.enq.ready.expect(true.B)
      expectHead(Seq(20 -> 1))
      dut.clock.step()
      driveBatch(valid = false, Seq.empty)
      dut.io.count.expect(3.U)
      expectHead(Seq(20 -> 1, 30 -> 2))

      // Two dequeues release space for two enqueues on the same edge while preserving order.
      driveBatch(valid = true, Seq(50 -> 0, 60 -> 1))
      dut.io.popCount.poke(2.U)
      dut.io.enq.ready.expect(true.B)
      dut.clock.step()
      driveBatch(valid = false, Seq.empty)
      dut.io.popCount.poke(0.U)
      dut.io.count.expect(3.U)
      expectHead(Seq(40 -> 3, 50 -> 0))

      // Fill the FIFO, then verify that one freed entry cannot accept an atomic two-test batch.
      driveBatch(valid = true, Seq(70 -> 2))
      dut.io.popCount.poke(0.U)
      dut.io.enq.ready.expect(true.B)
      dut.clock.step()
      dut.io.count.expect(4.U)
      driveBatch(valid = true, Seq(80 -> 3, 90 -> 0))
      dut.io.popCount.poke(1.U)
      dut.io.enq.ready.expect(false.B)
      dut.clock.step()
      dut.io.count.expect(3.U)
      expectHead(Seq(50 -> 0, 60 -> 1))

      // A second dequeue creates enough room, so the held batch commits without losing or duplicating a test.
      dut.io.popCount.poke(1.U)
      dut.io.enq.ready.expect(true.B)
      dut.clock.step()
      driveBatch(valid = false, Seq.empty)
      dut.io.popCount.poke(0.U)
      dut.io.count.expect(4.U)
      expectHead(Seq(60 -> 1, 70 -> 2))

      dut.io.popCount.poke(2.U)
      dut.clock.step()
      dut.io.popCount.poke(0.U)
      dut.io.count.expect(2.U)
      expectHead(Seq(80 -> 3, 90 -> 0))
    }
  }

  it should "retain every entry with one issue lane and the default four-entry depth" in {
    val params = CompoundBOPUnitTestParams.fourOffsets.copy(maxTestNum = 1, teacherTestQueueEntries = 4)
    val addrBits = 32

    simulate(new TeacherTestQueue(params, addrBits)) { dut =>
      def drive(valid: Boolean, addr: Int): Unit = {
        dut.io.enq.valid.poke(valid.B)
        dut.io.enq.bits.count.poke(valid.B)
        dut.io.enq.bits.tests(0).addr.poke(addr.U)
        dut.io.enq.bits.tests(0).ptr.poke(0.U)
      }

      dut.reset.poke(true.B)
      drive(valid = false, 0)
      dut.io.popCount.poke(0.U)
      dut.clock.step(2)
      dut.reset.poke(false.B)

      Seq(10, 20, 30).foreach { addr =>
        drive(valid = true, addr)
        dut.io.popCount.poke(0.U)
        dut.io.enq.ready.expect(true.B)
        dut.clock.step()
      }

      drive(valid = false, 0)
      Seq(10, 20, 30).foreach { addr =>
        dut.io.deq(0).valid.expect(true.B)
        dut.io.deq(0).bits.addr.expect(addr.U)
        dut.io.popCount.poke(1.U)
        dut.clock.step()
      }
      dut.io.popCount.poke(0.U)
      dut.io.count.expect(0.U)
      dut.io.deq(0).valid.expect(false.B)
    }
  }

  it should "elaborate non-power-of-two queue depths" in {
    val addrBits = 32
    val configurations = Seq(
      CompoundBOPUnitTestParams.fourOffsets.copy(maxTestNum = 1, teacherTestQueueEntries = 5),
      CompoundBOPUnitTestParams.fourOffsets.copy(maxTestNum = 2, teacherTestQueueEntries = 9)
    )

    configurations.foreach { params =>
      simulate(new TeacherTestQueue(params, addrBits)) { dut =>
        dut.reset.poke(true.B)
        dut.io.enq.valid.poke(false.B)
        dut.io.enq.bits.count.poke(0.U)
        dut.io.enq.bits.tests.foreach { test =>
          test.addr.poke(0.U)
          test.ptr.poke(0.U)
        }
        dut.io.popCount.poke(0.U)
        dut.clock.step(2)
        dut.reset.poke(false.B)
        dut.io.count.expect(0.U)
      }
    }
  }

  behavior of "TeacherScoreTable"

  private case class PendingResponse(dueCycle: Int, lane: Int, addr: BigInt, ptr: Int, hit: Boolean)

  private def perfParameters: Parameters = new Config((_, _, _) => {
    case PerfCounterOptionsKey => PerfCounterOptions(false, false, XSPerfLevel.VERBOSE, 0)
  })

  it should "score responses on their original RR lane and include the final response in the winner" in {
    val params = CompoundBOPUnitTestParams.fourOffsets
    val addrBits = 32
    implicit val p: Parameters = perfParameters

    simulate(new TeacherScoreTable(params, addrBits, offsetBits = 6)) { dut =>
      var cycle = 0
      var pending = Vector.empty[PendingResponse]
      var issuedPtrs = Vector.empty[Int]
      var trainCommits = 0
      var roundEnds = 0

      def driveResponses(): Unit = {
        for (lane <- 0 until params.maxTestNum) {
          pending.find(response => response.dueCycle == cycle && response.lane == lane) match {
            case Some(response) =>
              dut.io.testResp(lane).valid.poke(true.B)
              dut.io.testResp(lane).bits.lookup.addr.poke(response.addr.U)
              dut.io.testResp(lane).bits.lookup.ptr.poke(response.ptr.U)
              dut.io.testResp(lane).bits.hit.poke(response.hit.B)
            case None =>
              dut.io.testResp(lane).valid.poke(false.B)
              dut.io.testResp(lane).bits.lookup.addr.poke(0.U)
              dut.io.testResp(lane).bits.lookup.ptr.poke(0.U)
              dut.io.testResp(lane).bits.hit.poke(false.B)
          }
        }
      }

      dut.reset.poke(true.B)
      dut.io.req.valid.poke(false.B)
      dut.io.req.bits.poke(0x1000.U)
      dut.io.clear.poke(false.B)
      dut.io.testReq.foreach(_.ready.poke(true.B))
      driveResponses()
      dut.clock.step(2)
      dut.reset.poke(false.B)
      dut.io.req.valid.poke(true.B)

      while (!dut.io.phaseDone.peek().litToBoolean && cycle < 30) {
        driveResponses()
        val dueNow = pending.filter(_.dueCycle == cycle)
        val issuedNow = (0 until params.maxTestNum).flatMap { lane =>
          if (dut.io.testReq(lane).valid.peek().litToBoolean && dut.io.testReq(lane).ready.peek().litToBoolean) {
            val addr = dut.io.testReq(lane).bits.addr.peek().litValue
            val ptr = dut.io.testReq(lane).bits.ptr.peek().litValue.toInt
            issuedPtrs :+= ptr
            Some(PendingResponse(cycle + 2, lane, addr, ptr, hit = ptr == 3))
          } else {
            None
          }
        }
        if (dut.io.req.valid.peek().litToBoolean && dut.io.req.ready.peek().litToBoolean) {
          trainCommits += 1
          if (dut.io.roundEnd.peek().litToBoolean) {
            roundEnds += 1
          }
        }
        dut.clock.step()
        pending = pending.filterNot(dueNow.contains) ++ issuedNow
        cycle += 1
      }

      assert(cycle < 30, "Teacher did not finish its one-round phase")
      assert(trainCommits == 2, s"four offsets with maxTestNum=2 should use two trains, saw $trainCommits")
      assert(roundEnds == 1)
      assert(issuedPtrs == Vector(0, 1, 2, 3), s"RR issue order changed: $issuedPtrs")
      dut.io.idle.expect(true.B)
      dut.io.winners(0).valid.expect(false.B)
      dut.io.winners(1).valid.expect(true.B)
      dut.io.winners(1).offset.expect((-1).S)
      dut.io.winners(1).score.expect(1.U)
      dut.io.fallback.valid.expect(true.B)
      dut.io.fallback.offset.expect((-1).S)
    }
  }

  it should "use three trains per five-offset round and reject a held train only while draining" in {
    val params = CompoundBOPUnitTestParams.fiveOffsets
    val addrBits = 32
    implicit val p: Parameters = perfParameters

    simulate(new TeacherScoreTable(params, addrBits, offsetBits = 6)) { dut =>
      var cycle = 0
      var pending = Vector.empty[PendingResponse]
      var issuedPtrs = Vector.empty[Int]
      var commitsInRound = 0
      var commitsPerRound = Vector.empty[Int]
      var drainRejectCycles = 0

      def driveResponses(): Unit = {
        for (lane <- 0 until params.maxTestNum) {
          pending.find(response => response.dueCycle == cycle && response.lane == lane) match {
            case Some(response) =>
              dut.io.testResp(lane).valid.poke(true.B)
              dut.io.testResp(lane).bits.lookup.addr.poke(response.addr.U)
              dut.io.testResp(lane).bits.lookup.ptr.poke(response.ptr.U)
              dut.io.testResp(lane).bits.hit.poke(true.B)
            case None =>
              dut.io.testResp(lane).valid.poke(false.B)
              dut.io.testResp(lane).bits.lookup.addr.poke(0.U)
              dut.io.testResp(lane).bits.lookup.ptr.poke(0.U)
              dut.io.testResp(lane).bits.hit.poke(false.B)
          }
        }
      }

      dut.reset.poke(true.B)
      dut.io.req.valid.poke(false.B)
      dut.io.req.bits.poke(0x2000.U)
      dut.io.clear.poke(false.B)
      dut.io.testReq.foreach(_.ready.poke(true.B))
      driveResponses()
      dut.clock.step(2)
      dut.reset.poke(false.B)
      dut.io.req.valid.poke(true.B)

      while (!dut.io.phaseDone.peek().litToBoolean && cycle < 60) {
        driveResponses()
        val dueNow = pending.filter(_.dueCycle == cycle)
        val issuedNow = (0 until params.maxTestNum).flatMap { lane =>
          if (dut.io.testReq(lane).valid.peek().litToBoolean && dut.io.testReq(lane).ready.peek().litToBoolean) {
            val addr = dut.io.testReq(lane).bits.addr.peek().litValue
            val ptr = dut.io.testReq(lane).bits.ptr.peek().litValue.toInt
            issuedPtrs :+= ptr
            Some(PendingResponse(cycle + 2, lane, addr, ptr, hit = true))
          } else {
            None
          }
        }
        val reqFire = dut.io.req.valid.peek().litToBoolean && dut.io.req.ready.peek().litToBoolean
        val roundDrain = dut.io.roundDrain.peek().litToBoolean
        if (roundDrain) {
          assert(!reqFire, "a train committed while the previous round was draining")
          drainRejectCycles += 1
        }
        if (reqFire) {
          commitsInRound += 1
          if (dut.io.roundEnd.peek().litToBoolean) {
            commitsPerRound :+= commitsInRound
            commitsInRound = 0
          }
        }
        dut.clock.step()
        pending = pending.filterNot(dueNow.contains) ++ issuedNow
        cycle += 1
      }

      assert(cycle < 60, "Teacher did not finish two rounds")
      assert(commitsPerRound == Vector(3, 3), s"unexpected train count per round: $commitsPerRound")
      assert(issuedPtrs == Vector(0, 1, 2, 3, 4, 0, 1, 2, 3, 4), s"test was lost or repeated: $issuedPtrs")
      assert(drainRejectCycles > 0, "the test did not exercise round-drain backpressure")
      dut.io.idle.expect(true.B)
    }
  }

  it should "backpressure an entire batch until the FIFO has room for every test" in {
    val params = CompoundBOPUnitTestParams.pressure
    val addrBits = 32
    implicit val p: Parameters = perfParameters

    simulate(new TeacherScoreTable(params, addrBits, offsetBits = 6)) { dut =>
      def noResponses(): Unit = {
        for (lane <- 0 until params.maxTestNum) {
          dut.io.testResp(lane).valid.poke(false.B)
          dut.io.testResp(lane).bits.lookup.addr.poke(0.U)
          dut.io.testResp(lane).bits.lookup.ptr.poke(0.U)
          dut.io.testResp(lane).bits.hit.poke(false.B)
        }
      }

      dut.reset.poke(true.B)
      dut.io.req.valid.poke(false.B)
      dut.io.req.bits.poke(0x1000.U)
      dut.io.clear.poke(false.B)
      dut.io.testReq.foreach(_.ready.poke(false.B))
      noResponses()
      dut.clock.step(2)
      dut.reset.poke(false.B)

      // Two batches fill the four-entry FIFO while RR is blocked.
      dut.io.req.valid.poke(true.B)
      dut.io.req.ready.expect(true.B)
      dut.clock.step()
      dut.io.req.ready.expect(true.B)
      dut.clock.step()

      // The third batch is held atomically. Freeing one entry is still insufficient for its two tests.
      dut.io.req.ready.expect(false.B)
      dut.io.testReq(0).ready.poke(true.B)
      dut.io.testReq(1).ready.poke(true.B)
      dut.io.testReq(0).valid.expect(true.B)
      dut.io.testReq(1).valid.expect(false.B)
      dut.io.req.ready.expect(false.B)
      dut.clock.step()

      // The next dequeue creates the second free entry. The same cycle accepts the complete held batch.
      dut.io.testReq(0).valid.expect(true.B)
      dut.io.testReq(0).bits.ptr.expect(1.U)
      dut.io.req.ready.expect(true.B)
      dut.clock.step()
    }
  }
}
