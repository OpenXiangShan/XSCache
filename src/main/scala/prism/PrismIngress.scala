package xscache.prism

import chisel3._
import chisel3.util._

class PrismDemand extends Bundle {
  val pc = UInt(64.W)
  val block = UInt(42.W)
  val hit = Bool()
  val useful = Bool()
  val fetch = Bool()
  val late = Bool()
}

object PrismDemand {
  def observe(valid: Bool, origin: PrismOrigin, block: UInt, hit: Bool,
              useful: Bool, late: Bool): ValidIO[PrismDemand] = {
    val result = Wire(Valid(new PrismDemand))
    result.valid := valid && origin.isLoad && origin.pcValid && origin.pc.orR && block.orR
    result.bits.pc := origin.pc
    result.bits.block := block
    result.bits.hit := hit
    result.bits.useful := hit && useful
    result.bits.fetch := origin.isFetch
    result.bits.late := late
    result
  }
}

class PrismObservedEvent extends Bundle {
  val event = new PrismEvent
  val sample = new PrismDemandSample
  val fetch = Bool()
  val late = Bool()
}

/** Two capture ports share the eight entries of a bank's observation FIFO. */
class PrismDemandQueue(depth: Int) extends Module {
  require(isPow2(depth) && depth >= 2)
  val io = IO(new Bundle {
    val in = Flipped(Vec(2, Valid(new PrismObservedEvent)))
    val out = Decoupled(new PrismObservedEvent)
    val accepted = Output(UInt(2.W))
    val dropped = Output(UInt(2.W))
  })
  val entries = Reg(Vec(depth, new PrismObservedEvent))
  val head = RegInit(0.U(log2Ceil(depth).W))
  val tail = RegInit(0.U(log2Ceil(depth).W))
  val count = RegInit(0.U(log2Ceil(depth + 1).W))
  val first = io.in(0).valid && count < depth.U
  val second = io.in(1).valid && count +& first.asUInt < depth.U
  val accepted = first.asUInt +& second.asUInt
  io.out.valid := count.orR
  io.out.bits := entries(head)
  io.accepted := accepted
  io.dropped := PopCount(io.in.map(_.valid)) - accepted
  when(first) { entries(tail) := io.in(0).bits }
  when(second) { entries((tail + first.asUInt)(log2Ceil(depth) - 1, 0)) := io.in(1).bits }
  tail := tail + accepted
  when(io.out.fire) { head := head + 1.U }
  count := count + accepted - io.out.fire.asUInt
}

/** Observation never backpressures the demand cache. Overflow is accounted for at capture. */
class PrismIngress(depth: Int = 8, trace: Boolean = false) extends Module {
  require(depth > 0)
  val io = IO(new Bundle {
    val demand = Flipped(Vec(4, Valid(new PrismDemand)))
    val mergedDemand = Flipped(Vec(4, Valid(new PrismDemand)))
    val eviction = Flipped(Vec(4, Valid(UInt(42.W))))
    val llcLoad = Input(Vec(4, Bool()))
    val llcHit = Input(Vec(4, Bool()))
    val capture = Input(Bool())
    val resetFilter = Input(Bool())
    val startSampling = Input(Bool())
    val startBefore = Input(Bool())
    val samplingStart = Decoupled(UInt(64.W))
    val empty = Output(Bool())
    val event = Decoupled(new PrismObservedEvent)
    val clearFilterThrough = Valid(UInt(64.W))
    val demandDropped = Output(UInt(4.W))
    val evictionDropped = Output(UInt(3.W))
    val demandAccepted = Output(UInt(4.W))
  })

  val cycle = RegInit(0.U(60.W))
  cycle := cycle + 1.U
  val startPending = RegInit(false.B)
  val startCutoff = Reg(UInt(64.W))
  when(io.samplingStart.fire) { startPending := false.B }
  when(io.startSampling) {
    assert(!startPending || io.samplingStart.fire, "PRISM sampling cutoff must be consumed before another start")
    startPending := true.B
    startCutoff := Cat(Mux(io.startBefore, cycle - 1.U, cycle), 15.U(4.W))
  }
  val llcLoads = RegInit(0.U(64.W))
  val llcHits = RegInit(0.U(64.W))
  val nextLoads = llcLoads + PopCount(io.llcLoad)
  val nextHits = llcHits + PopCount(io.llcHit)
  llcLoads := nextLoads
  llcHits := nextHits
  for (bank <- 0 until 4) assert(!io.llcHit(bank) || io.llcLoad(bank))

  val demandQueues = Seq.fill(4)(Module(new PrismDemandQueue(depth)))
  val evictionQueues = Seq.fill(4)(Module(new Queue(new PrismObservedEvent, depth)))
  val evictionDrops = Wire(Vec(4, Bool()))
  val diagnostic = new PrismTrace(trace)
  for (bank <- 0 until 4) {
    for ((source, slot) <- Seq(io.demand(bank), io.mergedDemand(bank)).zipWithIndex) {
      val demand = demandQueues(bank).io.in(slot)
      demand.valid := source.valid && io.capture
      demand.bits := 0.U.asTypeOf(demand.bits)
      demand.bits.event.pc := source.bits.pc
      demand.bits.event.block := source.bits.block
      demand.bits.event.hit := source.bits.hit
      demand.bits.event.useful := source.bits.useful
      demand.bits.event.sequence := Cat(cycle, (bank * 4 + slot).U(4.W))
      demand.bits.sample.useful := source.bits.useful
      demand.bits.sample.llcLoadPrefix := nextLoads
      demand.bits.sample.llcHitPrefix := nextHits
      demand.bits.fetch := source.bits.fetch
      demand.bits.late := source.bits.late
      when(demand.valid) { assert(demand.bits.event.pc.orR && demand.bits.event.block.orR) }
      val earlier = if (slot == 0) 0.U else demandQueues(bank).io.in(0).valid.asUInt
      diagnostic("observe", source.valid, "bank" -> bank.U, "slot" -> slot.U,
        "seq" -> demand.bits.event.sequence, "pc" -> source.bits.pc, "block" -> source.bits.block,
        "hit" -> source.bits.hit, "useful" -> source.bits.useful, "fetch" -> source.bits.fetch,
        "late" -> source.bits.late, "capture" -> io.capture,
        "accepted" -> (demand.valid && demandQueues(bank).io.accepted > earlier),
        "loads" -> nextLoads, "hits" -> nextHits)
    }

    val eviction = evictionQueues(bank).io.enq
    eviction.valid := io.eviction(bank).valid && io.capture
    eviction.bits := 0.U.asTypeOf(eviction.bits)
    eviction.bits.event.block := io.eviction(bank).bits
    eviction.bits.event.eviction := true.B
    eviction.bits.event.sequence := Cat(cycle, (bank * 4 + 2).U(4.W))
    evictionDrops(bank) := eviction.valid && !eviction.ready
    diagnostic("observe_eviction", io.eviction(bank).valid, "bank" -> bank.U,
      "seq" -> eviction.bits.event.sequence, "block" -> io.eviction(bank).bits,
      "capture" -> io.capture, "accepted" -> eviction.fire)
  }

  val heads = (0 until 4).flatMap(bank => Seq(demandQueues(bank).io.out, evictionQueues(bank).io.deq))
  val oldest = heads.zipWithIndex.map { case (head, index) =>
    (head.valid, head.bits.event.sequence, index.U(3.W))
  }.reduceLeft { (left: (Bool, UInt, UInt), right: (Bool, UInt, UInt)) =>
    val selectB = right._1 && (!left._1 || (right._2 - left._2).asSInt < 0.S)
    (left._1 || right._1, Mux(selectB, right._2, left._2), Mux(selectB, right._3, left._3))
  }
  val olderEvent = oldest._1 && (oldest._2 - startCutoff).asSInt <= 0.S
  val controlNext = startPending && !olderEvent
  io.samplingStart.valid := controlNext
  io.samplingStart.bits := startCutoff
  io.empty := !oldest._1 && !startPending
  io.event.valid := oldest._1 && !controlNext
  io.event.bits := Mux1H(heads.indices.map(index => (oldest._3 === index.U) -> heads(index).bits))
  heads.zipWithIndex.foreach { case (head, index) =>
    head.ready := io.event.ready && !controlNext && oldest._3 === index.U
  }

  val lastDroppedBank = PriorityEncoder(Reverse(evictionDrops.asUInt))
  val lastDroppedSlot = ((3.U - lastDroppedBank) << 2) | 2.U
  io.clearFilterThrough.valid := evictionDrops.asUInt.orR || io.resetFilter
  io.clearFilterThrough.bits := Cat(cycle, Mux(io.resetFilter, 15.U(4.W), lastDroppedSlot(3, 0)))
  io.demandDropped := demandQueues.map(_.io.dropped).reduce(_ +& _)
  io.evictionDropped := PopCount(evictionDrops)
  io.demandAccepted := demandQueues.map(_.io.accepted).reduce(_ +& _)
  diagnostic("llc_load", io.llcLoad.asUInt.orR, "loads" -> io.llcLoad.asUInt,
    "hits" -> io.llcHit.asUInt, "loadPrefix" -> nextLoads, "hitPrefix" -> nextHits)
  diagnostic("filter_clear", io.clearFilterThrough.valid, "cutoff" -> io.clearFilterThrough.bits)
}
