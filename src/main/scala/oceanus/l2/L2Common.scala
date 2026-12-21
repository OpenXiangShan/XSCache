package oceanus.l2

import chisel3._
import chisel3.util._
import oceanus.compactchi.CCHIComponent
import org.chipsalliance.cde.config.Parameters
import oceanus.compactchi.CCHIOpcode
import oceanus.compactchi.CCHIChannelType
import utility.ParallelOR
import utility.ParallelMux
import oceanus.chi.EnumCHIChannel.SNP
import utility.XSPerfAccumulate
import utility.XSPerfHistogram
import utility.{FastArbiter, FastArbiterBase, MaskToOH}

class HierarchicalFastArbiter[T <: Data](gen: T, n: Int, groupSize: Int = 8, rotateOnBlock: Boolean = false,
  optimization: Int = 2) extends FastArbiterBase[T](gen, n) {
  require(n > 0, "HierarchicalFastArbiter requires at least one requester")
  require(groupSize > 0, "HierarchicalFastArbiter groupSize must be positive")

  val groupCount = (n + groupSize - 1) / groupSize

  def parallelFirstOne(valids: UInt): (UInt, Bool) = L2Common.parallelFirstOne(valids)

  def choose(valids: UInt, upperMask: UInt): UInt = {
    val upper = valids & upperMask
    if (optimization >= 2) {
      val upperFirst = parallelFirstOne(upper)
      val wrapFirst = parallelFirstOne(valids)
      Mux(upperFirst._2, upperFirst._1, wrapFirst._1)
    } else {
      Mux(upper.orR, MaskToOH(upper), MaskToOH(valids))
    }
  }

  def nextUpper(chosen: UInt): UInt = {
    val width = chosen.getWidth
    val widened = Cat(0.U(1.W), chosen)
    val next = (~(widened - 1.U)) << 1
    next(width - 1, 0)
  }

  val topUpper = RegInit(0.U(groupCount.W))
  val localAdvance = Wire(Vec(groupCount, Bool()))

  val groups = (0 until groupCount).map { g =>
    val inputs = io.in.slice(g * groupSize, math.min((g + 1) * groupSize, n))
    val width = inputs.size
    val valids = VecInit(inputs.map(_.valid)).asUInt
    val upper = RegInit(0.U(width.W))
    val chosen = choose(valids, upper)
    val bits = Mux1H(chosen, inputs.map(_.bits))

    when(localAdvance(g)) {
      upper := nextUpper(chosen)
    }

    (inputs, valids, chosen, bits)
  }

  val groupValids = VecInit(groups.map(_._2.orR)).asUInt
  val outValid = groupValids.orR
  val advance = outValid && (io.out.ready || (rotateOnBlock.B && !io.out.ready))
  val topChosen = choose(groupValids, topUpper)

  groups.zipWithIndex.foreach { case ((_, _, chosen, _), g) =>
    localAdvance(g) := advance && topChosen(g)
  }

  when(advance) {
    topUpper := nextUpper(topChosen)
  }

  groups.zipWithIndex.foreach { case ((inputs, _, chosen, _), g) =>
    inputs.zipWithIndex.foreach { case (request, lane) =>
      request.ready := topChosen(g) && chosen(lane) && io.out.ready
    }
  }

  io.out.valid := outValid

  val selectedGroups = groups.zipWithIndex.map { case ((_, _, chosen, _), g) =>
    val width = chosen.getWidth
    val selected = chosen & Fill(width, topChosen(g))
    if (width == groupSize) selected else Cat(0.U((groupSize - width).W), selected)
  }
  val finalChosenOH = Cat(selectedGroups.reverse)(n - 1, 0)
  if (optimization == 0) {
    io.out.bits := Mux1H(topChosen, groups.map(_._4))
  } else {
    io.out.bits := Mux1H(finalChosenOH, io.in.map(_.bits))
  }
  io.chosenOH := finalChosenOH
  io.chosen := OHToUInt(io.chosenOH)
}

class CompressingQueue[T <: Data](gen: T, supportEject: Boolean = false) extends Module {
  val io = IO(new Bundle {
    val enq = Flipped(Decoupled(gen))
    val deq = Decoupled(gen)
    val eject = if (supportEject) Some(Input(Bool())) else None
  })

  val head = Reg(gen)
  val tail = Reg(gen)
  val headValid = RegInit(false.B)
  val tailValid = RegInit(false.B)

  // The registered head drives the consumer directly. Occupancy alone controls
  // enqueue readiness: neither downstream ready nor upstream valid crosses the FIFO.
  io.enq.ready := !tailValid
  io.deq.valid := headValid
  io.deq.bits := head

  val dropHead = io.deq.fire || io.eject.getOrElse(false.B)
  when (dropHead) {
    when (tailValid) {
      head := tail
      tailValid := false.B
    }.elsewhen (io.enq.fire) {
      head := io.enq.bits
    }.otherwise {
      headValid := false.B
    }
  }.elsewhen (io.enq.fire) {
    when (headValid) {
      tail := io.enq.bits
      tailValid := true.B
    }.otherwise {
      head := io.enq.bits
      headValid := true.B
    }
  }

  assert(!tailValid || headValid, "CompressingQueue tail valid without a valid head")
  assert(!io.eject.getOrElse(false.B) || (headValid && tailValid),
    "CompressingQueue ejection requires two valid entries")
}

object L2Common {

  def parallelFirstOne(valids: UInt): (UInt, Bool) = {
    val width = valids.getWidth
    var prefix = VecInit((0 until width).map(i => valids(i)))
    var distance = 1
    while (distance < width) {
      val previous = prefix
      prefix = VecInit((0 until width).map { i =>
        if (i >= distance) previous(i) | previous(i - distance) else previous(i)
      })
      distance <<= 1
    }
    val first = VecInit((0 until width).map { i =>
      if (i == 0) valids(0) else valids(i) && !prefix(i - 1)
    }).asUInt
    (first, prefix(width - 1))
  }

  def arb[T <: Bundle](in: Seq[DecoupledIO[T]], out: DecoupledIO[T], name: Option[String] = None): Unit = {
    val arb = Module(new Arbiter[T](chiselTypeOf(out.bits), in.size))
    if (name.nonEmpty) { arb.suggestName(s"${name.get}_arb") }
    for ((a, req) <- arb.io.in.zip(in)) { a <> req }
    out <> arb.io.out
  }

  def fastArb[T <: Bundle](in: Seq[DecoupledIO[T]], out: DecoupledIO[T], name: Option[String] = None, rotateOnBlock: Boolean = false): Unit = {
    val arb = Module(new FastArbiter[T](chiselTypeOf(out.bits), in.size, rotateOnBlock))
    if (name.nonEmpty) { arb.suggestName(s"${name.get}_arb") }
    for ((a, req) <- arb.io.in.zip(in)) { a <> req }
    out <> arb.io.out
  }

  def hierarchicalFastArb[T <: Bundle](in: Seq[DecoupledIO[T]], out: DecoupledIO[T], name: Option[String] = None,
    groupSize: Int = 8, rotateOnBlock: Boolean = false): Unit = {
    val arb = Module(new HierarchicalFastArbiter[T](chiselTypeOf(out.bits), in.size, groupSize, rotateOnBlock))
    if (name.nonEmpty) { arb.suggestName(s"${name.get}_arb") }
    for ((a, req) <- arb.io.in.zip(in)) { a <> req }
    out <> arb.io.out
  }
}

object FSMPerfHistogram {
  def apply(name: String, prev: Bool, next: Bool)(implicit p: Parameters): Unit = {
    val counter = RegInit(0.U(32.W))
    when (prev) {
      when (!next) {
        counter := 0.U
      }.otherwise {
        counter := counter + 1.U
      }
    }
    XSPerfAccumulate(name + "_total", prev)
    XSPerfHistogram(name, counter, prev && !next, 0, 40, 2, right_strict = true)
    XSPerfHistogram(name, counter, prev && !next, 40, 800, 40, left_strict = true)
  }
}

object FSMTransPerfHistogram {
  def apply(name: String, prev: Bool, next: Bool)(implicit p: Parameters): Unit = {
    val counter = RegInit(0.U(32.W))
    when (prev) {
      when (next) {
        counter := 0.U
      }.otherwise {
        counter := counter + 1.U
      }
    }
    XSPerfAccumulate(name + "_cnt", prev && next)
    XSPerfHistogram(name, counter, prev && next, 0, 40, 2, right_strict = true)
    XSPerfHistogram(name, counter, prev && next, 40, 800, 40, left_strict = true)
  }
}
// Phase 1b: keep only VPN while a request waits; the page offset comes from
// its PA at execution. This payload belongs to the REQ RBE entry, not p_rxreq.
class L2PrefetchTrainContext extends Bundle {
  val vpn = UInt(38.W)
  val reqSource = UInt(5.W)
  val trainEnable = Bool()
}

// One Queue entry owns both fields, including allocation/reuse and replay.
// Disabling the interface removes the context from the generated storage.
class L2BufferedREQ(val trainEnabled: Boolean)(implicit p: Parameters) extends Bundle {
  val req = new oceanus.compactchi.FlitREQStripped
  val train = if (trainEnabled) Some(new L2PrefetchTrainContext) else None
}

// coupledL2 PrefetchTrain.vaddr is block VA (VA[49:6]); reqSource is the
// MemReqSource enum, separate from directory pfSource. trainEnable carries
// PrefetchKey/needHint for future consumers and never gates the existing BOP.
class L2PrefetchTrain(val trainEnabled: Boolean)(implicit p: Parameters) extends Bundle {
  // Intent (3a): preserve opcode-derived permission and CCHI request identity
  // through the global event for reference VBOP's permission/source dedup key.
  private val cchi = p(xscache.oceanus.compactchi.CCHIParametersKey)
  val needT = if (trainEnabled) Some(Bool()) else None
  val sourceId = if (trainEnabled) Some(UInt((cchi.TxnID_Width + cchi.UpstreamNodeID_Width).W)) else None
  val paddr = UInt(p(L2ParamsKey).physicalAddrWidth.W)
  val vaddr = if (trainEnabled) Some(UInt(44.W)) else None
  val reqSource = if (trainEnabled) Some(UInt(5.W)) else None
  val trainEnable = if (trainEnabled) Some(Bool()) else None
}

// Intent (3a): VBOP and the remaining CDP stub share only a transport payload,
// independent of either algorithm implementation.
class L2PrefetchAlgorithmRequest(implicit val p: Parameters) extends Bundle {
  val paddr = UInt(p(L2ParamsKey).physicalAddrWidth.W)
  val depth = UInt(2.W)
}
