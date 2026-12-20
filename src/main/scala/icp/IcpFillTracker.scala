package xscache.icp

import chisel3._
import chisel3.util._

class IcpLocalToken extends Bundle {
  val source = UInt(3.W)
  val slot = UInt(2.W)
  val generation = UInt(8.W)
  val target = UInt(2.W)
  val context = UInt(8.W)
  val transaction = UInt(8.W)
}

class IcpFillTarget extends Bundle {
  val valid = Bool()
  val pcTag = UInt(10.W)
  val offset = UInt(6.W)
  val lgSize = UInt(2.W)
  val sizeValid = Bool()
  val demand = Bool()
}

class IcpTargetCapture(mshrs: Int) extends Bundle {
  val mshr = UInt(log2Ceil(mshrs).W)
  val generation = UInt(8.W)
  val allocate = Bool()
  val line = UInt(42.W)
  val context = UInt(8.W)
  val transaction = UInt(8.W)
  val target = new IcpFillTarget
}

class IcpCompletedFill(mshrs: Int) extends Bundle {
  val mshr = UInt(log2Ceil(mshrs).W)
  val generation = UInt(8.W)
  val line = UInt(42.W)
  val data = UInt(512.W)
  val usable = Bool()
}

class IcpFillDescriptor extends IcpFillTarget {
  val token = new IcpLocalToken
  val cancelled = Bool()
}

class IcpExtract extends Bundle {
  val token = new IcpLocalToken
  val contextId = UInt(3.W)
  val contextGeneration = UInt(8.W)
  val mask = UInt(64.W)
  val lgSize = UInt(2.W)
  val signed = Bool()
  val cancel = Bool()
}

class IcpExtractedValue extends Bundle {
  val token = new IcpLocalToken
  val contextId = UInt(3.W)
  val contextGeneration = UInt(8.W)
  val value = UInt(64.W)
  val valueValid = Bool()
  val last = Bool()
  val cancelled = Bool()
}

class IcpMshrTargets extends Bundle {
  val valid = Bool()
  val generation = UInt(8.W)
  val line = UInt(42.W)
  val context = UInt(8.W)
  val transaction = UInt(8.W)
  val count = UInt(3.W)
  val targets = Vec(4, new IcpFillTarget)
}

class IcpSavedFill extends Bundle {
  val valid = Bool()
  val generation = UInt(8.W)
  val context = UInt(8.W)
  val transaction = UInt(8.W)
  val data = UInt(512.W)
  val targets = Vec(4, new IcpFillTarget)
  val pending = UInt(4.W)
  val requested = UInt(4.W)
  val cancelled = Bool()
}

/** All cache data stays local until its four accepted targets have terminated. */
class IcpFillTracker(mshrs: Int, capturePorts: Int, fillPorts: Int, slots: Int, source: Int) extends Module {
  require(isPow2(mshrs) && mshrs >= 2 && slots >= 2 && slots <= 4 && fillPorts <= slots)
  val io = IO(new Bundle {
    val capture = Flipped(Vec(capturePorts, Valid(new IcpTargetCapture(mshrs))))
    val fill = Flipped(Vec(fillPorts, Valid(new IcpCompletedFill(mshrs))))
    val descriptor = Decoupled(new IcpFillDescriptor)
    val extract = Flipped(Decoupled(new IcpExtract))
    val value = Decoupled(new IcpExtractedValue)
    val flush = Input(Bool())
    val droppedTargets = Output(UInt(64.W))
    val droppedFills = Output(UInt(64.W))
  })
  val mshrTargets = RegInit(0.U.asTypeOf(Vec(mshrs, new IcpMshrTargets)))
  val saved = RegInit(0.U.asTypeOf(Vec(slots, new IcpSavedFill)))
  val targetDropCount = RegInit(0.U(64.W))
  val fillDropCount = RegInit(0.U(64.W))
  io.droppedTargets := targetDropCount
  io.droppedFills := fillDropCount

  var updatedTargets = mshrTargets
  val targetDrops = Wire(Vec(capturePorts, Bool()))
  for (port <- 0 until capturePorts) {
    val capture = io.capture(port)
    val next = WireInit(updatedTargets)
    val old = updatedTargets(capture.bits.mshr)
    val matching = old.valid && old.generation === capture.bits.generation && old.line === capture.bits.line &&
      old.context === capture.bits.context && old.transaction === capture.bits.transaction
    val count = Mux(capture.bits.allocate, 0.U, old.count)
    val accept = capture.valid && !io.flush && (capture.bits.allocate || matching)
    val add = accept && capture.bits.target.valid && count < 4.U
    targetDrops(port) := capture.valid && capture.bits.target.valid && !io.flush &&
      (!(capture.bits.allocate || matching) || count === 4.U)
    when(accept) {
      when(capture.bits.allocate) {
        next(capture.bits.mshr) := 0.U.asTypeOf(new IcpMshrTargets)
        next(capture.bits.mshr).valid := true.B
        next(capture.bits.mshr).generation := capture.bits.generation
        next(capture.bits.mshr).line := capture.bits.line
        next(capture.bits.mshr).context := capture.bits.context
        next(capture.bits.mshr).transaction := capture.bits.transaction
      }
      when(add) {
        next(capture.bits.mshr).targets(count(1, 0)) := capture.bits.target
        next(capture.bits.mshr).count := count + 1.U
      }
    }
    updatedTargets = next
  }
  mshrTargets := updatedTargets
  targetDropCount := targetDropCount + PopCount(targetDrops)

  var occupied = VecInit(saved.map(_.valid)).asUInt
  val fillDrops = Wire(Vec(fillPorts, Bool()))
  for (port <- 0 until fillPorts) {
    val fill = io.fill(port)
    val fresh = updatedTargets(fill.bits.mshr)
    val old = mshrTargets(fill.bits.mshr)
    val freshMatch = fresh.valid && fresh.generation === fill.bits.generation && fresh.line === fill.bits.line
    val oldMatch = old.valid && old.generation === fill.bits.generation && old.line === fill.bits.line
    val targets = Mux(freshMatch, fresh, old)
    val validTargets = VecInit(targets.targets.map(_.valid)).asUInt
    val free = ~occupied
    val slot = PriorityEncoder(free)
    val usable = fill.valid && !io.flush && fill.bits.usable && (freshMatch || oldMatch) && validTargets.orR
    val accepted = usable && free.orR
    fillDrops(port) := usable && !free.orR
    when(accepted) {
      saved(slot).valid := true.B
      saved(slot).generation := saved(slot).generation + 1.U
      saved(slot).context := targets.context
      saved(slot).transaction := targets.transaction
      saved(slot).data := fill.bits.data
      saved(slot).targets := targets.targets
      saved(slot).pending := validTargets
      saved(slot).requested := 0.U
      saved(slot).cancelled := false.B
    }
    when(fill.valid && freshMatch) { mshrTargets(fill.bits.mshr).valid := false.B }
    occupied = occupied | Mux(accepted, UIntToOH(slot, slots), 0.U(slots.W))
  }
  fillDropCount := fillDropCount + PopCount(fillDrops)

  val offering = VecInit(saved.map(entry => entry.valid && (entry.pending & ~entry.requested).orR))
  val offeredSlot = PriorityEncoder(offering)
  val offeredTarget = PriorityEncoder(saved(offeredSlot).pending & ~saved(offeredSlot).requested)
  val descriptorValid = RegInit(false.B)
  val descriptor = Reg(new IcpFillDescriptor)
  val nextDescriptor = WireDefault(0.U.asTypeOf(new IcpFillDescriptor))
  io.descriptor.valid := descriptorValid
  io.descriptor.bits := descriptor
  val offered = saved(offeredSlot).targets(offeredTarget)
  nextDescriptor.valid := offered.valid
  nextDescriptor.pcTag := offered.pcTag
  nextDescriptor.offset := offered.offset
  nextDescriptor.lgSize := offered.lgSize
  nextDescriptor.sizeValid := offered.sizeValid
  nextDescriptor.demand := offered.demand
  nextDescriptor.cancelled := saved(offeredSlot).cancelled
  nextDescriptor.token.source := source.U
  nextDescriptor.token.slot := offeredSlot
  nextDescriptor.token.target := offeredTarget
  nextDescriptor.token.generation := saved(offeredSlot).generation
  nextDescriptor.token.context := saved(offeredSlot).context
  nextDescriptor.token.transaction := saved(offeredSlot).transaction
  when(!descriptorValid && offering.asUInt.orR && !io.flush) {
    descriptorValid := true.B
    descriptor := nextDescriptor
    saved(offeredSlot).requested := saved(offeredSlot).requested | UIntToOH(offeredTarget, 4)
  }
  when(io.descriptor.fire) { descriptorValid := false.B }

  val extracting = RegInit(false.B)
  val extract = Reg(new IcpExtract)
  val extractionData = Reg(UInt(512.W))
  val mask = Reg(UInt(64.W))
  val invalid = Reg(Bool())
  val ownsTarget = Reg(Bool())
  val token = io.extract.bits.token
  val targetSaved = saved(token.slot(log2Ceil(slots) - 1, 0))
  val matches = token.slot < slots.U && token.source === source.U && targetSaved.valid &&
    targetSaved.generation === token.generation && targetSaved.context === token.context &&
    targetSaved.transaction === token.transaction && targetSaved.pending(token.target) &&
    targetSaved.requested(token.target)
  io.extract.ready := !extracting
  when(io.extract.fire) {
    extract := io.extract.bits
    extracting := true.B
    ownsTarget := matches
    extractionData := targetSaved.data
    val cancelled = !matches || targetSaved.cancelled || io.extract.bits.cancel || io.flush
    invalid := cancelled
    val legalMask = VecInit((0 until 64).map(offset =>
      offset.U(7.W) +& (1.U(7.W) << io.extract.bits.lgSize) <= 64.U)).asUInt
    mask := Mux(cancelled, 0.U, io.extract.bits.mask & legalMask)
  }
  val offset = PriorityEncoder(mask)
  val raw = (extractionData >> (offset << 3))(63, 0)
  val value = MuxLookup(extract.lgSize, raw)(Seq(
    0.U -> Cat(Fill(56, extract.signed && raw(7)), raw(7, 0)),
    1.U -> Cat(Fill(48, extract.signed && raw(15)), raw(15, 0)),
    2.U -> Cat(Fill(32, extract.signed && raw(31)), raw(31, 0))
  ))
  val remainingMask = mask & (mask - 1.U)
  io.value.valid := extracting
  io.value.bits.token := extract.token
  io.value.bits.contextId := extract.contextId
  io.value.bits.contextGeneration := extract.contextGeneration
  io.value.bits.value := Mux(mask.orR, value, 0.U)
  io.value.bits.valueValid := mask.orR && !invalid
  io.value.bits.last := !remainingMask.orR
  io.value.bits.cancelled := invalid
  when(io.value.fire) {
    mask := remainingMask
    when(!remainingMask.orR) {
      extracting := false.B
      val slot = extract.token.slot(log2Ceil(slots) - 1, 0)
      val target = extract.token.target
      when(ownsTarget && extract.token.slot < slots.U && saved(slot).valid &&
        saved(slot).generation === extract.token.generation &&
        saved(slot).context === extract.token.context && saved(slot).transaction === extract.token.transaction) {
        val pending = saved(slot).pending & ~UIntToOH(target, 4)
        saved(slot).pending := pending
        when(!pending.orR) { saved(slot).valid := false.B }
      }
    }
  }
  when(io.flush) {
    mshrTargets.foreach(_.valid := false.B)
    saved.foreach(entry => when(entry.valid) { entry.cancelled := true.B })
  }
}
