package xscache.prism

import chisel3._
import chisel3.util._
import utility.{Decoding, SECDEDCode}

/** Store Hamming positions in ascending order, with the overall parity bit last. */
object PrismSecded {
  private def dataPositions(width: Int): Seq[Int] =
    (1 until width).filter(position => !isPow2(position))

  def encode(information: UInt): UInt = {
    val code = new SECDEDCode
    val systematic = code.encode(information)
    val width = systematic.getWidth
    val positions = dataPositions(width)
    require(positions.size == information.getWidth)
    val bits = Wire(Vec(width, Bool()))
    for (position <- 1 until width) {
      val index = if (isPow2(position)) information.getWidth + log2Ceil(position)
                  else positions.indexOf(position)
      bits(position - 1) := systematic(index)
    }
    bits(width - 1) := systematic(width - 1)
    bits.asUInt
  }

  def decode(stored: UInt): Decoding = {
    val width = stored.getWidth
    val positions = dataPositions(width)
    val data = VecInit(positions.map(position => stored(position - 1))).asUInt
    val parity = VecInit((1 until width).filter(position => isPow2(position))
      .map(position => stored(position - 1))).asUInt
    new SECDEDCode().decode(Cat(stored(width - 1), parity, data))
  }
}

/** The decoded twelve-slot view used for atomic metadata updates. */
class PrismRecord(val tagWidth: Int) extends Bundle {
  val valid = Bool()
  val tag = UInt(tagWidth.W)
  val target = UInt(42.W)
  val rrpv = UInt(2.W)
  val upperSet = Bool()
}

/** Lossless PRISM line formats. Bit zero selects the full-field format. */
class PrismLineCodec(val isPat: Boolean) extends Module {
  private val tagWidth = if (isPat) 48 else 24
  private val targetLowWidth = if (isPat) 24 else 26
  private val fullSlots = if (isPat) 5 else 7
  private val sharedSlotWidth = if (isPat) 36 else 37
  private val fullSlotWidth = if (isPat) 94 else 69
  private val prefixWidth = tagWidth - 8 + 42 - targetLowWidth
  private val sharedWidth = 1 + prefixWidth + 12 * sharedSlotWidth
  private val fullWidth = 1 + fullSlots * fullSlotWidth
  require(sharedWidth <= 494 && fullWidth <= 494)

  val io = IO(new Bundle {
    val records = Input(Vec(12, new PrismRecord(tagWidth)))
    val encoded = Output(UInt(512.W))
    val encodeAccepted = Output(Bool())
    val encodedShared = Output(Bool())
    val stored = Input(UInt(512.W))
    val decoded = Output(Vec(12, new PrismRecord(tagWidth)))
    val corrected = Output(Bool())
    val repairedBits = Output(UInt(512.W))
    val uncorrectable = Output(Bool())
  })

  private val code = new SECDEDCode
  require(code.width(247) == 256)
  val valid = VecInit(io.records.map(_.valid))
  val count = PopCount(valid)
  val first = io.records(PriorityEncoder(valid))
  val tagPrefix = first.tag(tagWidth - 1, 8)
  val targetPrefix = first.target(41, targetLowWidth)
  val shared = io.records.map { record =>
    !record.valid || (record.tag(tagWidth - 1, 8) === tagPrefix &&
      record.target(41, targetLowWidth) === targetPrefix)
  }.reduce(_ && _)
  io.encodeAccepted := shared || count <= fullSlots.U
  io.encodedShared := shared

  val sharedSlots = io.records.map { record =>
    val upper = if (isPat) Seq(record.upperSet.asUInt) else Seq.empty
    val fields = Seq(record.rrpv, record.valid.asUInt) ++ upper ++
      Seq(record.target(targetLowWidth - 1, 0), record.tag(7, 0))
    Mux(record.valid, Cat(fields), 0.U(sharedSlotWidth.W))
  }
  val sharedBody = Cat(sharedSlots.reverse)
  val sharedInfo = Cat(0.U((494 - sharedWidth).W), sharedBody,
    Mux(count.orR, targetPrefix, 0.U), Mux(count.orR, tagPrefix, 0.U), false.B)

  // Compact valid records stably when the full-field format is needed.
  val packed = Wire(Vec(fullSlots, new PrismRecord(tagWidth)))
  packed := 0.U.asTypeOf(packed)
  for (slot <- 0 until fullSlots) {
    for (index <- 0 until 12) {
      val preceding = if (index == 0) 0.U else PopCount(valid.take(index))
      when(io.records(index).valid && preceding === slot.U) {
        packed(slot) := io.records(index)
      }
    }
  }
  val fullFields = packed.map { record =>
    val upper = if (isPat) Seq(record.upperSet.asUInt) else Seq.empty
    Cat(Seq(record.rrpv, record.valid.asUInt) ++ upper ++ Seq(record.target, record.tag))
  }
  val fullInfo = Cat(0.U((494 - fullWidth).W), Cat(fullFields.reverse), true.B)
  val information = Mux(shared, sharedInfo, fullInfo)
  io.encoded := Cat(PrismSecded.encode(information(493, 247)), PrismSecded.encode(information(246, 0)))

  val lower = PrismSecded.decode(io.stored(255, 0))
  val upper = PrismSecded.decode(io.stored(511, 256))
  val decodedInfo = Cat(upper.corrected, lower.corrected)
  io.repairedBits := Cat(PrismSecded.encode(upper.corrected), PrismSecded.encode(lower.corrected))
  io.uncorrectable := lower.uncorrectable || upper.uncorrectable
  io.corrected := !io.uncorrectable && (lower.correctable || upper.correctable)
  val storedFull = decodedInfo(0)
  val storedTagPrefix = decodedInfo(tagWidth - 8, 1)
  val storedTargetPrefix = decodedInfo(prefixWidth, tagWidth - 7)

  for (slot <- 0 until 12) {
    val sharedOffset = 1 + prefixWidth + slot * sharedSlotWidth
    val sharedBits = decodedInfo(sharedOffset + sharedSlotWidth - 1, sharedOffset)
    val decodedShared = Wire(new PrismRecord(tagWidth))
    decodedShared := 0.U.asTypeOf(decodedShared)
    decodedShared.tag := Cat(storedTagPrefix, sharedBits(7, 0))
    decodedShared.target := Cat(storedTargetPrefix, sharedBits(targetLowWidth + 7, 8))
    decodedShared.rrpv := sharedBits(sharedSlotWidth - 1, sharedSlotWidth - 2)
    decodedShared.valid := sharedBits(sharedSlotWidth - 3)
    if (isPat) decodedShared.upperSet := sharedBits(targetLowWidth + 8)

    val decodedFull = Wire(new PrismRecord(tagWidth))
    decodedFull := 0.U.asTypeOf(decodedFull)
    if (slot < fullSlots) {
      val offset = 1 + slot * fullSlotWidth
      val bits = decodedInfo(offset + fullSlotWidth - 1, offset)
      decodedFull.tag := bits(tagWidth - 1, 0)
      decodedFull.target := bits(tagWidth + 41, tagWidth)
      decodedFull.rrpv := bits(fullSlotWidth - 1, fullSlotWidth - 2)
      decodedFull.valid := bits(fullSlotWidth - 3)
      if (isPat) decodedFull.upperSet := bits(tagWidth + 42)
    }
    val selected = Mux(storedFull, decodedFull, decodedShared)
    io.decoded(slot) := Mux(selected.valid && !io.uncorrectable,
      selected, 0.U.asTypeOf(selected))
  }
}
