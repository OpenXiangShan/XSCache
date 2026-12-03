package xscache.coupledL2

import chisel3._
import chisel3.util._
import utility.MaskToOH

private[coupledL2] class SharedMSHRAllocator(entries: Int) extends Module {
  require(entries >= 6)

  val io = IO(new Bundle {
    val occupied = Input(UInt(entries.W))
    val reserveS1 = Input(Vec(2, Bool()))
    val blockA = Output(Vec(2, Bool()))
    val blockB = Output(Vec(2, Bool()))
    val blockPrefetch = Output(Bool())
    val slotS3 = Output(Vec(2, UInt(entries.W)))
  })

  val reservedS2 = RegNext(io.reserveS1, 0.U.asTypeOf(io.reserveS1))
  val reservedS3 = RegNext(reservedS2, 0.U.asTypeOf(reservedS2))
  val used = PopCount(io.occupied.asBools ++ reservedS2 ++ reservedS3)
  val headroom = RegInit(VecInit(Seq.fill(5)(true.B)))
  headroom := VecInit((1 to 5).map(slots => used <= (entries - slots).U))

  val issuedAny = reservedS2.asUInt.orR
  val issuedBoth = reservedS2.asUInt.andR
  def hasSpace(slots: Int): Bool =
    headroom(slots - 1) && (!issuedAny || headroom(slots)) && (!issuedBoth || headroom(slots + 1))

  val spaceForB = hasSpace(1)
  val spaceForA = hasSpace(2)
  val spaceForBothA = hasSpace(3)
  val preferSecond = RegInit(false.B)
  when(!spaceForBothA) { preferSecond := !preferSecond }
  for (lane <- 0 until 2) {
    val preferred = preferSecond === (lane == 1).B
    io.blockB(lane) := !spaceForB || (!spaceForA && !preferred)
    io.blockA(lane) := !spaceForA || (!spaceForBothA && !preferred)
  }
  io.blockPrefetch := RegNext(used >= (entries - 3).U, false.B)

  val slotS3 = RegInit(VecInit(Seq.fill(2)(0.U(entries.W))))
  val reservedMask = slotS3(0) | slotS3(1)
  val freeSlots = (~(io.occupied | reservedMask)).asBools
  val firstFree = MaskToOH(freeSlots)
  val lastFree = VecInit(MaskToOH(freeSlots.reverse).asBools.reverse).asUInt
  val candidate = Seq(firstFree, lastFree)
  for (lane <- 0 until 2) {
    slotS3(lane) := Mux(reservedS2(lane), candidate(lane), 0.U)
  }
  io.slotS3 := slotS3

  assert(used +& PopCount(io.reserveS1) <= entries.U, "Shared MSHR reservations exceeded capacity")
  assert((slotS3(0) & slotS3(1)) === 0.U, "Both pipes reserved the same MSHR")
  assert((reservedMask & io.occupied) === 0.U, "Reserved MSHR is occupied")
  assert(PopCount(reservedMask) === PopCount(reservedS3), "MSHR reservation has no slot")
}
