package xscache.icp

import chisel3._
import chisel3.util._

/** One synchronous row follows the cache directory's read and selected-way update. */
class IcpOwnerArray(sets: Int, ways: Int) extends Module {
  require(isPow2(sets) && sets >= 2 && ways >= 1)
  val io = IO(new Bundle {
    val read = Flipped(Valid(UInt(log2Ceil(sets).W)))
    val row = Output(UInt(ways.W))
    val write = Flipped(Valid(new Bundle {
      val set = UInt(log2Ceil(sets).W)
      val wayOH = UInt(ways.W)
      val owned = Bool()
    }))
    val flush = Input(Bool())
  })

  val rows = SyncReadMem(sets, UInt(ways.W))
  val valid = RegInit(VecInit(Seq.fill(sets)(false.B)))
  val readSet = RegEnable(io.read.bits, io.read.valid)
  val raw = rows.read(io.read.bits, io.read.valid)
  val forward = RegNext(io.read.valid && io.write.valid && io.read.bits === io.write.bits.set, false.B)
  val previous = Mux(valid(readSet), raw, 0.U)
  val nextRow = Wire(UInt(ways.W))
  val forwardedRow = RegEnable(nextRow, io.read.valid && io.write.valid && io.read.bits === io.write.bits.set)
  io.row := Mux(valid(readSet), Mux(forward, forwardedRow, previous), 0.U)
  nextRow := (io.row & ~io.write.bits.wayOH) | (Fill(ways, io.write.bits.owned) & io.write.bits.wayOH)
  when(io.write.valid && !io.flush) {
    assert(io.write.bits.set === readSet, "ICP owner update must use its directory read")
    rows.write(io.write.bits.set, nextRow)
    valid(io.write.bits.set) := true.B
  }
  when(io.flush) { valid.foreach(_ := false.B) }
}
