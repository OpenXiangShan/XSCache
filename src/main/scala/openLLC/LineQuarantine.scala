package xscache.openLLC

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters

class LineFault(implicit p: Parameters) extends LLCBundle {
  val task = new Task
  val data = new DSBlock
  val validBytes = UInt(blockBytes.W)
  val dirtyBytes = UInt(blockBytes.W)
  val writeback = Bool()
}

class LineQuarantine(implicit p: Parameters) extends LLCModule {
  val io = IO(new Bundle {
    val response = Flipped(Decoupled(new LineFault))
    val memory = Flipped(Decoupled(new LineFault))
    val records = Vec(2, Valid(new LineFault))
  })

  val records = RegInit(VecInit(Seq.fill(2)(0.U.asTypeOf(Valid(new LineFault)))))
  val free = VecInit(records.map(record => !record.valid))
  val select = Module(new RRArbiter(new LineFault, 2))
  select.io.in(0) <> io.response
  select.io.in(1) <> io.memory
  select.io.out.ready := free.asUInt.orR
  when(select.io.out.fire) {
    val record = records(PriorityEncoder(free))
    record.valid := true.B
    record.bits := select.io.out.bits
  }
  io.records := records
  dontTouch(records)
}
