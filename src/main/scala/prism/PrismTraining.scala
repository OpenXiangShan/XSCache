package xscache.prism

import chisel3._
import chisel3.util._
import xscache.coupledL2.utils.SRAMTemplate

class PrismTrainingEntry extends Bundle {
  val pc = UInt(64.W)
  val history = Vec(3, UInt(42.W))
  val hits = UInt(3.W)
  val degree = UInt(3.W)
  val issued = UInt(32.W)
  val useful = UInt(7.W)
  val valid = Bool()
  val age = UInt(4.W)
}

class PrismTrainingAccess extends Bundle {
  val pc = UInt(64.W)
  val block = UInt(42.W)
  val hit = Bool()
  val useful = Bool()
}

class PrismTrainingView extends Bundle {
  val entry = new PrismTrainingEntry
  val newEntry = Bool()
  val failed = Bool()
  val duplicate = Bool()
}

/** Dense ordering preserves the timestamp ties of the software implementation. */
object PrismAge {
  def touch(ages: Seq[UInt], selected: UInt): Vec[UInt] = {
    val input = VecInit(ages)
    val maximum = ages.reduce((left, right) => Mux(left > right, left, right))
    val sharedAge = PopCount(ages.map(_ === input(selected))) > 1.U
    VecInit(ages.zipWithIndex.map { case (age, index) =>
      Mux(selected === index.U, Mux(sharedAge, maximum + 1.U, maximum),
        Mux(!sharedAge && age > input(selected), age - 1.U, age))
    })
  }
}

/** One locked PC transaction. The caller commits the number of accepted Markov candidates. */
class PrismTraining extends Module {
  val io = IO(new Bundle {
    val access = Flipped(Decoupled(new PrismTrainingAccess))
    val view = Decoupled(new PrismTrainingView)
    val commit = Flipped(Decoupled(UInt(3.W)))
    val abort = Input(Bool())
    val initialized = Output(Bool())
  })

  val table = Seq.fill(16)(Module(new SRAMTemplate(new PrismTrainingEntry, 32,
    singlePort = true, shouldReset = true)))
  val idle :: read :: modify :: present :: commit :: Nil = Enum(5)
  val state = RegInit(idle)
  val initialized = RegInit(false.B)
  val access = Reg(new PrismTrainingAccess)
  val row = Reg(Vec(16, new PrismTrainingEntry))
  val view = Reg(new PrismTrainingView)
  val selected = Reg(UInt(4.W))
  val matches = VecInit(row.map(entry => entry.valid && entry.pc === access.pc))
  val hit = matches.asUInt.orR
  val empty = VecInit(row.map(entry => !entry.valid))
  val minimum = row.map(_.age).reduce((left, right) => Mux(left < right, left, right))
  val oldest = PriorityEncoder(VecInit(row.map(_.age === minimum)))
  val index = Mux(hit, PriorityEncoder(matches), Mux(empty.asUInt.orR, PriorityEncoder(empty), oldest))
  val previousEntry = row(index)
  val modified = WireInit(previousEntry)
  val useful = previousEntry.useful + access.useful.asUInt
  val reconsider = previousEntry.issued === 64.U || useful === 64.U
  val lowAccuracy = previousEntry.issued === 0.U || useful * 20.U <= previousEntry.issued * 3.U
  val highAccuracy = previousEntry.issued =/= 0.U && useful * 4.U > previousEntry.issued * 3.U
  val degree = Mux(lowAccuracy && previousEntry.degree =/= 0.U, previousEntry.degree - 1.U,
    Mux(highAccuracy && previousEntry.degree < 6.U, previousEntry.degree + 1.U, previousEntry.degree))
  val ages = PrismAge.touch(row.map(_.age), index)

  when(hit) {
    modified.hits := Mux(access.hit && !access.useful,
      Mux(previousEntry.hits === 7.U, 7.U, previousEntry.hits + 1.U), 0.U)
    modified.useful := Mux(reconsider, 0.U, useful)
    modified.issued := Mux(reconsider, 0.U, previousEntry.issued)
    modified.degree := Mux(reconsider, degree, previousEntry.degree)
    modified.age := ages(index)
  }.otherwise {
    modified := 0.U.asTypeOf(modified)
    modified.pc := access.pc
    modified.history(0) := access.block
    modified.hits := access.hit.asUInt
    modified.degree := 3.U
    modified.valid := true.B
    modified.age := previousEntry.age
  }

  val memoryReady = table.map(_.io.r.req.ready).reduce(_ && _)
  when(memoryReady) { initialized := true.B }
  io.initialized := initialized
  io.access.ready := initialized && state === idle && memoryReady
  for (way <- 0 until 16) {
    table(way).io.r(io.access.fire, io.access.bits.pc(4, 0))
    table(way).io.w(false.B, row(way), access.pc(4, 0), 1.U)
  }
  io.view.valid := state === present
  io.view.bits := view
  io.commit.ready := state === commit

  when(io.access.fire) {
    assert(io.access.bits.pc =/= 0.U && io.access.bits.block =/= 0.U)
    access := io.access.bits
    state := read
  }
  when(state === read) {
    row := VecInit(table.map(_.io.r.resp.data(0)))
    state := modify
  }
  when(state === modify) {
    view.entry := modified
    view.newEntry := !hit
    view.duplicate := hit && previousEntry.history(0) === access.block
    view.failed := !hit || previousEntry.history(0) === access.block || previousEntry.history(2) === access.block
    selected := index
    for (way <- 0 until 16) {
      when(hit) { row(way).age := ages(way) }
    }
    row(index) := modified
    state := present
  }
  when(io.view.fire) { state := commit }
  when(io.commit.fire) {
    assert((!view.newEntry && !view.duplicate) || io.commit.bits === 0.U)
    val committed = WireInit(row)
    committed(selected).issued := view.entry.issued + io.commit.bits
    when(!view.newEntry && !view.duplicate) {
      committed(selected).history(0) := access.block
      committed(selected).history(1) := view.entry.history(0)
      committed(selected).history(2) := view.entry.history(1)
    }
    for (way <- 0 until 16) {
      table(way).io.w(!io.abort, committed(way), access.pc(4, 0), 1.U)
    }
    state := idle
  }
}
