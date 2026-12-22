package xscache.openLLC

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters

class ReadLimit extends Bundle {
  val enable = Bool()
  val burst = UInt(32.W)
  val refill = UInt(32.W)
  val period = UInt(32.W)
}

class ReadLimitCommand extends Bundle {
  val rcid = UInt(4.W)
  val limit = new ReadLimit
}

class ReadLimitIO extends Bundle {
  val commit = Flipped(Decoupled(new ReadLimitCommand))
  val rejected = Output(Bool())
  val active = Output(Vec(16, new ReadLimit))
  val balance = Output(Vec(16, UInt(32.W)))
  val waiting = Output(UInt(16.W))
  val issued = Output(Valid(UInt(4.W)))
}

class MemoryGrant extends Bundle {
  val ordinary = Bool()
  val urgent = Bool()
  val rcid = UInt(4.W)
}

class MemorySchedule extends Bundle {
  val reads = Output(UInt(16.W))
  val write = Output(Bool())
  val urgent = Output(Bool())
  val grant = Flipped(Valid(new MemoryGrant))
}

object BandwidthRoundRobin {
  def pick(requests: UInt, start: UInt): UInt = {
    val upper = requests & (Fill(requests.getWidth, true.B) << start)(requests.getWidth - 1, 0)
    PriorityEncoderOH(Mux(upper.orR, upper, requests))
  }

  def next(index: UInt, size: Int): UInt = Mux(index === (size - 1).U, 0.U, index + 1.U)
}

class BandwidthScheduler(implicit p: Parameters) extends LLCModule {
  import BandwidthRoundRobin._

  val io = IO(new Bundle {
    val control = new ReadLimitIO
    val ports = Vec(banks, Flipped(new MemorySchedule))
    val fire = Input(Bool())
  })

  val control = io.control
  val command = control.commit.bits
  val limit = command.limit
  val active = RegInit(0.U.asTypeOf(Vec(16, new ReadLimit)))
  val balance = RegInit(VecInit(Seq.fill(16)(0.U(32.W))))
  val remaining = RegInit(VecInit(Seq.fill(16)(0.U(32.W))))
  val eligible = Wire(Vec(16, Bool()))
  val demand = Wire(Vec(16, Bool()))
  val bankStart = RegInit(VecInit(Seq.fill(16)(0.U(bankBits.max(1).W))))
  val rcidStart = RegInit(0.U(4.W))
  val exemptStart = RegInit(0.U(log2Ceil(2 * banks).W))
  val streak = RegInit(0.U(3.W))
  val locked = RegInit(false.B)
  val held = Reg(new MemoryGrant)
  val heldBank = Reg(UInt(banks.W))

  control.active := active
  control.balance := balance
  control.rejected := control.commit.fire && limit.enable &&
    (limit.burst < 64.U || limit.refill === 0.U || limit.period === 0.U)

  val bankChoices = VecInit(active.indices.map { index =>
    val requests = VecInit(io.ports.map(_.reads(index))).asUInt
    demand(index) := requests.orR
    pick(requests, bankStart(index))
  })
  val readMask = demand.asUInt & eligible.asUInt
  val rcidOH = pick(readMask, rcidStart)
  val exempt = VecInit(io.ports.flatMap(port => Seq(port.write, port.urgent))).asUInt
  val exemptOH = pick(exempt, exemptStart)
  val exemptBanks = VecInit(io.ports.indices.map(index => exemptOH(2 * index + 1, 2 * index).orR))
  val choice = Wire(new MemoryGrant)
  choice.ordinary := readMask.orR && (!exempt.orR || streak.andR)
  choice.urgent := !choice.ordinary && Cat(io.ports.indices.map(index => exemptOH(2 * index + 1))).orR
  choice.rcid := OHToUInt(rcidOH)
  val bank = Mux(locked, heldBank, Mux(choice.ordinary, Mux1H(rcidOH, bankChoices), exemptBanks.asUInt))
  val grant = Mux(locked, held, choice)
  val valid = locked || readMask.orR || exempt.orR
  control.commit.ready := !valid || io.fire
  io.ports.zipWithIndex.foreach { case (port, index) =>
    port.grant.valid := valid && bank(index)
    port.grant.bits := grant
  }
  assert(!io.fire || valid)
  assert(!valid || PopCount(bank) === 1.U)
  locked := valid && !io.fire
  when(!locked && valid) {
    held := choice
    heldBank := bank
  }

  control.issued.valid := io.fire && grant.ordinary
  control.issued.bits := grant.rcid
  control.waiting := demand.asUInt & ~Mux(control.issued.valid, UIntToOH(grant.rcid), 0.U)
  val bankIndex = if (banks == 1) 0.U(1.W) else OHToUInt(bank)
  when(control.issued.valid) {
    streak := 0.U
    rcidStart := next(grant.rcid, 16)
    bankStart(grant.rcid) := next(bankIndex, banks)
  }.elsewhen(io.fire) {
    when(!streak.andR) { streak := streak + 1.U }
    val source = if (banks == 1) grant.urgent.asUInt else Cat(bankIndex, grant.urgent)
    exemptStart := next(source, banks * 2)
  }

  active.zipWithIndex.foreach { case (current, index) =>
    val tick = remaining(index) === 0.U
    val sum = balance(index) +& current.refill
    val replenished = Mux(sum > current.burst, current.burst, sum(31, 0))
    val available = Mux(tick, replenished, balance(index))
    val charge = control.issued.valid && grant.rcid === index.U && current.enable
    val after = Mux(charge, available - 64.U, available)
    eligible(index) := !current.enable || available >= 64.U
    assert(!charge || available >= 64.U)
    when(current.enable) {
      balance(index) := after
      remaining(index) := Mux(tick, current.period, remaining(index)) - 1.U
    }
    when(control.commit.fire && !control.rejected && command.rcid === index.U) {
      active(index) := limit
      balance(index) := Mux(!limit.enable, 0.U, Mux(!current.enable || after > limit.burst, limit.burst, after))
      when(!current.enable || !limit.enable || current.period =/= limit.period) {
        remaining(index) := Mux(limit.enable, limit.period - 1.U, 0.U)
      }
    }
  }
}
