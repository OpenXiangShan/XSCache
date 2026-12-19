package xscache.prism

import chisel3._
import chisel3.util._

class PrismMetaCommand extends Bundle {
  val sequence = UInt(64.W)
  val step = UInt(3.W)
  val key = UInt(64.W)
  val target = UInt(42.W)
  val pat = Bool()
  val update = Bool()
  val skip = Bool()
  val suppress = Bool()
  val insertRrpv = UInt(2.W)
  val epoch = UInt(8.W)
  val token = UInt(16.W)
}

class PrismMetaResult extends Bundle {
  val sequence = UInt(64.W)
  val step = UInt(3.W)
  val key = UInt(64.W)
  val pat = Bool()
  val update = Bool()
  val status = UInt(4.W)
  val target = UInt(42.W)
  val hit = Bool()
  val recurrent = Bool()
  val changed = Bool()
  val accepted = Bool()
  val encodeReject = Bool()
  val corrected = Bool()
  val corrupt = Bool()
  val epoch = UInt(8.W)
  val token = UInt(16.W)

  def identify(command: PrismMetaCommand): Unit = {
    sequence := command.sequence
    step := command.step
    key := command.key
    pat := command.pat
    update := command.update
    epoch := command.epoch
    token := command.token
  }

  def matches(command: PrismMetaCommand): Bool = {
    sequence === command.sequence && step === command.step && key === command.key &&
      pat === command.pat && update === command.update && epoch === command.epoch && token === command.token
  }
}

object PrismMetaStatus {
  val miss = 0.U(4.W)
  val readHit = 1.U(4.W)
  val recurrent = 2.U(4.W)
  val insert = 3.U(4.W)
  val replaceExisting = 4.U(4.W)
  val skip = 5.U(4.W)
  val suppress = 6.U(4.W)
  val encodeReject = 7.U(4.W)
  val uncorrectable = 8.U(4.W)
  val cancelled = 9.U(4.W)
  val fenced = 10.U(4.W)
  val epochRejected = 11.U(4.W)
  val patDisabled = 12.U(4.W)
  val ownershipRejected = 13.U(4.W)
}

class PrismMetaAddress extends Bundle {
  val bank = UInt(2.W)
  val set = UInt(13.W)
  val way = UInt(4.W)
}

class PrismStoredLine extends Bundle {
  val valid = Bool()
  val bits = UInt(512.W)
  val corrected = Bool()
  val corrupt = Bool()
}

/** One locked read/modify/write transaction using the real LLC data port. */
class PrismMetaLine extends Module {
  val io = IO(new Bundle {
    val command = Flipped(Decoupled(new PrismMetaCommand))
    val result = Decoupled(new PrismMetaResult)
    val markovWays = Input(UInt(4.W))
    val patWays = Input(UInt(2.W))
    val read = Decoupled(new PrismMetaAddress)
    val readResult = Flipped(Decoupled(new PrismStoredLine))
    val write = Decoupled(new Bundle {
      val address = new PrismMetaAddress
      val bits = UInt(512.W)
    })
    val invalidate = Valid(new PrismMetaAddress)
  })

  val idle :: read :: waitRead :: modify :: write :: respond :: Nil = Enum(6)
  val state = RegInit(idle)
  val command = Reg(new PrismMetaCommand)
  val address = Reg(new PrismMetaAddress)
  val response = Reg(new PrismMetaResult)
  val line = Reg(Vec(12, new PrismRecord(48)))
  val encoded = Reg(UInt(512.W))
  val repairLine = RegInit(false.B)
  val repairedBits = Reg(UInt(512.W))
  val inputData = io.readResult.bits.bits
  val markovCodec = Module(new PrismLineCodec(false))
  val patCodec = Module(new PrismLineCodec(true))
  markovCodec.io.stored := inputData
  patCodec.io.stored := inputData
  val tag = Mux(command.pat, command.key(63, 16), command.key(41, 18))
  val matches = VecInit(line.map(r => r.valid && r.tag === tag))
  val hit = matches.asUInt.orR
  val hitIndex = PriorityEncoder(matches)
  val invalid = VecInit(line.map(r => !r.valid))
  val maxAge = line.map(_.rrpv).reduce((a, b) => Mux(a > b, a, b))
  val victim = PriorityEncoder(VecInit(line.map(_.rrpv === maxAge)))
  val selected = Mux(hit, hitIndex, Mux(invalid.asUInt.orR, PriorityEncoder(invalid), victim))
  val recurrent = hit && line(hitIndex).target === command.target
  val modified = WireInit(line)
  val logicalWrite = WireDefault(false.B)

  when(command.update) {
    when(!command.skip && (command.pat || recurrent || !command.suppress)) {
      logicalWrite := true.B
      when(!hit && !invalid.asUInt.orR) {
        for (i <- 0 until 12) modified(i).rrpv := line(i).rrpv + (3.U - maxAge)
      }
      modified(selected).valid := true.B
      modified(selected).tag := tag
      modified(selected).target := command.target
      val samePatWriter = hit && line(hitIndex).upperSet === command.key(15)
      modified(selected).rrpv := Mux(command.pat,
        Mux(samePatWriter, 0.U, 2.U), Mux(recurrent, 0.U, command.insertRrpv))
      // The PAT single-way alias retains the existing upper-set bit.
      modified(selected).upperSet := Mux(hit, line(selected).upperSet, command.key(15))
    }
  }.elsewhen(command.pat && hit) {
    logicalWrite := true.B
    modified(hitIndex).rrpv := 0.U
  }

  for (i <- 0 until 12) {
    markovCodec.io.records(i).valid := modified(i).valid
    markovCodec.io.records(i).tag := modified(i).tag(23, 0)
    markovCodec.io.records(i).target := modified(i).target
    markovCodec.io.records(i).rrpv := modified(i).rrpv
    markovCodec.io.records(i).upperSet := false.B
    patCodec.io.records(i) := modified(i)
  }
  val encodeAccepted = Mux(command.pat, patCodec.io.encodeAccepted, markovCodec.io.encodeAccepted)
  val encodeBits = Mux(command.pat, patCodec.io.encoded, markovCodec.io.encoded)

  io.command.ready := state === idle
  io.result.valid := state === respond
  io.result.bits := response
  io.read.valid := state === read
  io.read.bits := address
  io.readResult.ready := state === waitRead
  io.write.valid := state === write
  io.write.bits.address := address
  io.write.bits.bits := encoded
  io.invalidate.valid := false.B
  io.invalidate.bits := address

  when(io.command.fire) {
    command := io.command.bits
    address.bank := io.command.bits.key(1, 0)
    address.set := io.command.bits.key(14, 2)
    val markovLane = Mux(io.markovWays === 8.U, io.command.bits.key(17, 15), 0.U)
    val patLane = Mux(io.patWays === 2.U, io.command.bits.key(15).asUInt, 0.U)
    address.way := Mux(io.command.bits.pat, 7.U - patLane, 15.U - markovLane)
    response := 0.U.asTypeOf(response)
    response.identify(io.command.bits)
    response.status := Mux(io.command.bits.pat && io.patWays === 0.U,
      PrismMetaStatus.patDisabled, PrismMetaStatus.miss)
    repairLine := false.B
    state := Mux(io.command.bits.pat && io.patWays === 0.U, respond, read)
  }
  when(io.read.fire) { state := waitRead }
  when(io.readResult.fire) {
    val corrupt = io.readResult.bits.corrupt || (io.readResult.bits.valid &&
      Mux(command.pat, patCodec.io.uncorrectable, markovCodec.io.uncorrectable))
    response.corrected := io.readResult.bits.corrected || (io.readResult.bits.valid &&
      Mux(command.pat, patCodec.io.corrected, markovCodec.io.corrected))
    repairLine := io.readResult.bits.valid && !corrupt &&
      Mux(command.pat, patCodec.io.corrected, markovCodec.io.corrected)
    repairedBits := Mux(command.pat, patCodec.io.repairedBits, markovCodec.io.repairedBits)
    response.corrupt := corrupt
    for (i <- 0 until 12) {
      val decoded = Wire(new PrismRecord(48))
      decoded := 0.U.asTypeOf(decoded)
      when(command.pat) {
        decoded := patCodec.io.decoded(i)
      }.otherwise {
        decoded.valid := markovCodec.io.decoded(i).valid
        decoded.tag := markovCodec.io.decoded(i).tag
        decoded.target := markovCodec.io.decoded(i).target
        decoded.rrpv := markovCodec.io.decoded(i).rrpv
      }
      line(i) := Mux(io.readResult.bits.valid, decoded, 0.U.asTypeOf(decoded))
    }
    when(corrupt) {
      response.status := PrismMetaStatus.uncorrectable
      io.invalidate.valid := true.B
      state := respond
    }.otherwise { state := modify }
  }
  when(state === modify) {
    response.hit := hit
    response.target := Mux(hit, line(hitIndex).target, 0.U)
    response.recurrent := command.update && !command.pat && !command.skip && recurrent
    response.encodeReject := logicalWrite && !encodeAccepted
    response.accepted := !logicalWrite || encodeAccepted
    response.changed := logicalWrite && encodeAccepted
    response.status := Mux(!command.update, Mux(hit, PrismMetaStatus.readHit, PrismMetaStatus.miss),
      Mux(command.skip, PrismMetaStatus.skip,
        Mux(!logicalWrite, PrismMetaStatus.suppress,
          Mux(!command.pat && recurrent, PrismMetaStatus.recurrent,
            Mux(hit, PrismMetaStatus.replaceExisting, PrismMetaStatus.insert)))))
    when(logicalWrite && !encodeAccepted) { response.status := PrismMetaStatus.encodeReject }
    val commitLogical = logicalWrite && encodeAccepted
    encoded := Mux(commitLogical, encodeBits, repairedBits)
    state := Mux(commitLogical || repairLine, write, respond)
  }
  when(io.write.fire) { state := respond }
  when(io.result.fire) { state := idle }
}
