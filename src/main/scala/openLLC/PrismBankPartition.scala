package xscache.openLLC

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import xscache.prism._
import xscache.chi.{CHIDAT, CHIREQ}

class PrismBankPort(implicit p: Parameters) extends LLCBundle {
  val metadata = Flipped(Decoupled(new PrismMetaCommand))
  val metadataResult = Decoupled(new PrismMetaResult)
  val partition = Flipped(Decoupled(new PrismPartitionCommand))
  val partitionResult = Decoupled(new PrismPartitionAck)
  val commit = Flipped(Valid(new PrismPartitionCommand))
  val bank = Input(UInt(2.W))
  val nodeID = Input(UInt(NODEID_WIDTH.W))
  val externalData = Flipped(Valid(new CHIDAT))
  val externalRequest = Flipped(Valid(new CHIREQ))
  val activeDbid = Valid(UInt(DBID_WIDTH.W))
  val origin = Input(new PrismLinkRecord)
  val load = Output(Bool())
  val hit = Output(Bool())
  val initialized = Output(Bool())
  val metadataIdle = Output(Bool())
  val reference = Option.when(p(PrismDiagnosticKey).nonEmpty)(Input(new PrismDiagnosticReference))
}

class PrismLlcPort(diagnostic: Boolean = false) extends Bundle {
  val metadata = Flipped(Decoupled(new PrismMetaCommand))
  val metadataResult = Decoupled(new PrismMetaResult)
  val partition = Flipped(Vec(4, Decoupled(new PrismPartitionCommand)))
  val partitionResult = Vec(4, Decoupled(new PrismPartitionAck))
  val commit = Flipped(Valid(new PrismPartitionCommand))
  val initialized = Output(Bool())
  val metadataIdle = Output(Bool())
  val origin = Flipped(Valid(new PrismLinkRecord))
  val load = Output(Vec(4, Bool()))
  val hit = Output(Vec(4, Bool()))
  val reference = Option.when(diagnostic)(Input(new PrismDiagnosticReference))
}

class PrismArbControl(implicit p: Parameters) extends LLCBundle {
  val pauseNew = Bool()
  val reserveOne = Bool()
  val locked = Valid(UInt(setBits.W))
  val allowRefill = Bool()
}

class PrismSelfClear(implicit p: Parameters) extends LLCBundle {
  val set = UInt(setBits.W)
  val way = UInt(wayBits.W)
  val tag = UInt(tagBits.W)
}

/** Scan changed ways while ordinary requests retain access to every still-owned data line. */
class PrismBankPartition(implicit p: Parameters) extends LLCModule {
  PrismGeometry.llc(cacheParams)
  require(cacheParams.ways == 16 && cacheParams.sets <= 8192)
  val io = IO(new Bundle {
    val command = Flipped(Decoupled(new PrismPartitionCommand))
    val response = Decoupled(new PrismPartitionAck)
    val commit = Flipped(Valid(new PrismPartitionCommand))
    val metadataIdle = Input(Bool())
    val pipelineEmpty = Input(Bool())
    val directoryReady = Input(Bool())
    val setBusy = Input(Bool())
    val bank = Input(UInt(2.W))
    val lockSet = Valid(UInt(setBits.W))
    val pauseNew = Output(Bool())
    val allowRefill = Output(Bool())
    val read = Decoupled(new Bundle {
      val set = UInt(setBits.W)
      val way = UInt(wayBits.W)
      val tag = UInt(tagBits.W)
    })
    val readResult = Flipped(Valid(new DirResult))
    val clearSelf = Decoupled(new PrismSelfClear)
    val clearMetadata = Decoupled(new PrismMetaAddress)
    val metadataCleared = Input(Bool())
    val readData = Decoupled(new DSRequest)
    val readDataResult = Flipped(Valid(new DSBlock))
    val writeback = Decoupled(new PrismVictim)
    val writebackDone = Flipped(Decoupled(new Bundle {
      val set = UInt(setBits.W)
      val way = UInt(wayBits.W)
      val tag = UInt(tagBits.W)
      val epoch = UInt(8.W)
      val error = Bool()
    }))
    val readMask = Output(UInt(16.W))
    val allocateMask = Output(UInt(16.W))
    val metadataAllowed = Output(Bool())
    val drainMetadata = Output(Bool())
    val allocation = Output(new PrismAllocation)
    val epoch = Output(UInt(8.W))
    val controlIdle = Output(Bool())
    val enabled = Output(Bool())
    val frozen = Output(Bool())
  })

  private val Seq(run, drain, ack, scan, waitSet, inspect, inspectWait, checkTag, checkTagWait,
    readData, dataWait, writeback, writebackWait, clearSelf, clearMetadata, clearWait, failed, waitCommit) = Enum(18)
  val state = RegInit(run)
  val pending = Reg(new PrismPartitionCommand)
  val initial = Wire(new PrismAllocation)
  initial.markovWays := 8.U
  initial.patWays := 0.U
  val allocation = RegInit(initial)
  val epoch = RegInit(0.U(8.W))
  val enabled = RegInit(true.B)
  val frozen = RegInit(false.B)
  val set = RegInit(0.U(setBits.W))
  val way = RegInit(6.U(4.W))
  val victim = Reg(new PrismVictim)
  val writebackFinished = RegInit(false.B)
  val responseError = RegInit(false.B)
  val oldMetadata = Mux(enabled, PrismWays.metadata(allocation), 0.U(16.W))
  val newMetadata = Mux(pending.enable, PrismWays.metadata(pending.allocation), 0.U(16.W))
  val changed = oldMetadata ^ newMetadata
  val reclaimingData = newMetadata(way)

  io.command.ready := state === run && io.directoryReady
  io.response.valid := state === ack
  io.response.bits.phase := pending.phase
  io.response.bits.sequence := pending.sequence
  io.response.bits.epoch := pending.epoch
  io.response.bits.error := responseError
  io.readMask := ~oldMetadata
  io.allocateMask := ~Mux(frozen, oldMetadata | newMetadata, oldMetadata)
  io.metadataAllowed := !frozen && enabled && state === run && io.directoryReady
  io.drainMetadata := enabled && state === drain
  io.allocation := allocation
  io.epoch := epoch
  io.controlIdle := state === run && !frozen
  io.enabled := enabled
  io.frozen := frozen
  io.pauseNew := state === drain
  io.allowRefill := state === waitSet
  io.lockSet.valid := state >= waitSet && state <= clearWait
  io.lockSet.bits := set
  io.read.valid := state === inspect || state === checkTag
  io.read.bits.set := set
  io.read.bits.way := way
  io.read.bits.tag := Mux(state === checkTag, victim.tag, 0.U)
  io.clearSelf.valid := state === clearSelf
  io.clearSelf.bits.set := set
  io.clearSelf.bits.way := way
  io.clearSelf.bits.tag := victim.tag
  io.clearMetadata.valid := state === clearMetadata
  io.clearMetadata.bits.bank := io.bank
  io.clearMetadata.bits.set := set
  io.clearMetadata.bits.way := way
  io.readData.valid := state === readData
  io.readData.bits.set := set
  io.readData.bits.way := way
  io.writeback.valid := state === writeback
  io.writeback.bits := victim
  io.writebackDone.ready := state === writebackWait

  def advance(): Unit = {
    state := scan
    when(way === 15.U) {
      way := 6.U
      when(set === (cacheParams.sets - 1).U) { state := ack }
        .otherwise { set := set + 1.U }
    }.otherwise { way := way + 1.U }
  }

  when(io.command.fire) {
    assert(io.command.bits.oldEpoch === epoch)
    pending := io.command.bits
    responseError := false.B
    switch(io.command.bits.phase) {
      is(PrismPartitionPhase.prepare) {
        frozen := true.B
        state := drain
      }
      is(PrismPartitionPhase.reclaim) {
        assert(frozen)
        assert(io.command.bits.sequence === pending.sequence)
        set := 0.U
        way := 6.U
        state := scan
      }
      is(PrismPartitionPhase.publish) {
        assert(frozen && io.metadataIdle)
        assert(io.command.bits.sequence === pending.sequence)
        state := ack
      }
    }
  }
  when(state === drain && io.metadataIdle && io.pipelineEmpty) { state := ack }
  when(io.response.fire) {
    state := Mux(responseError, failed, Mux(pending.phase === PrismPartitionPhase.publish, waitCommit, run))
  }
  when(io.commit.valid) {
    assert(state === waitCommit || (state === ack && io.response.fire && !responseError &&
      pending.phase === PrismPartitionPhase.publish))
    assert(frozen && io.metadataIdle && !responseError)
    assert(io.commit.bits.asUInt === pending.asUInt)
    allocation := pending.allocation
    enabled := pending.enable
    epoch := pending.epoch
    frozen := false.B
    state := run
  }
  when(state === scan) {
    when(changed(way)) {
      victim := 0.U.asTypeOf(victim)
      victim.set := set
      victim.way := way
      victim.epoch := pending.epoch
      writebackFinished := false.B
      state := Mux(reclaimingData, waitSet, clearSelf)
    }.otherwise { advance() }
  }
  when(state === waitSet && !io.setBusy) { state := inspect }
  when(io.read.fire) { state := Mux(state === inspect, inspectWait, checkTagWait) }
  when(io.readResult.valid && state === inspectWait) {
    victim.tag := io.readResult.bits.self.tag
    state := Mux(io.readResult.bits.self.meta.valid, checkTag, clearSelf)
  }
  when(io.readResult.valid && state === checkTagWait) {
    val same = io.readResult.bits.self.tag === victim.tag && io.readResult.bits.self.meta.valid
    assert(io.readResult.bits.self.way === way)
    when(!same) {
      writebackFinished := false.B
      state := inspect
    }.elsewhen(io.readResult.bits.clients.hit || io.readResult.bits.self.error || io.readResult.bits.clients.error) {
      responseError := true.B
      state := ack
    }.otherwise {
      state := Mux(io.readResult.bits.self.meta.dirty && !writebackFinished, readData, clearSelf)
    }
  }
  when(io.readData.fire) { state := dataWait }
  when(io.readDataResult.valid && state === dataWait) {
    victim.data := io.readDataResult.bits
    state := writeback
  }
  when(io.writeback.fire) { state := writebackWait }
  when(io.writebackDone.fire) {
    assert(io.writebackDone.bits.set === set && io.writebackDone.bits.way === way &&
      io.writebackDone.bits.tag === victim.tag && io.writebackDone.bits.epoch === pending.epoch)
    when(io.writebackDone.bits.error) {
      responseError := true.B
      state := ack
    }.otherwise {
      writebackFinished := true.B
      state := checkTag
    }
  }
  when(io.clearSelf.fire) { state := clearMetadata }
  when(io.clearMetadata.fire) { state := clearWait }
  when(state === clearWait && io.metadataCleared) { advance() }
}
