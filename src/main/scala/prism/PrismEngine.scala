package xscache.prism

import chisel3._
import chisel3.util._

class PrismEvent extends Bundle {
  val pc = UInt(64.W)
  val block = UInt(42.W)
  val hit = Bool()
  val useful = Bool()
  val eviction = Bool()
  val sequence = UInt(64.W)
}

class PrismCandidate extends Bundle {
  val block = UInt(42.W)
  val pat = Bool()
  val sequence = UInt(64.W)
  val step = UInt(3.W)
  val permissionEpoch = UInt(32.W)
}

class PrismEventResult extends Bundle {
  val sequence = UInt(64.W)
  val failed = Bool()
  val markovAccepted = UInt(3.W)
  val eviction = Bool()
  val aborted = Bool()
}

/** Serial PRISM event execution with transactional metadata and candidate acceptance. */
class PrismEngine(trace: Boolean = false) extends Module {
  val io = IO(new Bundle {
    val event = Flipped(Decoupled(new PrismEvent))
    val complete = Valid(new PrismEventResult)
    val candidate = Decoupled(new PrismCandidate)
    val accepted = Flipped(Decoupled(Bool()))
    val metadata = Decoupled(new PrismMetaCommand)
    val metadataResult = Flipped(Decoupled(new PrismMetaResult))
    val metadataIdle = Input(Bool())
    val markovWays = Input(UInt(4.W))
    val patWays = Input(UInt(2.W))
    val epoch = Input(UInt(8.W))
    val permissionEpoch = Input(UInt(32.W))
    val clearFilterThrough = Flipped(Valid(UInt(64.W)))
    val initialized = Output(Bool())
    val busy = Output(Bool())
    val fault = Output(Bool())
    val unmatchedResults = Output(UInt(64.W))
  })

  val training = Module(new PrismTraining)
  val filter = Module(new PrismFilter)
  val signature = Module(new PrismSignature)
  private val states = Enum(30)
  val Seq(idle, trainingRequest, trainingResponse, filterPrediction, filterPredictionWait,
    markovRead, markovReadWait, issue, issueWait, remember, rememberWait,
    trainStart, signatureRequest, signatureResponse, markovTrain, markovTrainWait) = states.take(16)
  val Seq(signatureCommit, patStart, patTrain, patTrainWait, pcQueue, patRead, patReadWait,
    patFilter, patFilterWait, patRemember, patRememberWait, trainingCommit,
    evictFilter, evictFilterWait) = states.drop(16)
  val state = RegInit(idle)
  val event = Reg(new PrismEvent)
  val eventEpoch = Reg(UInt(8.W))
  val entry = Reg(new PrismTrainingView)
  val degree = Reg(UInt(3.W))
  val step = Reg(UInt(3.W))
  val currentBlock = Reg(UInt(42.W))
  val candidate = Reg(new PrismCandidate)
  val acceptedCount = Reg(UInt(3.W))
  val issueProbe = RegInit(0.U(3.W))
  val trainingProbe = RegInit(0.U(3.W))
  val skipTrain = Reg(Bool())
  val rrpv = RegInit(2.U(2.W))
  val commitSignature = Reg(Bool())
  val pcs = RegInit(VecInit(Seq.fill(8)(0.U(64.W))))
  val nextToken = RegInit(0.U(16.W))
  val expected = Reg(new PrismMetaCommand)
  val metadataCredit = RegInit(false.B)
  val wrapPending = RegInit(false.B)
  val fault = RegInit(false.B)
  val aborted = RegInit(false.B)
  val unmatchedResults = RegInit(0.U(64.W))
  val queuedPcs = PopCount(pcs.map(_ =/= 0.U))
  val oldestPc = Mux(queuedPcs.orR, pcs((queuedPcs - 1.U)(2, 0)), 0.U)
  val trigger = entry.entry.history(2)
  val haveFilterCutoff = RegInit(false.B)
  val filterCutoff = Reg(UInt(64.W))
  val newerCutoff = !haveFilterCutoff || (io.clearFilterThrough.bits - filterCutoff).asSInt > 0.S
  val effectiveCutoff = Mux(io.clearFilterThrough.valid && newerCutoff, io.clearFilterThrough.bits, filterCutoff)
  val filterResultCurrent = !(haveFilterCutoff || io.clearFilterThrough.valid) ||
    (filter.io.result.bits.sequence - effectiveCutoff).asSInt > 0.S

  when(io.clearFilterThrough.valid) {
    haveFilterCutoff := true.B
    when(newerCutoff) { filterCutoff := io.clearFilterThrough.bits }
  }

  io.initialized := training.io.initialized && signature.io.initialized
  io.busy := state =/= idle
  io.event.ready := state === idle && io.initialized && !fault
  io.fault := fault
  io.unmatchedResults := unmatchedResults
  io.complete.valid := false.B
  io.complete.bits.sequence := event.sequence
  io.complete.bits.failed := entry.failed && !event.eviction
  io.complete.bits.markovAccepted := acceptedCount
  io.complete.bits.eviction := event.eviction
  io.complete.bits.aborted := aborted
  filter.io.clearThrough := io.clearFilterThrough

  training.io.access.valid := state === trainingRequest
  training.io.access.bits.pc := event.pc
  training.io.access.bits.block := event.block
  training.io.access.bits.hit := event.hit
  training.io.access.bits.useful := event.useful
  training.io.view.ready := state === trainingResponse
  training.io.commit.valid := state === trainingCommit
  training.io.commit.bits := acceptedCount
  training.io.abort := aborted

  signature.io.prepare.valid := state === signatureRequest
  signature.io.prepare.bits.trigger := trigger
  signature.io.prepare.bits.pc := event.pc
  signature.io.rrpv.ready := state === signatureResponse
  signature.io.commit.valid := state === signatureCommit
  signature.io.commit.bits := commitSignature

  val filterRequest = state === filterPrediction || state === remember ||
    state === patFilter || state === patRemember || state === evictFilter
  filter.io.command.valid := filterRequest
  filter.io.command.bits.sequence := event.sequence
  filter.io.command.bits.block := Mux(state === patFilter || state === patRemember, candidate.block,
    Mux(state === evictFilter, event.block, currentBlock))
  filter.io.command.bits.target := Mux(state === remember, candidate.block, 0.U)
  filter.io.command.bits.operation := Mux(state === evictFilter, PrismFilterOp.invalidate,
    Mux(state === remember || state === patRemember, PrismFilterOp.remember, PrismFilterOp.lookup))
  filter.io.result.ready := state === filterPredictionWait || state === rememberWait ||
    state === patFilterWait || state === patRememberWait || state === evictFilterWait

  io.candidate.valid := state === issue
  io.candidate.bits := candidate
  io.accepted.ready := state === issueWait
  val metadataRequest = state === markovRead || state === markovTrain || state === patTrain || state === patRead
  val metadataWait = state === markovReadWait || state === markovTrainWait ||
    state === patTrainWait || state === patReadWait
  io.metadata.valid := metadataRequest && !wrapPending
  io.metadata.bits.sequence := event.sequence
  io.metadata.bits.step := Mux(state === markovRead, step, 0.U)
  io.metadata.bits.key := Mux(state === markovRead, currentBlock,
    Mux(state === markovTrain, trigger, PrismHash(Mux(state === patTrain, oldestPc, event.pc))))
  io.metadata.bits.target := event.block
  io.metadata.bits.pat := state === patTrain || state === patRead
  io.metadata.bits.update := state === markovTrain || state === patTrain
  io.metadata.bits.skip := state === markovTrain && skipTrain
  io.metadata.bits.suppress := entry.entry.hits === 7.U
  io.metadata.bits.insertRrpv := rrpv
  io.metadata.bits.epoch := eventEpoch
  io.metadata.bits.token := nextToken
  io.metadataResult.ready := true.B
  val metadataReturned = io.metadataResult.fire && metadataCredit && metadataWait &&
    io.metadataResult.bits.matches(expected)
  when(io.metadataResult.fire && !metadataReturned) { unmatchedResults := unmatchedResults + 1.U }
  when(wrapPending && !metadataCredit && io.metadataIdle) { wrapPending := false.B }
  val status = io.metadataResult.bits.status
  val legalStatus = Mux(expected.update,
    status >= PrismMetaStatus.recurrent && status <= PrismMetaStatus.cancelled,
    status <= PrismMetaStatus.readHit || status === PrismMetaStatus.encodeReject ||
      status === PrismMetaStatus.uncorrectable || status === PrismMetaStatus.cancelled)
  val predicted = status === PrismMetaStatus.readHit && io.metadataResult.bits.hit &&
    !io.metadataResult.bits.corrupt && !io.metadataResult.bits.encodeReject

  when(io.event.fire) {
    assert(io.event.bits.eviction || (io.event.bits.pc =/= 0.U && io.event.bits.block =/= 0.U))
    event := io.event.bits
    eventEpoch := io.epoch
    acceptedCount := 0.U
    aborted := false.B
    state := Mux(io.event.bits.eviction, evictFilter, trainingRequest)
  }
  when(training.io.access.fire) { state := trainingResponse }
  when(training.io.view.fire) {
    entry := training.io.view.bits
    currentBlock := event.block
    step := 0.U
    val selectedDegree = training.io.view.bits.entry.degree
    val probeDegree = Mux(issueProbe === 0.U, 1.U, 0.U)
    val effectiveDegree = Mux(selectedDegree === 0.U, probeDegree, selectedDegree)
    degree := effectiveDegree
    when(training.io.view.bits.newEntry || training.io.view.bits.duplicate) {
      state := patStart
    }.otherwise {
      when(selectedDegree === 0.U) { issueProbe := issueProbe + 1.U }
      state := Mux(effectiveDegree === 0.U, trainStart, filterPrediction)
    }
  }
  when(filter.io.command.fire) {
    switch(state) {
      is(filterPrediction) { state := filterPredictionWait }
      is(remember) { state := rememberWait }
      is(patFilter) { state := patFilterWait }
      is(patRemember) { state := patRememberWait }
      is(evictFilter) { state := evictFilterWait }
    }
  }
  when(filter.io.result.fire) {
    switch(state) {
      is(filterPredictionWait) {
        when(filter.io.result.bits.hit && filterResultCurrent) {
          currentBlock := filter.io.result.bits.target
          step := step + 1.U
          state := Mux(step + 1.U === degree, trainStart, filterPrediction)
        }.otherwise { state := markovRead }
      }
      is(rememberWait) {
        currentBlock := candidate.block
        step := step + 1.U
        state := Mux(step + 1.U === degree, trainStart, markovRead)
      }
      is(patFilterWait) {
        state := Mux(filter.io.result.bits.hit && filterResultCurrent, trainingCommit, issue)
      }
      is(patRememberWait) { state := trainingCommit }
      is(evictFilterWait) {
        io.complete.valid := true.B
        state := idle
      }
    }
  }
  when(io.metadata.fire) {
    assert(!metadataCredit)
    expected := io.metadata.bits
    metadataCredit := true.B
    when(nextToken.andR) { wrapPending := true.B }
    nextToken := nextToken + 1.U
    switch(state) {
      is(markovRead) { state := markovReadWait }
      is(markovTrain) { state := markovTrainWait }
      is(patTrain) { state := patTrainWait }
      is(patRead) { state := patReadWait }
    }
  }
  when(metadataReturned) {
    metadataCredit := false.B
    switch(state) {
      is(markovReadWait) {
        candidate.block := io.metadataResult.bits.target
        candidate.pat := false.B
        candidate.sequence := event.sequence
        candidate.step := step
        candidate.permissionEpoch := io.permissionEpoch
        state := Mux(predicted, issue, trainStart)
      }
      is(markovTrainWait) {
        commitSignature := (io.metadataResult.bits.recurrent || io.metadataResult.bits.changed) &&
          !io.metadataResult.bits.encodeReject && !io.metadataResult.bits.corrupt
        state := Mux(skipTrain, patStart, signatureCommit)
      }
      is(patTrainWait) { state := pcQueue }
      is(patReadWait) {
        candidate.block := io.metadataResult.bits.target
        candidate.pat := true.B
        candidate.sequence := event.sequence
        candidate.step := 0.U
        candidate.permissionEpoch := io.permissionEpoch
        state := Mux(predicted, patFilter, trainingCommit)
      }
    }
    when(!legalStatus) {
      fault := true.B
      aborted := true.B
      commitSignature := false.B
      state := Mux(state === markovTrainWait && !skipTrain, signatureCommit, trainingCommit)
    }
  }
  when(io.candidate.fire) { state := issueWait }
  when(io.accepted.fire) {
    when(candidate.pat) {
      state := patRemember
    }.elsewhen(io.accepted.bits) {
      acceptedCount := acceptedCount + 1.U
      state := remember
    }.otherwise { state := trainStart }
  }
  when(state === trainStart) {
    when(trigger === 0.U || trigger === event.block) {
      state := patStart
    }.otherwise {
      val skip = entry.entry.degree === 0.U && trainingProbe =/= 0.U
      skipTrain := skip
      when(entry.entry.degree === 0.U) { trainingProbe := trainingProbe + 1.U }
      state := Mux(skip, markovTrain, signatureRequest)
    }
  }
  when(signature.io.prepare.fire) { state := signatureResponse }
  when(signature.io.rrpv.fire) {
    rrpv := signature.io.rrpv.bits
    state := markovTrain
  }
  when(signature.io.commit.fire) { state := Mux(aborted, trainingCommit, patStart) }
  when(state === patStart) {
    state := Mux(entry.failed && io.patWays =/= 0.U && oldestPc =/= 0.U, patTrain, pcQueue)
  }
  when(state === pcQueue) {
    when(pcs.map(_ === event.pc).reduce(_ || _)) {
      state := trainingCommit
    }.otherwise {
      pcs(0) := event.pc
      for (index <- 1 until 8) pcs(index) := pcs(index - 1)
      state := Mux(io.patWays =/= 0.U, patRead, trainingCommit)
    }
  }
  when(training.io.commit.fire) {
    io.complete.valid := true.B
    state := idle
  }

  val diagnostic = new PrismTrace(trace)
  diagnostic("engine_begin", io.event.fire, "seq" -> io.event.bits.sequence,
    "pc" -> io.event.bits.pc, "block" -> io.event.bits.block, "hit" -> io.event.bits.hit,
    "useful" -> io.event.bits.useful, "eviction" -> io.event.bits.eviction,
    "epoch" -> io.epoch, "markov" -> io.markovWays, "pat" -> io.patWays)
  diagnostic("training_view", training.io.view.fire, "seq" -> event.sequence,
    "new" -> training.io.view.bits.newEntry, "duplicate" -> training.io.view.bits.duplicate,
    "failed" -> training.io.view.bits.failed, "h0" -> training.io.view.bits.entry.history(0),
    "h1" -> training.io.view.bits.entry.history(1), "h2" -> training.io.view.bits.entry.history(2),
    "degree" -> training.io.view.bits.entry.degree, "hits" -> training.io.view.bits.entry.hits,
    "issued" -> training.io.view.bits.entry.issued, "useful" -> training.io.view.bits.entry.useful)
  diagnostic("metadata_command", io.metadata.fire, "seq" -> io.metadata.bits.sequence,
    "step" -> io.metadata.bits.step, "key" -> io.metadata.bits.key, "target" -> io.metadata.bits.target,
    "pat" -> io.metadata.bits.pat, "update" -> io.metadata.bits.update, "skip" -> io.metadata.bits.skip,
    "suppress" -> io.metadata.bits.suppress, "rrpv" -> io.metadata.bits.insertRrpv,
    "epoch" -> io.metadata.bits.epoch, "token" -> io.metadata.bits.token)
  diagnostic("metadata_result", io.metadataResult.fire, "seq" -> io.metadataResult.bits.sequence,
    "step" -> io.metadataResult.bits.step, "key" -> io.metadataResult.bits.key,
    "pat" -> io.metadataResult.bits.pat, "update" -> io.metadataResult.bits.update,
    "target" -> io.metadataResult.bits.target, "status" -> io.metadataResult.bits.status,
    "changed" -> io.metadataResult.bits.changed, "recurrent" -> io.metadataResult.bits.recurrent,
    "corrected" -> io.metadataResult.bits.corrected, "matched" -> metadataReturned,
    "epoch" -> io.metadataResult.bits.epoch, "token" -> io.metadataResult.bits.token)
  diagnostic("filter_result", filter.io.result.fire, "seq" -> event.sequence, "state" -> state,
    "hit" -> filter.io.result.bits.hit, "current" -> filterResultCurrent,
    "target" -> filter.io.result.bits.target, "step" -> step)
  diagnostic("candidate", io.candidate.fire, "seq" -> candidate.sequence,
    "source" -> Mux(candidate.pat, 2.U, 1.U), "step" -> candidate.step,
    "block" -> candidate.block, "permission" -> candidate.permissionEpoch)
  diagnostic("candidate_feedback", io.accepted.fire, "seq" -> candidate.sequence,
    "source" -> Mux(candidate.pat, 2.U, 1.U), "step" -> candidate.step, "accepted" -> io.accepted.bits)
  diagnostic("signature_commit", signature.io.commit.fire, "seq" -> event.sequence,
    "trigger" -> trigger, "pc" -> event.pc, "committed" -> commitSignature)
  diagnostic("engine_complete", io.complete.valid, "seq" -> event.sequence,
    "failed" -> io.complete.bits.failed, "queued" -> acceptedCount, "aborted" -> aborted,
    "eviction" -> event.eviction)
}
