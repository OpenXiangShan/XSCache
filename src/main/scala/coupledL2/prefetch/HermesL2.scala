/** *************************************************************************************
  * Copyright (c) 2020-2021 Institute of Computing Technology, Chinese Academy of Sciences
  * Copyright (c) 2020-2021 Peng Cheng Laboratory
  *
  * XiangShan is licensed under Mulan PSL v2.
  * You can use this software according to the terms and conditions of the Mulan PSL v2.
  * You may obtain a copy of Mulan PSL v2 at:
  * http://license.coscl.org.cn/MulanPSL2
  *
  * THIS SOFTWARE IS PROVIDED ON AN "AS IS" BASIS, WITHOUT WARRANTIES OF ANY KIND,
  * EITHER EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO NON-INFRINGEMENT,
  * MERCHANTABILITY OR FIT FOR A PARTICULAR PURPOSE.
  *
  * See the Mulan PSL v2 for more details.
  * *************************************************************************************
  */

package xscache.coupledL2.prefetch

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import utility.MemReqSource
import xscache.chi.{CHIREQ, HasCHIOpcodes, MPAM, MemAttr, OrderEncodings, SAM}

class HermesCandidate(addressBits: Int, contextBits: Int = 32) extends Bundle {
  val addr = UInt(addressBits.W)
  // Real demand PC when carried by the cache; zero otherwise, matching the reference.
  val context = UInt(contextBits.W)
  val source = UInt(MemReqSource.reqSourceBits.W)
  // Demand training arrives after its directory lookup; do not wait for that past event again.
  val alreadyMiss = Bool()
}

class HermesOutcome(addressBits: Int) extends Bundle {
  val addr = UInt(addressBits.W)
  val offchip = Bool()
  val lookupMiss = Bool()
  val merged = Bool()
  val trainable = Bool()
}

class HermesTraining extends Bundle {
  val score = SInt(10.W)
  val predicted = Bool()
  val offchip = Bool()
  val issued = Bool()
}

/** A best-effort sidecar: neither tracking pressure nor TXREQ pressure stalls ordinary prefetches.
  * Known return provenance trains memory-vs-cache service; unknown/error/merge-only outcomes never train.
  * Every tracked candidate retains its prediction-time state, including negative predictions.
  */
class HermesL2Filter(addressBits: Int, outcomeCount: Int, contextBits: Int = 32) extends Module {
  require(addressBits >= 32)
  require(outcomeCount > 0)
  require(contextBits > 0)
  private val Entries = 16
  private val Tables = 5
  private val TableBits = 8
  private val WeightBits = 6

  val io = IO(new Bundle {
    val enable = Input(Bool())
    val issueBlocked = Input(Bool())
    val activation = Input(SInt(10.W))
    val trainingNegative = Input(SInt(10.W))
    val trainingPositive = Input(SInt(10.W))
    val candidate = Flipped(Valid(new HermesCandidate(addressBits, contextBits)))
    val outcomes = Flipped(Vec(outcomeCount, Valid(new HermesOutcome(addressBits))))
    val issue = Decoupled(UInt(addressBits.W))
    val training = Output(Valid(new HermesTraining))
    val trackingFull = Output(Bool())
    val trainingUnknown = Output(Bool())
    val issueDrop = Output(Bool())
    val timedOut = Output(UInt(log2Ceil(Entries + 1).W))
  })

  val weights = Seq.fill(Tables)(RegInit(VecInit(Seq.fill(1 << TableBits)(0.S(WeightBits.W)))))
  val valid = RegInit(VecInit(Seq.fill(Entries)(false.B)))
  val done = RegInit(VecInit(Seq.fill(Entries)(false.B)))
  val addr = Reg(Vec(Entries, UInt(addressBits.W)))
  val indices = Reg(Vec(Entries, Vec(Tables, UInt(TableBits.W))))
  val savedScore = Reg(Vec(Entries, SInt(10.W)))
  val prediction = Reg(Vec(Entries, Bool()))
  val label = Reg(Vec(Entries, Bool()))
  val labelValid = Reg(Vec(Entries, Bool()))
  val issued = Reg(Vec(Entries, Bool()))
  val lookedUp = Reg(Vec(Entries, Bool()))
  val attempted = Reg(Vec(Entries, Bool()))
  val awaitingIssue = Reg(Vec(Entries, Bool()))
  val age = Reg(Vec(Entries, UInt(16.W)))
  val serial = RegInit(0.U(32.W))
  val identity = Reg(Vec(Entries, UInt(32.W)))

  // Reference policy: 16 exact-address recent-hit entries, 255-cycle age, free-slot
  // insertion only. Only known on-chip outcomes count as served; merges do not.
  val hitValid = RegInit(VecInit(Seq.fill(Entries)(false.B)))
  val hitAddr = Reg(Vec(Entries, UInt(addressBits.W)))
  val hitAge = RegInit(VecInit(Seq.fill(Entries)(0.U(8.W))))
  for (i <- 0 until Entries) {
    when(hitValid(i)) {
      when(hitAge(i) === 0.U) {
        hitValid(i) := false.B
      }.otherwise {
        hitAge(i) := hitAge(i) - 1.U
      }
    }
  }
  // Reserve a distinct free slot for each simultaneous outcome; no eviction of valid history.
  var hitFreeMask: UInt = VecInit(hitValid.map(v => !v)).asUInt
  for (event <- io.outcomes) {
    val insert = event.valid && !event.bits.lookupMiss && !event.bits.offchip &&
      !event.bits.merged && event.bits.trainable && hitFreeMask.orR
    val hitSlot = PriorityEncoder(hitFreeMask)
    when(insert) {
      hitValid(hitSlot) := true.B
      hitAddr(hitSlot) := event.bits.addr
      hitAge(hitSlot) := 255.U
    }
    hitFreeMask = hitFreeMask & ~Mux(insert, UIntToOH(hitSlot, Entries), 0.U(Entries.W))
  }

  def fold(value: UInt): UInt = {
    val x = value.pad(32)
    x(7, 0) ^ x(15, 8) ^ x(23, 16) ^ x(31, 24)
  }
  val a = io.candidate.bits.addr
  val context = io.candidate.bits.context
  val candidateIndices = VecInit(Seq(
    fold(context ^ a),
    fold(context ^ (a >> 6)),
    fold(a ^ (a >> 12)),
    fold(a + (a >> 6)),
    fold(context ^ a ^ io.candidate.bits.source)
  ))
  val score = Wire(SInt(10.W))
  score := (0 until Tables).map(t => weights(t)(candidateIndices(t))).reduce(_ +& _)
  val predicted = score > io.activation
  val duplicate = VecInit((0 until Entries).map(i => valid(i) && addr(i) === a)).asUInt.orR
  val recentHit = VecInit((0 until Entries).map(i => hitValid(i) && hitAddr(i) === a)).asUInt.orR
  val free = VecInit(valid.map(v => !v))
  val slot = PriorityEncoder(free.asUInt)
  val allocate = io.enable && io.candidate.valid && !duplicate && free.asUInt.orR
  io.trackingFull := io.enable && io.candidate.valid && !duplicate && !free.asUInt.orR

  // Completed labels live in their original tracking slots until the one-update-per-cycle trainer
  // consumes them. Simultaneous slice outcomes therefore cannot overflow a feedback event FIFO.
  val complete = VecInit((0 until Entries).map(i => valid(i) && done(i) && !awaitingIssue(i)))
  val trainSlot = PriorityEncoder(complete.asUInt)
  val retire = io.enable && complete.asUInt.orR
  io.training.valid := retire && labelValid(trainSlot)
  io.trainingUnknown := retire && !labelValid(trainSlot)
  io.training.bits.score := savedScore(trainSlot)
  io.training.bits.predicted := prediction(trainSlot)
  io.training.bits.offchip := label(trainSlot)
  io.training.bits.issued := issued(trainSlot)
  val wrong = prediction(trainSlot) =/= label(trainSlot)
  val inWindow = savedScore(trainSlot) >= io.trainingNegative && savedScore(trainSlot) <= io.trainingPositive
  when(retire) {
    valid(trainSlot) := false.B
    when(labelValid(trainSlot) && (wrong || inWindow)) {
      for (t <- 0 until Tables) {
        val index = indices(trainSlot)(t)
        val next = weights(t)(index) + Mux(label(trainSlot), 1.S(WeightBits.W), (-1).S(WeightBits.W))
        weights(t)(index) := Mux(next > 15.S, 15.S, Mux(next < (-16).S, (-16).S, next))
      }
    }
  }

  val expired = Wire(Vec(Entries, Bool()))
  for (i <- 0 until Entries) {
    expired(i) := valid(i) && !done(i) && age(i) === 0.U
    when(valid(i) && !done(i)) {
      when(expired(i)) {
        valid(i) := false.B // Timeout is unknown, never a fabricated negative label.
      }.otherwise {
        age(i) := age(i) - 1.U
      }
      val lookup = io.outcomes.map(e => e.valid && e.bits.lookupMiss && e.bits.addr === addr(i)).reduce(_ || _)
      when(lookup) { lookedUp(i) := true.B }
      val matches = VecInit(io.outcomes.map(e => e.valid && !e.bits.lookupMiss && e.bits.addr === addr(i)))
      when(matches.asUInt.orR) {
        done(i) := true.B
        // A known on-chip outcome wins over a simultaneous memory label.
        // Any unknown outcome conservatively suppresses this training update.
        labelValid(i) := !VecInit(io.outcomes.zip(matches).map {
          case (e, m) => m && !e.bits.trainable
        }).asUInt.orR
        label(i) := !VecInit(io.outcomes.zip(matches).map {
          case (e, m) => m && !e.bits.offchip
        }).asUInt.orR
        valid(i) := true.B
      }
    }
    when(!io.enable) {
      valid(i) := false.B
    }
  }
  io.timedOut := Mux(io.enable, PopCount(expired), 0.U)

  val immediate = VecInit(io.outcomes.map(e => e.valid && !e.bits.lookupMiss && e.bits.addr === a))
  val immediateMiss = io.outcomes.map(e => e.valid && e.bits.lookupMiss && e.bits.addr === a).reduce(_ || _)
  when(allocate) {
    valid(slot) := true.B
    done(slot) := immediate.asUInt.orR
    addr(slot) := a
    indices(slot) := candidateIndices
    savedScore(slot) := score
    prediction(slot) := predicted
    labelValid(slot) := !VecInit(io.outcomes.zip(immediate).map {
      case (e, m) => m && !e.bits.trainable
    }).asUInt.orR
    label(slot) := !VecInit(io.outcomes.zip(immediate).map {
      case (e, m) => m && !e.bits.offchip
    }).asUInt.orR
    issued(slot) := false.B
    lookedUp(slot) := io.candidate.bits.alreadyMiss || immediateMiss
    attempted(slot) := recentHit // Retain the prediction for training, but suppress speculative issue.
    awaitingIssue(slot) := false.B
    age(slot) := 65535.U
    identity(slot) := serial
    serial := serial + 1.U
  }

  class IssueEntry extends Bundle {
    val addr = UInt(addressBits.W)
    val slot = UInt(log2Ceil(Entries).W)
    val identity = UInt(32.W)
  }
  val issueQueue = Module(new Queue(new IssueEntry, entries = 4))
  // Demand candidates already carry a confirmed L2 miss. Other candidates must observe
  // their real directory miss; hits and accepted MSHR/ReqBuf duplicates terminate without issue.
  val eligible = VecInit((0 until Entries).map { i =>
    val terminal = io.outcomes.map(e => e.valid && !e.bits.lookupMiss && e.bits.addr === addr(i)).reduce(_ || _)
    valid(i) && !done(i) && age(i) =/= 0.U && lookedUp(i) && prediction(i) && !attempted(i) && !terminal
  })
  val issueSlot = PriorityEncoder(eligible.asUInt)
  issueQueue.io.enq.valid := io.enable && !io.issueBlocked && eligible.asUInt.orR
  issueQueue.io.enq.bits.addr := addr(issueSlot)
  issueQueue.io.enq.bits.slot := issueSlot
  issueQueue.io.enq.bits.identity := identity(issueSlot)
  when(issueQueue.io.enq.valid) {
    attempted(issueSlot) := true.B
    awaitingIssue(issueSlot) := issueQueue.io.enq.ready
  }
  io.issueDrop := issueQueue.io.enq.valid && !issueQueue.io.enq.ready
  io.issue.valid := io.enable && issueQueue.io.deq.valid
  io.issue.bits := issueQueue.io.deq.bits.addr
  issueQueue.io.deq.ready := !io.enable || io.issue.ready
  val sent = issueQueue.io.deq.bits
  when(io.issue.fire && valid(sent.slot) && identity(sent.slot) === sent.identity) {
    issued(sent.slot) := true.B
    awaitingIssue(sent.slot) := false.B
  }
}

/** Fire-and-forget CHI hint: no MSHR, RetryAck, CompAck, RXRSP or RXDAT ownership. */
class HermesPrefetchTgt(implicit p: Parameters) extends PrefetchModule with HasCHIOpcodes {
  val io = IO(new Bundle {
    val addr = Flipped(Decoupled(UInt(fullAddressBits.W)))
    val txreq = Decoupled(new CHIREQ)
  })
  io.txreq.valid := io.addr.valid
  io.addr.ready := io.txreq.ready
  io.txreq.bits := 0.U.asTypeOf(new CHIREQ)
  io.txreq.bits.opcode := PrefetchTgt
  io.txreq.bits.addr := io.addr.bits
  io.txreq.bits.tgtID := SAM(sam).lookup(io.addr.bits)
  io.txreq.bits.size := log2Ceil(blockBytes).U
  // CoupledL2 installs a reserved no-response TxnID after arbitration.
  io.txreq.bits.allowRetry := false.B
  io.txreq.bits.expCompAck := false.B
  io.txreq.bits.ns := enableNS.B
  io.txreq.bits.order := OrderEncodings.None
  io.txreq.bits.memAttr := MemAttr(cacheable = true.B, allocate = false.B, device = false.B, ewa = true.B)
  io.txreq.bits.mpam.foreach(_ := MPAM(io.txreq.bits.ns))
}
