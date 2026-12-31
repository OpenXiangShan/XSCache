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
import utility.{MemReqSource, XSPerfAccumulate}

// L2-only estimator. Never use a stash response as a training signal.
class FpopShadow(limit: Boolean)(implicit p: Parameters) extends PrefetchModule {
  val io = IO(new Bundle {
    val drop = Flipped(Valid(new StashPrefetchReq))
    val demand = Flipped(Valid(new Bundle {
      val addr = UInt(fullAddressBits.W)
      val readMiss = Bool()
    }))
    val epoch = Input(Bool())
    val available = Input(Bool())
    val stash = Valid(new StashPrefetchReq)
  })

  private val sources = Seq(
    MemReqSource.Prefetch2L2Stream, MemReqSource.Prefetch2L2Stride, MemReqSource.Prefetch2L2Berti,
    MemReqSource.Prefetch2L2SMS, MemReqSource.Prefetch2L2BOP, MemReqSource.Prefetch2L2PBOP,
    MemReqSource.Prefetch2L2TP, MemReqSource.Prefetch2L2CDP
  )
  private val entries = 1024
  private val lineBits = fullAddressBits - offsetBits
  class Sample extends Bundle {
    val line = UInt(lineBits.W)
    val source = UInt(MemReqSource.reqSourceBits.W)
    val start = UInt(15.W)
  }
  // Fold all physical line bits, keeping the holdout decision independent of the index.
  def hash(line: UInt): UInt = line.asBools.grouped(13).map(x => VecInit(x).asUInt.pad(13)).reduce(_ ^ _)
  val now = RegInit(0.U(15.W))
  now := now + 1.U
  val table = Mem(entries, new Sample)
  val live = RegInit(0.U(entries.W))
  val seen = RegInit(0.U(entries.W))
  val useful = RegInit(0.U(entries.W))
  val line = io.drop.bits.addr >> offsetBits
  val key = hash(line)
  val slot = key(9, 0)
  val holdout = key(12, 10) === 0.U
  val duplicate = live(slot) && table(slot).line === line
  val insert = io.drop.valid && holdout && !duplicate
  when(insert) {
    val sample = Wire(new Sample)
    sample.line := line
    sample.source := io.drop.bits.pfSource
    sample.start := now
    table.write(slot, sample)
  }

  // First observed demand only. MainPipe marks mergeA as a hit, not a new miss.
  val demandLine = io.demand.bits.addr >> offsetBits
  val index = hash(demandLine)(9, 0)
  val entry = table(index)
  val age = now - entry.start
  val first = io.demand.valid && live(index) && !seen(index) && entry.line === demandLine && age < 8192.U
  val positive = first && io.demand.bits.readMiss && age >= 512.U

  // One retirement slot per cycle, so every sample expires before timestamp wrap.
  // Overwrites of immature samples are censored, not trained as failures.
  val scan = now(9, 0)
  val oldest = table(scan)
  val mature = live(scan) && (now - oldest.start) >= 8192.U
  val writeMask = Mux(insert, UIntToOH(slot, entries), 0.U)
  val expireMask = Mux(mature, UIntToOH(scan, entries), 0.U)
  val matchMask = UIntToOH(index, entries)
  live := (live & ~expireMask) | writeMask
  seen := (seen | Mux(first, matchMask, 0.U)) & ~writeMask
  useful := (useful | Mux(positive, matchMask, 0.U)) & ~writeMask
  XSPerfAccumulate("shadow_insert", insert)
  XSPerfAccumulate("shadow_censored", insert && live(slot) && !(mature && slot === scan))
  XSPerfAccumulate("shadow_mature", mature)
  XSPerfAccumulate("shadow_useful", mature && useful(scan))

  val eligible = sources.map { source =>
    val history = RegInit(0.U(64.W))
    val count = RegInit(0.U(7.W))
    val idle = RegInit(0.U(5.W))
    when(mature && oldest.source === source.id.U) {
      history := Cat(history(62, 0), useful(scan))
      when(count < 64.U) { count := count + 1.U }
      idle := 0.U
    }.elsewhen(io.epoch && count.orR) {
      idle := idle + 1.U
      when(idle.andR) {
        count := 0.U
        history := 0.U
      }
    }
    val good = count >= 16.U && (PopCount(history) << 3) >= count
    io.drop.bits.pfSource === source.id.U && good
  }.reduce(_ || _)

  val candidate = io.drop.valid && !holdout && eligible
  val cooldown = RegInit(0.U(6.W))
  val limited = limit.B && cooldown.orR
  io.stash.valid := candidate && io.available && !limited
  io.stash.bits := io.drop.bits
  when(io.stash.valid) { cooldown := 63.U }
    .elsewhen(cooldown.orR) { cooldown := cooldown - 1.U }
  XSPerfAccumulate("shadow_eligible", candidate)
  XSPerfAccumulate("shadow_busy", candidate && !io.available)
  XSPerfAccumulate("shadow_limited", candidate && io.available && limited)
  XSPerfAccumulate("shadow_stash", io.stash.valid)
  assert(!io.stash.valid || (!holdout && io.available && !limited))
}
