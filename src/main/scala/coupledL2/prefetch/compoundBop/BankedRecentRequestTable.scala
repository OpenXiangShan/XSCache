// Copyright (c) 2026 Institute of Computing Technology, Chinese Academy of Sciences
// XiangShan is licensed under Mulan PSL v2. See LICENSE for more details.

package xscache.coupledL2.prefetch.compoundBop

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import utility.XSPerfAccumulate
import utility.sram.SRAMTemplate

/** One logical RR table, striped over independent single-port SRAM banks. */
class BankedRecentRequestTable(
    params: CompoundBOPParameters,
    addrBits: Int,
    offsetBits: Int,
    hasMbist: Boolean,
    hasSramCtl: Boolean
)(implicit p: Parameters)
    extends Module {
  private val rows = params.rrTableEntries / params.bankNum
  private val bankBits = log2Ceil(params.bankNum)
  private val rowBits = log2Ceil(rows)
  require(
    addrBits - offsetBits >= math.max(2 * params.rrIdxBits, params.rrIdxBits + params.rrTagBits),
    "RR addrBits must cover its hash and tag"
  )
  val io = IO(new Bundle {
    val r = Flipped(Vec(params.maxTestNum, Decoupled(new CompoundRRLookup(params, addrBits))))
    val resp = Vec(params.maxTestNum, Valid(new CompoundRRResult(params, addrBits)))
    val w = Flipped(Decoupled(UInt(addrBits.W)))
  })

  class Entry extends Bundle {
    val valid = Bool()
    val tag = UInt(params.rrTagBits.W)
  }
  private def lineAddr(addr: UInt): UInt = addr >> offsetBits
  private def idx(addr: UInt): UInt = {
    if (params.rrIdxBits == 0) 0.U(1.W)
    else {
      lineAddr(addr)(params.rrIdxBits - 1, 0) ^ lineAddr(addr)(2 * params.rrIdxBits - 1, params.rrIdxBits)
    }
  }
  private def bank(addr: UInt): UInt = if (bankBits == 0) 0.U(1.W) else idx(addr)(bankBits - 1, 0)
  private def row(addr: UInt): UInt = if (rowBits == 0) 0.U else idx(addr)(params.rrIdxBits - 1, bankBits)
  private def tag(addr: UInt): UInt = lineAddr(addr)(params.rrIdxBits + params.rrTagBits - 1, params.rrIdxBits)

  val tables = Seq.tabulate(params.bankNum) { b =>
    Module(new SRAMTemplate(
      new Entry,
      set = rows,
      way = 1,
      singlePort = true,
      shouldReset = true,
      hasMbist = hasMbist,
      hasSramCtl = hasSramCtl
    )).suggestName(s"RRbank_$b")
  }
  val laneBanks = io.r.map(r => bank(r.bits.addr))
  val readIntent = Wire(Vec(params.maxTestNum, Bool()))
  val readAccepted = Wire(Vec(params.maxTestNum, Bool()))
  val readBank = Wire(Vec(params.bankNum, Bool()))
  val bankReadData = Wire(Vec(params.bankNum, new Entry))
  def bankAt[T <: Data](v: Vec[T], b: UInt): T = if (params.bankNum == 1) v(0) else v(b)
  val initialized = VecInit(tables.map(_.io.resetDone))
  val readReady = VecInit(tables.map(_.io.r.req.ready))
  for (lane <- 0 until params.maxTestNum) {
    val previousIntent = if (lane == 0) true.B else readIntent(lane - 1)
    val previousAccepted = if (lane == 0) true.B else readAccepted(lane - 1)
    val conflict = (0 until lane).map(j => laneBanks(j) === laneBanks(lane)).foldLeft(false.B)(_ || _)
    val eligible = bankAt(initialized, laneBanks(lane)) && !conflict
    // A read offer reserves its bank ahead of the DQ write. Deciding that reservation from read.fire
    // would feed SRAM read ready back into itself through write valid. Only the granted prefix issues reads.
    readIntent(lane) := previousIntent && io.r(lane).valid && eligible
    io.r(lane).ready := previousAccepted && eligible && bankAt(readReady, laneBanks(lane))
    readAccepted(lane) := io.r(lane).fire
  }
  val writeBank = bank(io.w.bits)
  val writeReady = Wire(Vec(params.bankNum, Bool()))
  for (b <- 0 until params.bankNum) {
    val selected = VecInit((0 until params.maxTestNum).map(lane => readAccepted(lane) && laneBanks(lane) === b.U))
    readBank(b) := (0 until params.maxTestNum).map(lane => readIntent(lane) && laneBanks(lane) === b.U).reduce(_ || _)
    tables(b).io.r.req.valid := selected.asUInt.orR
    tables(b).io.r.req.bits.setIdx := Mux1H(selected, io.r.map(r => row(r.bits.addr)))
    tables(b).io.w.req.valid := io.w.valid && writeBank === b.U && !readBank(b)
    tables(b).io.w.req.bits.setIdx := row(io.w.bits)
    tables(b).io.w.req.bits.data(0).valid := true.B
    tables(b).io.w.req.bits.data(0).tag := tag(io.w.bits)
    writeReady(b) := tables(b).io.w.req.ready && !readBank(b)
    bankReadData(b) := tables(b).io.r.resp.data(0)
    assert(PopCount(selected) <= 1.U, "One RR bank cannot accept multiple reads")
    assert(!(tables(b).io.r.req.fire && tables(b).io.w.req.fire), "RR single-port read/write conflict")
    assert(selected.asUInt.orR === tables(b).io.r.req.fire, "Every accepted RR read must reach its SRAM")
  }
  io.w.ready := bankAt(writeReady, writeBank)
  assert(io.w.fire === tables.map(_.io.w.req.fire).reduce(_ || _))

  for (lane <- 0 until params.maxTestNum) {
    val s0_fire = io.r(lane).fire
    val s1_valid = RegNext(s0_fire, false.B)
    val s1_lookup = RegEnable(io.r(lane).bits, s0_fire)
    val s1_bank = RegEnable(laneBanks(lane), s0_fire)
    val s1_tag = RegEnable(tag(io.r(lane).bits.addr), s0_fire)
    val s1_data = bankAt(bankReadData, s1_bank)
    io.resp(lane).valid := RegNext(s1_valid, false.B)
    io.resp(lane).bits.lookup := RegEnable(s1_lookup, s1_valid)
    io.resp(lane).bits.hit := RegEnable(s1_data.valid && s1_data.tag === s1_tag, s1_valid)
  }
  XSPerfAccumulate("rr_writes", io.w.fire)
  XSPerfAccumulate("rr_read_blocked_writes", io.w.valid && bankAt(readBank, writeBank))
  XSPerfAccumulate("rr_write_wait", io.w.valid && !io.w.ready)
}
