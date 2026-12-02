// Copyright (c) 2026 Institute of Computing Technology, Chinese Academy of Sciences
// XiangShan is licensed under Mulan PSL v2. See LICENSE for more details.

package xscache.coupledL2.prefetch.compoundBop

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import utility.XSPerfAccumulate
import utility.sram.SRAMTemplate
import xscache.coupledL2.prefetch.PrefetchModule

/** One query across all planes, with one independently reserved prediction/write pipe per plane. */
class StudentFilterTable(cp: CompoundBOPParameters)(implicit p: Parameters) extends PrefetchModule {
  private val slots = cp.totalStudentSlots
  private val rows = cp.studentFilterRows
  private val rowBits = cp.studentFilterRowBits
  private val bitBits = log2Ceil(cp.studentFilterEntryBits)
  private val hashBits = cp.studentFilterIdxBits - 9
  require(cp.studentHashAddrBits > offsetBits + 6, "studentHashAddrBits must leave at least seven line-address bits")
  require(
    hashBits <= cp.studentHashAddrBits - offsetBits - 6,
    "studentFilterTableBits requires too many hash bits for studentHashAddrBits"
  )

  val io = IO(new Bundle {
    val queryReq = Flipped(Decoupled(UInt(fullVAddrBits.W)))
    val queryResp = Valid(UInt(slots.W))
    val delayed = Flipped(Decoupled(UInt(fullVAddrBits.W)))
    val pool = Flipped(Vec(slots, Valid(SInt(cp.offsetWidth.W))))
    val clear = Input(Bool())
    val idle = Output(Bool())
  })

  private def filterIndex(addr: UInt): UInt = {
    // Hashing truncates only the coverage address, never the actual prefetch address.
    val truncated = addr.pad(cp.studentHashAddrBits)(cp.studentHashAddrBits - 1, 0)
    val line = truncated(cp.studentHashAddrBits - 1, offsetBits)
    val groups = (6 until line.getWidth by hashBits).map { lo =>
      line(math.min(lo + hashBits - 1, line.getWidth - 1), lo).pad(hashBits)
    }
    Cat(groups.reduce(_ ^ _), line(8, 0))
  }

  private def rowIndex(index: UInt): UInt = {
    if (rows == 1) 0.U(rowBits.W) else index(cp.studentFilterIdxBits - 1, bitBits)
  }

  private def bitIndex(index: UInt): UInt = { if (bitBits == 0) 0.U(1.W) else index(bitBits - 1, 0) }

  private def addOffset(addr: UInt, offset: SInt): (UInt, Bool) = {
    val sum = Cat(0.U(2.W), addr).asSInt +& (offset.pad(fullVAddrBits + 2) << offsetBits)
    val valid = sum >= 0.S && (sum.asUInt >> fullVAddrBits) === 0.U
    (sum.asUInt(fullVAddrBits - 1, 0), valid)
  }

  val tables = Seq.tabulate(slots) { i =>
    Module(new SRAMTemplate(
      UInt(cp.studentFilterEntryBits.W),
      set = rows,
      way = 1,
      singlePort = true,
      useBitmask = true,
      hasMbist = cacheParams.hasMbist,
      hasSramCtl = cacheParams.hasSramCtl
    )).suggestName(s"table_$i")
  }
  val entryValids = RegInit(VecInit(Seq.fill(slots)(0.U(rows.W))))
  val s1_valid = RegInit(VecInit(Seq.fill(slots)(false.B)))
  val s2_valid = RegInit(VecInit(Seq.fill(slots)(false.B)))
  val canPredict = Wire(Vec(slots, Bool()))
  private def usesDelay(i: Int): Boolean = cp.domains(cp.slotDomains(i)).useDelayOut
  def sourceReady(delayed: Boolean): Bool =
    (0 until slots).filter(i => usesDelay(i) == delayed)
      .map(i => !io.pool(i).valid || canPredict(i)).foldLeft(true.B)(_ && _)

  // One normal query reads every plane and reserves its immediate predictions on the same edge.
  // Delayed bases reserve their own planes independently. An s2 write owns its single port for that cycle,
  // so SRAM read ready holds the whole query until all planes can return one aligned hit mask.
  val readReady = tables.map(_.io.r.req.ready).reduce(_ && _)
  io.queryReq.ready := !io.clear && readReady && sourceReady(delayed = false)
  io.delayed.ready := !io.clear && sourceReady(delayed = true)
  val queryFire = io.queryReq.fire
  val queryIdx = filterIndex(io.queryReq.bits)
  val queryRow = rowIndex(queryIdx)
  val queryBit = RegEnable(bitIndex(queryIdx), queryFire)
  io.queryResp.valid := RegNext(queryFire, false.B)
  val hits = Wire(Vec(slots, Bool()))

  for (i <- 0 until slots) {
    val table = tables(i)
    table.io.r.req.valid := queryFire
    table.io.r.req.bits.apply(setIdx = queryRow)
    val rowValid = if (rows == 1) entryValids(i)(0) else entryValids(i)(queryRow)
    val queryValid = RegEnable(io.pool(i).valid && rowValid, queryFire)
    val bit = if (bitBits == 0) table.io.r.resp.data(0)(0) else table.io.r.resp.data(0)(queryBit)
    hits(i) := queryValid && bit

    val source = if (usesDelay(i)) io.delayed else io.queryReq
    val (target, inRange) = addOffset(source.bits, io.pool(i).bits)
    val samePage = (target >> pageOffsetBits) === (source.bits >> pageOffsetBits)
    val predict = source.fire && io.pool(i).valid && inRange && (cp.crossPage.B || samePage)
    val s1_addr = RegEnable(target, predict)
    val s1_idx = filterIndex(s1_addr)

    // s1 holds the predicted address and s2 holds the hashed write. Each stage can accept a replacement
    // on the edge its old value advances. Backpressure holds the address and command until they advance.
    val s2_ready = !s2_valid(i) || table.io.w.req.ready
    canPredict(i) := !s1_valid(i) || s2_ready
    when(canPredict(i)) { s1_valid(i) := predict }
    when(s2_ready) { s2_valid(i) := s1_valid(i) }
    val loadCmd = s1_valid(i) && s2_ready
    val row = RegEnable(rowIndex(s1_idx), loadCmd)
    val data = RegEnable(UIntToOH(bitIndex(s1_idx), cp.studentFilterEntryBits), loadCmd)
    val entryValid = if (rows == 1) entryValids(i)(0) else entryValids(i)(row)
    // Phase clear resets just the row-valid bits. The first write replaces the entire stale row
    // with one set bit. Later writes select just their bit so earlier predictions survive.
    val mask = Mux(entryValid, data, Fill(cp.studentFilterEntryBits, true.B))
    table.io.w.req.valid := s2_valid(i)
    table.io.w.req.bits.apply(data = data, setIdx = row, waymask = 1.U, bitmask = mask)
    when(table.io.w.req.fire) {
      entryValids(i) := (if (rows == 1) 1.U else entryValids(i).bitSet(row, true.B))
    }
    assert(!predict || canPredict(i), "A filter prediction must reserve its address stage")
    assert(table.io.r.req.fire === queryFire && !(queryFire && table.io.w.req.valid))
  }

  io.queryResp.bits := hits.asUInt
  io.idle := !io.queryResp.valid && !s1_valid.asUInt.orR && !s2_valid.asUInt.orR
  when(io.clear) {
    assert(io.idle, "Filter clear requires all accepted reads and writes to have drained")
    entryValids.foreach(_ := 0.U)
  }

  XSPerfAccumulate("filter_query", queryFire)
  XSPerfAccumulate("filter_write_fire", PopCount(tables.map(_.io.w.req.fire)))
  XSPerfAccumulate("filter_query_write_stall", io.queryReq.valid && s2_valid.asUInt.orR)
  XSPerfAccumulate("filter_clear", io.clear)
}
