package oceanus.l2

import chisel3._
import chisel3.util._
import utility._
import oceanus.l2._
import oceanus.compactchi._
import xscache.coupledL2.utils.GatedSplittedSRAM
import org.chipsalliance.cde.config.Parameters
import utility.mbist.MbistPipeline

// ══════════════════════════════════════════════════════════════════════
// L2DataStorage companion object (shared interface)
// ══════════════════════════════════════════════════════════════════════

object L2DataStorage {
  class EarlyRead(implicit val p: Parameters) extends Bundle with HasL2Params {
    val set = UInt(setBits.W)
    val way = UInt(wayBits.W)
    val owner = UInt(log2Ceil(nMSHR).W)
  }

  class WbDone(implicit val p: Parameters) extends Bundle with HasL2Params {
    val set = UInt(setBits.W)
    val way = UInt(wayBits.W)
  }

  class PathTSHRToDataStorageUOPs extends Bundle {
    val DSBufAheadRd = Bool()
    val DSBufRd      = Bool()
    val DSBufWb      = Bool()
  }

  class PathTSHRToDataStorage(implicit val p: Parameters)
      extends PathTSHRToDataStorageUOPs with HasL2Params {
    val TSHRID = UInt(mshrIndexWidth.W)
    val WAY      = UInt(wayBits.W)
    val SET      = UInt(setBits.W)
    val DATA     = UInt(512.W)
  }

  class PathDataStorageToTSHRUOPs(implicit p: Parameters) extends Bundle {
    val DSBufAheadRdArbComp = Bool()
    val DSBufAheadRdResp    = Bool()
    val DSBufRdArbComp      = Bool()
    val DSBufRdResp         = Bool()
    val DSBufWbArbComp      = Bool()
    val DSBufWbLaunch       = Option.when(p(L2ParamsKey).enableHOHA)(Bool())  // registered grant, valid on WB data capture
    val DSBufWbComp         = Bool()
  }

  class PathDataStorageToTSHR(implicit val p: Parameters)
      extends PathDataStorageToTSHRUOPs with HasL2Params {
    val TSHRID = UInt(mshrIndexWidth.W)
    val DATA     = UInt(512.W)
    val WAY      = UInt(4.W)    // TODO: parameterize with L2 way count
  }

  def parallelPrefixOr(valids: UInt): UInt = {
    val width = valids.getWidth
    var prefix = VecInit((0 until width).map(i => valids(i)))
    var distance = 1
    while (distance < width) {
      val previous = prefix
      prefix = VecInit((0 until width).map { i =>
        if (i >= distance) previous(i) | previous(i - distance) else previous(i)
      })
      distance <<= 1
    }
    prefix.asUInt
  }

  def parallelFirstOne(valids: UInt): (UInt, Bool) = {
    val width = valids.getWidth
    val prefix = parallelPrefixOr(valids)
    val first = VecInit((0 until width).map { i =>
      if (i == 0) valids(0) else valids(i) && !prefix(i - 1)
    }).asUInt
    (first, prefix(width - 1))
  }

  def exactRoundRobinOneHot(upperMask: UInt, requests: UInt): UInt = {
    require(upperMask.getWidth == requests.getWidth)
    val upper = requests & upperMask
    val upperFirst = parallelFirstOne(upper)
    val wrapFirst = parallelFirstOne(requests)
    Mux(upperFirst._2, upperFirst._1, wrapFirst._1)
  }

  def upperNext(winner: UInt): UInt = {
    val width = winner.getWidth
    if (width == 1) {
      0.U(1.W)
    } else {
      val prefix = parallelPrefixOr(winner)
      Cat(prefix(width - 2, 0), 0.U(1.W))
    }
  }
}

// ══════════════════════════════════════════════════════════════════════
// Internal SRAM bundles (not exposed outside DataStorage)
// ══════════════════════════════════════════════════════════════════════

class DSRequest(implicit val p: Parameters) extends Bundle with HasL2Params {
  val way = UInt(wayBits.W)
  val set = UInt(setBits.W)
  val wen = Bool()
}

class DSBeat(implicit val p: Parameters) extends Bundle with HasL2Params {
  val data = UInt((beatBytes * 8).W)
}

class DSBlock(implicit val p: Parameters) extends Bundle with HasL2Params {
  val data = UInt(blockBits.W)
}

class IssuedDSControl(implicit val p: Parameters) extends Bundle with HasL2Params {
  val set = UInt(setBits.W)
  val way = UInt(wayBits.W)
  val wen = Bool()
  val owner = UInt(log2Ceil(nMSHR).W)
  val isRead = Bool()
  val isRd = Bool()
}

class IssuedDSReq(implicit override val p: Parameters) extends IssuedDSControl {
  val wdata = UInt(blockBits.W)
}

class DSECCBankBlock(implicit val p: Parameters) extends Bundle with HasL2Params {
  val data = if (enableDataECC) {
    UInt((encDataPadBits + encBankBits * dataBankSplit).W)
  } else {
    UInt((dataBankBits * dataBankSplit).W)
  }
}

// ══════════════════════════════════════════════════════════════════════
// DataStorageSRAM: physical SRAM wrapper (MCP2) — internal use only
// ══════════════════════════════════════════════════════════════════════
//
// Timing contract (enforced by assertions):
//   io.en    high for exactly ONE cycle (N); must NOT be high two cycles
//            in a row — gates the SRAM clock.
//   io.req / io.wdata must hold UNCHANGED for TWO cycles (N and N+1).
//   io.rdata is valid at cycle N+2 (readMCP2 latency = 2).

class DataStorageSRAM(implicit val p: Parameters) extends Module with HasL2Params {
  val io = IO(new Bundle {
    val en    = Input(Bool())
    val error = Output(Bool())
    val req   = Flipped(ValidIO(new DSRequest))
    val rdata = Output(new DSBlock)
    val wdata = Input(new DSBlock)
    val debugReadFire = Output(Bool())
  })

  val array = Module(new GatedSplittedSRAM(
    gen           = new DSECCBankBlock,
    set           = blocks,
    way           = 1,
    dataSplit     = dataBankSplit,
    singlePort    = true,
    readMCP2      = true,
    hasMbist      = paramL2.hasMbist,
    hasSramCtl    = paramL2.hasSramCtl,
    extraHold     = true,
    suffix        = Some("l2_dat"),
    withClockGate = true
  ))
  array.io_en := io.en

  private val mbistPl =
    MbistPipeline.PlaceMbistPipeline(1, "L2DataStorage", paramL2.hasMbist)

  val arrayIdx = Cat(io.req.bits.way, io.req.bits.set)
  val wen = io.req.valid &&  io.req.bits.wen
  val ren = io.req.valid && !io.req.bits.wen
  val readFire = io.en && ren

  // ── Write path ────────────────────────────────────────────────────
  val arrayWrite = Wire(new DSECCBankBlock)
  val arrayWriteData = if (enableDataECC) {
    // NOTE: if encDataPadBits == 0, 0.U(0.W) is zero-width; Cat tolerates it.
    Cat(
      0.U(encDataPadBits.W),
      Cat(VecInit(Seq.tabulate(dataBankSplit)(i =>
        io.wdata.data(dataBankBits * (i + 1) - 1, dataBankBits * i)
      )).map(data => cacheParams.dataCode.encode(data)))
    )
  } else {
    io.wdata.data
  }
  arrayWrite.data := arrayWriteData

  // ── Read path ─────────────────────────────────────────────────────
  val arrayRead    = array.io.r.resp.data(0)
  val dataRead     = Wire(new DSBlock)
  val bankDataRead = if (enableDataECC) {
    Cat(VecInit(Seq.tabulate(dataBankSplit)(i =>
      arrayRead.data(
        encBankBits * (i + 1) - 1,
        encBankBits * i
      )(dataBankBits - 1, 0)
    )))
  } else {
    arrayRead.data
  }
  dataRead.data := bankDataRead

  // waymask = 1.U is structural: SRAM instantiated with way = 1
  // (way dimension folded into arrayIdx = Cat(way, set)). Do NOT parameterise.
  array.io.w.apply(wen, arrayWrite, arrayIdx, 1.U)
  array.io.r.apply(ren, arrayIdx)

  // ── ECC error (valid 2 cycles after read request) ─────────────────
  val error = if (enableDataECC) {
    VecInit(Seq.tabulate(dataBankSplit)(i =>
      arrayRead.data(encBankBits * (i + 1) - 1, encBankBits * i)
    )).map(data => cacheParams.dataCode.decode(data).error).reduce(_ | _) &&
      RegNext(RegNext(readFire))
  } else {
    false.B
  }

  io.rdata := dataRead
  io.error  := error
  io.debugReadFire := readFire

  // ── MCP2 timing-contract assertions ──────────────────────────────
  val pastEn = RegNext(io.en, false.B)
  assert(!io.en || !pastEn,
    "DataStorageSRAM: continuous SRAM enable prohibited under MCP2")
  assert(!(pastEn && (io.req.asUInt =/= RegNext(io.req.asUInt))),
    "DataStorageSRAM: request changed during MCP2 hold cycle")
  assert(!(pastEn && (io.wdata.asUInt =/= RegNext(io.wdata.asUInt))),
    "DataStorageSRAM: write data changed during MCP2 hold cycle")
}

// ══════════════════════════════════════════════════════════════════════
// DataStorage (with integrated DSArbiter)
// ══════════════════════════════════════════════════════════════════════
//
// Each TSHR connects one-to-one: io.fromTSHR(i) / io.toTSHR(i).
//
// HOHA gives open slots to registered reads. A WB can use an SRAM launch
// cycle, but only once while a read waits. A fresh S4 hit can take an
// open slot before a WB if neither registered read class is waiting.
// Ordinary and ahead reads alternate when both remain pending. With HOHA
// disabled, WB wins until a read reaches its starvation threshold.
//
// MCP2 read flow:
//   cycle N:   grant → capture issuedReq_r and assert ArbComp
//   cycle N+1: registered SRAM enable
//   cycle N+2: enable low; second hold cycle
//   cycle N+3: RdResp / AheadRdResp with aligned owner/way/data
//   cycle N+4: registered DSReadFSM.Done
//
// Pipelined WB flow:
//   cycle N:   grant/ArbComp; capture the one-hot arbitration winner
//   cycle N+1: registered winner selects the accepted TSHR's held write data
//   cycle N+2: capture the SRAM input holding registers; launch and assert WbComp
//   cycle N+3: enable low; second hold cycle
//
// A pending WB blocks new grants. A new WB grant may overlap an SRAM launch;
// read grants remain excluded from launch cycles. Every SRAM input comes
// directly from a register, and enabled requests retain the two-cycle cadence.

class DataStorage(implicit val p: Parameters) extends Module with HasL2Params {

  val io = IO(new Bundle {
    val allocationOrder = Option.when(paramL2.enableHOHA)(Input(L2TSHRAge.matrix(nMSHR)))
    val fromTSHR = Input(Vec(nMSHR, new L2DataStorage.PathTSHRToDataStorage))
    val earlyRead = Option.when(paramL2.enableEarlyDSRead)(Flipped(Decoupled(new L2DataStorage.EarlyRead)))
    val toTSHR   = Output(Vec(nMSHR, new L2DataStorage.PathDataStorageToTSHR))
    val error    = Output(Bool())
    val debugWinIdx = Output(UInt(log2Ceil(nMSHR).W))
    val debugReqSet = Output(UInt(setBits.W))
    val debugReqWay = Output(UInt(wayBits.W))
    val debugReqWen = Output(Bool())
    val debugReqPrevSet = Output(UInt(setBits.W))
    val debugReqPrevWay = Output(UInt(wayBits.W))
    val debugReqPrevWen = Output(Bool())
    val debugDatReqSet = Output(UInt(32.W))
    val debugDatReqWay = Output(UInt(32.W))
    val debugDatReqWen = Output(Bool())
    val debugTsReqSet = Output(Vec(nMSHR, UInt(32.W)))
    val debugTsReqWay = Output(Vec(nMSHR, UInt(32.W)))
    val debugTsReqWen = Output(Vec(nMSHR, Bool()))
  })

  // ── Instantiate physical SRAM ─────────────────────────────────────
  val sram = Module(new DataStorageSRAM)

  // ══════════════════════════════════════════════════════════════════
  // MCP2 stall logic
  // ══════════════════════════════════════════════════════════════════

  val anyGrant       = Wire(Bool())
  val launchNow      = Wire(Bool())
  val sramEn_r       = RegInit(false.B)
  val wbPending      = RegInit(false.B)
  val sramReqHold_r  = RegNext(sramEn_r, false.B)
  val sramReqValid_r = RegNext(launchNow || sramEn_r, false.B)
  val canIssueWb     = !wbPending
  val canIssue       = !wbPending && !sramEn_r

  // ── Decode requests (gated by canIssue) ──────────────────────────
  val wbVec      = VecInit(io.fromTSHR.map(_.DSBufWb      && canIssueWb))
  val rdVec      = VecInit(io.fromTSHR.map(_.DSBufRd      && canIssue))
  val aheadRdVec = VecInit(io.fromTSHR.map(_.DSBufAheadRd && canIssue))
  val rawWbMask      = VecInit(io.fromTSHR.map(_.DSBufWb)).asUInt
  val rawRdMask      = VecInit(io.fromTSHR.map(_.DSBufRd)).asUInt
  val rawAheadRdMask = VecInit(io.fromTSHR.map(_.DSBufAheadRd)).asUInt

  val anyWb      = wbVec.asUInt.orR
  val anyRd      = rdVec.asUInt.orR
  val anyAheadRd = aheadRdVec.asUInt.orR
  val anyLevel2  = anyRd || anyAheadRd

  // ── Class arbitration ─────────────────────────────────────────────
  // The S4 hit can pass an unaccepted WB only with HOHA. Neither policy
  // may displace a registered read or change the SRAM launch cadence.
  io.earlyRead.foreach { early =>
    val slotOpen = canIssue && !anyLevel2
    early.ready := (if (paramL2.enableHOHA) slotOpen else slotOpen && !anyWb)
  }
  val grantEarlyRd = io.earlyRead.map(_.fire).getOrElse(false.B)
  val grantWb = Wire(Bool())
  val grantRd = Wire(Bool())
  val grantAheadRd = Wire(Bool())
  val rawAnyRd = rawRdMask.orR
  val rawAnyAheadRd = rawAheadRdMask.orR
  val rawLevel2WinIsRd = Wire(Bool())

  if (paramL2.enableHOHA) {
    // Read requests are masked during an SRAM launch, but a WB can be
    // accepted there. Count that bypass using the raw read requests so a
    // train of writes cannot keep all future read slots masked.
    val rawReadPending = rawAnyRd || rawAnyAheadRd
    val ds_read_owed = RegInit(false.B)
    val ds_ahead_turn = RegInit(false.B)

    val wbWins = anyWb && !grantEarlyRd && (!rawReadPending || (sramEn_r && !ds_read_owed))

    // Select the read payload in parallel with the SRAM eligibility check.
    rawLevel2WinIsRd := rawAnyRd && (!rawAnyAheadRd || !ds_ahead_turn)

    grantWb := wbWins
    grantRd := anyRd && (!anyAheadRd || !ds_ahead_turn)
    grantAheadRd := anyAheadRd && (!anyRd || ds_ahead_turn)
    when (!rawReadPending || grantRd || grantAheadRd) {
      ds_read_owed := false.B
    }.elsewhen (grantWb) {
      ds_read_owed := true.B
    }
    when (grantRd || grantAheadRd) {
      ds_ahead_turn := grantRd
    }

    when (RegNext(grantEarlyRd && anyWb, false.B)) {
      assert(!anyWb || grantWb, "DataStorage: early read delayed a waiting WB twice")
    }
    assert(!(grantWb && rawReadPending && ds_read_owed),
      "DataStorage: second WB bypass while a read is owed")
    assert(!(canIssue && rawReadPending && !(grantRd || grantAheadRd)),
      "DataStorage: missed a free read slot")

    XSPerfAccumulate("ds_wb_bypass", grantWb && rawReadPending)
    XSPerfAccumulate("ds_read_owed", ds_read_owed && rawReadPending)
  } else {
    val MAX_AGE = 15.U(4.W)
    // ── Starvation counters ───────────────────────────────────────────
    val ageRd      = RegInit(0.U(4.W))
    val ageAheadRd = RegInit(0.U(4.W))

    val rdStarved      = anyRd      && (ageRd      === MAX_AGE)
    val aheadRdStarved = anyAheadRd && (ageAheadRd === MAX_AGE)
    val anyStarved     = rdStarved || aheadRdStarved

    val bothStarvedToggle = RegInit(false.B)
    when(rdStarved && aheadRdStarved) { bothStarvedToggle := !bothStarvedToggle }

    // ── Level-2 winner selection ──────────────────────────────────────
    val rdWinsAge     = anyRd && (!anyAheadRd || (ageRd >= ageAheadRd))
    val level2WinIsRd = Mux(rdStarved && aheadRdStarved,
      bothStarvedToggle,
      Mux(anyStarved, rdStarved, rdWinsAge))

    val rawRdStarved  = rawAnyRd && (ageRd === MAX_AGE)
    val rawAheadRdStarved = rawAnyAheadRd && (ageAheadRd === MAX_AGE)
    val rawAnyStarved = rawRdStarved || rawAheadRdStarved
    val rawRdWinsAge  = rawAnyRd && (!rawAnyAheadRd || (ageRd >= ageAheadRd))
    // This choice is relevant only on a real read launch, where raw and gated
    // request presence are identical. It keeps launch eligibility out of the mux.
    rawLevel2WinIsRd := Mux(rawRdStarved && rawAheadRdStarved,
      bothStarvedToggle,
      Mux(rawAnyStarved, rawRdStarved, rawRdWinsAge))

    // ── Level-1 vs Level-2 ───────────────────────────────────────────
    val wbWins = anyWb && !anyStarved

    grantWb := canIssueWb &&  wbWins && anyWb
    grantRd := canIssue && !wbWins && anyLevel2 &&  level2WinIsRd && anyRd
    grantAheadRd := canIssue && !wbWins && anyLevel2 && !level2WinIsRd && anyAheadRd

    // ── Update starvation counters ────────────────────────────────────
    def incrCapped(x: UInt, cond: Bool): UInt =
      Mux(cond && (x < MAX_AGE), x + 1.U, x)

    when(grantWb) {
      ageRd      := incrCapped(ageRd,      anyRd)
      ageAheadRd := incrCapped(ageAheadRd, anyAheadRd)
    }.elsewhen(grantRd) {
      ageRd      := 0.U
      ageAheadRd := incrCapped(ageAheadRd, anyAheadRd)
    }.elsewhen(grantAheadRd) {
      ageAheadRd := 0.U
      ageRd      := incrCapped(ageRd, anyRd)
    }.otherwise {
      ageRd      := incrCapped(ageRd,      anyRd)
      ageAheadRd := incrCapped(ageAheadRd, anyAheadRd)
    }

    assert(!(grantWb && ageRd      === MAX_AGE && anyRd),
      "DataStorage: DSBufRd starved beyond MAX_AGE")
    assert(!(grantWb && ageAheadRd === MAX_AGE && anyAheadRd),
      "DataStorage: DSBufAheadRd starved beyond MAX_AGE")
    assert(!(grantRd && ageAheadRd === MAX_AGE && anyAheadRd),
      "DataStorage: DSBufAheadRd starved beyond MAX_AGE (behind Rd)")

    XSPerfAccumulate("ds_starve_rd",       rdStarved)
    XSPerfAccumulate("ds_starve_aheadRd",  aheadRdStarved)
    XSPerfAccumulate("ds_age_rd_max",      anyRd      && ageRd      === MAX_AGE)
    XSPerfAccumulate("ds_age_aheadRd_max", anyAheadRd && ageAheadRd === MAX_AGE)
  }

  // ── Within-class arbitration ──────────────────────────────────────
  // Writes and ahead reads always rotate on grant. Ordinary reads use
  // either the slice allocation order or their own round-robin arbiter.
  private def roundRobin(mask: UInt, grant: Bool, name: String) = {
    val arb = Module(new HierarchicalFastArbiter(UInt(1.W), nMSHR, groupSize = 8, rotateOnBlock = false))
    arb.suggestName(name)
    for (i <- 0 until nMSHR) {
      arb.io.in(i).valid := mask(i)
      arb.io.in(i).bits := 0.U
    }
    arb.io.out.ready := grant
    arb
  }
  val wbRR = roundRobin(rawWbMask, grantWb, "dsWbRR")
  val aheadRdRR = roundRobin(rawAheadRdMask, grantAheadRd, "dsAheadRdRR")
  val rdRR = Option.when(!paramL2.enableHOHA)(roundRobin(rawRdMask, grantRd, "dsRdRR"))
  val rrAheadRdDebug = RegInit(0.U(log2Ceil(nMSHR).W))
  val winWbOH = wbRR.io.chosenOH
  val winRdOH = rdRR.map(_.io.chosenOH).getOrElse(L2TSHRAge.oldest(rawRdMask, io.allocationOrder.get))
  val winAheadRdOH = aheadRdRR.io.chosenOH
  val winWb = wbRR.io.chosen
  val winRd = rdRR.map(_.io.chosen).getOrElse(OHToUInt(winRdOH))
  val winAheadRd = aheadRdRR.io.chosen

  anyGrant := grantWb || grantRd || grantAheadRd || grantEarlyRd
  wbPending := grantWb
  launchNow := grantRd || grantAheadRd || grantEarlyRd || wbPending
  sramEn_r := launchNow

  // Capture the RR choice independently of the late early-read veto.
  // Only wbPending qualifies the captured winner in the following cycle.
  val winWbOH_r = RegInit(0.U(nMSHR.W))
  if (paramL2.enableHOHA) {
    winWbOH_r := winWbOH
  } else {
    when (grantWb) { winWbOH_r := winWbOH }
  }

  val readLaunchWinnerOH = Mux(rawLevel2WinIsRd, winRdOH, winAheadRdOH)
  val launchWinnerOH = Mux(wbPending, winWbOH_r, readLaunchWinnerOH)
  val readLaunchWinIdx = Mux(rawLevel2WinIsRd, winRd, winAheadRd)
  val grantedWinIdx = Mux(grantWb, winWb, Mux(grantRd, winRd, winAheadRd))
  val idleAheadRdIdx = Mux(rrAheadRdDebug === (nMSHR - 1).U, 0.U, rrAheadRdDebug + 1.U)
  val winIdx = WireDefault(Mux(anyGrant, grantedWinIdx, idleAheadRdIdx))
  val issueReadFire = grantRd || grantAheadRd
  val issueReq = Wire(new IssuedDSControl)
  issueReq.set := Mux1H(launchWinnerOH, io.fromTSHR.map(_.SET))
  issueReq.way := Mux1H(launchWinnerOH, io.fromTSHR.map(_.WAY))
  issueReq.wen := wbPending
  issueReq.owner := Mux(wbPending, OHToUInt(winWbOH_r), readLaunchWinIdx)
  issueReq.isRead := issueReadFire
  issueReq.isRd := grantRd
  // Select the address by port availability, in parallel with the hit
  // decision. Only a real grant enables capture. Use the ordinary response
  // pipeline: this is a validated hit, not a predicted-way ahead read.
  io.earlyRead.foreach { early =>
    when (early.ready) {
      issueReq.set := early.bits.set
      issueReq.way := early.bits.way
      issueReq.owner := early.bits.owner
      issueReq.isRead := true.B
      issueReq.isRd := true.B
    }
    when (early.fire) { winIdx := early.bits.owner }
  }
  val issuedReq_r = RegEnable(issueReq, 0.U.asTypeOf(issueReq), launchNow)
  val issueWdata = Mux1H(winWbOH_r, io.fromTSHR.map(_.DATA))
  val issuedWdata_r = if (paramL2.enableResetPayloadPruning) {
    RegEnable(issueWdata, wbPending)
  } else {
    RegEnable(issueWdata, 0.U(blockBits.W), wbPending)
  }

  when(grantAheadRd) { rrAheadRdDebug := winAheadRd }

  // ══════════════════════════════════════════════════════════════════
  // Drive physical SRAM (MCP2 contract)
  // ══════════════════════════════════════════════════════════════════

  sram.io.en           := sramEn_r
  sram.io.req.valid    := sramReqValid_r
  sram.io.req.bits.way := issuedReq_r.way
  sram.io.req.bits.set := issuedReq_r.set
  sram.io.req.bits.wen := issuedReq_r.wen
  sram.io.wdata.data   := issuedWdata_r

  val sramReqPrev = RegNext(sram.io.req.bits)
  io.debugWinIdx := winIdx
  io.debugReqSet := sram.io.req.bits.set
  io.debugReqWay := sram.io.req.bits.way
  io.debugReqWen := sram.io.req.bits.wen
  io.debugReqPrevSet := sramReqPrev.set
  io.debugReqPrevWay := sramReqPrev.way
  io.debugReqPrevWen := sramReqPrev.wen
  io.debugDatReqSet := issuedReq_r.set
  io.debugDatReqWay := issuedReq_r.way
  io.debugDatReqWen := issuedReq_r.wen
  io.debugTsReqSet := VecInit(io.fromTSHR.map(_.SET))
  io.debugTsReqWay := VecInit(io.fromTSHR.map(_.WAY))
  io.debugTsReqWen := VecInit(io.fromTSHR.map(_.DSBufWb))

  io.error := sram.io.error

  val sramReqHoldMismatch = sram.io.req.asUInt =/= RegNext(sram.io.req.asUInt)
  val sramReqHoldTrigger = sramReqHold_r && sramReqHoldMismatch
  assert(
    !sramReqHoldTrigger,
    "DataStorage: req fails to hold for MCP2 extraHold cycle hold=%d " +
      "req=0x%x prevReq=0x%x set=0x%x prevSet=0x%x way=0x%x prevWay=0x%x wen=%d prevWen=%d",
    sramReqHold_r,
    sram.io.req.asUInt,
    RegNext(sram.io.req.asUInt),
    sram.io.req.bits.set,
    sramReqPrev.set,
    sram.io.req.bits.way,
    sramReqPrev.way,
    sram.io.req.bits.wen,
    sramReqPrev.wen
  )
  assert(!(sramReqHold_r && !sram.io.req.valid),
    "DataStorage: request valid dropped during MCP2 hold cycle")

  // ══════════════════════════════════════════════════════════════════
  // Response pipeline (one-to-one per TSHR)
  // ══════════════════════════════════════════════════════════════════

  val grantWb_r        = RegNext(grantWb, false.B)
  val grantWb_rr       = RegNext(grantWb_r, false.B)
  val winWb_r          = RegNext(winWb)
  val winWb_rr         = RegNext(winWb_r)
  val readReqFire      = sramEn_r && issuedReq_r.isRead
  val readReqFire_r    = RegNext(readReqFire, false.B)
  val readReqIsRd_r    = RegEnable(issuedReq_r.isRd, false.B, readReqFire)
  val readReqOwner_r   = RegEnable(issuedReq_r.owner, 0.U, readReqFire)
  val readReqWay_r     = RegEnable(issuedReq_r.way, 0.U, readReqFire)
  val readReqFire_rr   = RegNext(readReqFire_r, false.B)
  val readReqIsRd_rr   = RegEnable(readReqIsRd_r, false.B, readReqFire_r)
  val readReqOwner_rr  = RegEnable(readReqOwner_r, 0.U, readReqFire_r)
  val readReqWay_rr    = RegEnable(readReqWay_r, 0.U, readReqFire_r)

  for (i <- 0 until nMSHR) {
    val t = io.toTSHR(i)
    val rdRespHit = readReqFire_rr && readReqIsRd_rr  && (readReqOwner_rr === i.U)
    val aheadRdRespHit = readReqFire_rr && !readReqIsRd_rr && (readReqOwner_rr === i.U)
    t.TSHRID            := i.U
    // ArbComp: cycle N
    t.DSBufWbArbComp      := grantWb      && winWbOH(i)
    t.DSBufWbLaunch.foreach { launch =>
      launch := wbPending && winWbOH_r(i)
      assert(launch === RegNext(t.DSBufWbArbComp, false.B))
    }
    t.DSBufRdArbComp      := grantRd      && winRdOH(i)
    t.DSBufAheadRdArbComp := grantAheadRd && winAheadRdOH(i)
    t.DSBufWbComp       := false.B
    t.DSBufRdResp       := false.B
    t.DSBufAheadRdResp  := false.B
    t.DATA              := sram.io.rdata.data
    t.WAY               := readReqWay_rr

    // WbComp: cycle N+2, aligned with the registered WB SRAM launch
    when(grantWb_rr && (winWb_rr === i.U)) { t.DSBufWbComp := true.B }

    // RdResp / AheadRdResp: cycle N+3, two cycles after the registered launch
    when(rdRespHit) { t.DSBufRdResp := true.B }
    when(aheadRdRespHit) { t.DSBufAheadRdResp := true.B }

  }

  // ══════════════════════════════════════════════════════════════════
  // Assertions
  // ══════════════════════════════════════════════════════════════════

  io.fromTSHR.zipWithIndex.foreach { case (req, i) =>
    assert(PopCount(Seq(req.DSBufWb, req.DSBufRd, req.DSBufAheadRd)) <= 1.U,
      s"DataStorage: TSHR $i asserts multiple DS operation types")
  }
  assert(PopCount(Seq(grantWb, grantRd, grantAheadRd, grantEarlyRd)) <= 1.U,
    "DataStorage: multiple grants in same cycle")
  assert(!(anyGrant && wbPending),
    "DataStorage: new grant while the registered WB winner is pending")
  assert(!((grantRd || grantAheadRd || grantEarlyRd) && sramEn_r),
    "DataStorage: read grant during registered SRAM launch cycle")
  assert(!(wbPending && sramEn_r),
    "DataStorage: WB pending and SRAM launch overlap")
  when(grantRd || grantAheadRd) {
    assert(readLaunchWinnerOH === Mux(grantRd, winRdOH, winAheadRdOH),
      "DataStorage: raw-class payload winner differs from the granted read class")
    assert(readLaunchWinIdx === Mux(grantRd, winRd, winAheadRd),
      "DataStorage: raw-class owner differs from the granted read class")
  }
  when(wbPending) {
    assert(launchWinnerOH === winWbOH_r,
      "DataStorage: WB launch winner is not the registered arbitration winner")
    assert(PopCount(winWbOH_r) === 1.U,
      "DataStorage: pending WB winner is not one-hot")
    io.fromTSHR.zipWithIndex.foreach { case (req, i) =>
      assert(!winWbOH_r(i) || req.DATA === RegNext(req.DATA),
        s"DataStorage: accepted WB data changed before registered payload capture at TSHR $i")
    }
  }
  when(grantWb_rr) {
    assert(sramEn_r && sram.io.req.valid && sram.io.req.bits.wen,
      "DataStorage: WbComp is not aligned with a valid registered SRAM write launch")
    assert(issuedWdata_r === RegNext(issueWdata),
      "DataStorage: launched WB payload differs from the registered-winner selection")
  }

  // ══════════════════════════════════════════════════════════════════
  // Perf
  // ══════════════════════════════════════════════════════════════════

  XSPerfAccumulate("ds_grant_wb",        grantWb)
  XSPerfAccumulate("ds_grant_rd",        grantRd || grantEarlyRd)
  if (paramL2.enableEarlyDSRead) XSPerfAccumulate("ds_grant_early_rd", grantEarlyRd)
  XSPerfAccumulate("ds_grant_aheadRd",   grantAheadRd)
  XSPerfAccumulate("ds_stall_mcp2",      !canIssue)
  XSPerfAccumulate("ds_idle",            !anyGrant && canIssue)
}
