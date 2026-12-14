package oceanus.l2

import chisel3._
import chisel3.util._
import chisel3.util.random.LFSR
import oceanus.chi.bundle.CHIBundleSNP
import oceanus.chi.opcode.CHIRNFOpcodesSNP
import org.chipsalliance.cde.config.Parameters
import utility._

/** Reuses PrefetchBuf's associative tags, invalid-first allocation and folded
  * random replacement. Residents are only valid + blockPA; no data service.
  * Clear is applied combinationally before lookup and allocation. An old fill
  * matching a clear cannot recreate the row on that edge.
  */
class L2PrefetchBuffer(val entries: Int, val lookupPorts: Int, val removePorts: Int = 1)
    (implicit val p: Parameters) extends Module with HasL2Params with CHIRNFOpcodesSNP {
  require(entries > 0 && lookupPorts > 0 && removePorts > 0)
  require(paramL2.blockBytes == 64)
  private val paWidth = paramL2.physicalAddrWidth - 6
  val io = IO(new Bundle {
    val lookup = Flipped(Vec(lookupPorts, Valid(UInt(paWidth.W))))
    val hit = Output(Vec(lookupPorts, Bool()))
    val fill = Flipped(Decoupled(UInt(paWidth.W)))
    val rxsnp = Flipped(Valid(new CHIBundleSNP))
    val remove = Flipped(Vec(removePorts, Valid(UInt(paWidth.W))))
    val clear = Output(Vec(removePorts + 1, Valid(UInt(paWidth.W))))
    val occupancy = Output(UInt(log2Ceil(entries + 1).W))
    val dropped = Output(Bool())
  })
  val valid = RegInit(VecInit(Seq.fill(entries)(false.B)))
  val lines = Reg(Vec(entries, UInt(paWidth.W)))
  // Exactly the original accepted Invalid snoop classification. Downgrades
  // have no history effect. CHI Addr omits PA[2:0], history omits PA[5:0].
  val invalidatingSnoop = io.rxsnp.valid && Seq(
    CHI_SnpUnique, CHI_SnpPreferUnique, CHI_SnpCleanInvalid, CHI_SnpMakeInvalid,
    CHI_SnpUniqueStash, CHI_SnpMakeInvalidStash, CHI_SnpUniqueFwd, CHI_SnpPreferUniqueFwd
  ).map(op => io.rxsnp.bits.Opcode.get === op.asUInt).reduce(_ || _)
  io.clear(0).valid := invalidatingSnoop
  io.clear(0).bits := io.rxsnp.bits.Addr.get >> 3
  io.clear.drop(1).zip(io.remove).foreach { case (out, in) => out := in }
  def killed(pa: UInt): Bool = io.clear.map(c => c.valid && c.bits === pa).reduce(_ || _)

  val remove = VecInit(lines.map(killed))
  val live = VecInit((0 until entries).map(i => valid(i) && !remove(i)))
  for (port <- 0 until lookupPorts) {
    val hits = VecInit((0 until entries).map(i =>
      io.lookup(port).valid && live(i) && lines(i) === io.lookup(port).bits))
    io.hit(port) := hits.asUInt.orR
    assert(PopCount(hits) <= 1.U, "duplicate PA in prefetch history")
  }
  val free = VecInit(live.map(!_))
  val duplicate = (0 until entries).map(i => live(i) && lines(i) === io.fill.bits).reduce(_ || _)
  val hasFree = free.asUInt.orR
  val replace = WireDefault(false.B)
  val random = LFSR(16, replace, seed = Some(BigInt(1)))
  val victimRandom = if (entries == 128) {
    val folded = random(6, 0) ^ random(13, 7) ^ random(15, 14).pad(7)
    folded ^ (folded >> 3)
  } else if (entries == 256) {
    val folded = random(7, 0) ^ random(15, 8)
    folded ^ (folded >> 3)
  } else random
  val target = Mux(hasFree, PriorityEncoderOH(free.asUInt), Random.oneHot(entries, victimRandom))
  val install = io.fill.fire && !duplicate && !killed(io.fill.bits)
  replace := install && !hasFree
  io.fill.ready := true.B
  io.dropped := io.fill.fire && !install
  for (i <- 0 until entries) {
    when(remove(i)) { valid(i) := false.B }
    when(install && target(i)) { valid(i) := true.B; lines(i) := io.fill.bits }
  }
  io.occupancy := PopCount(valid)
  XSPerfAccumulate("pfhistory_insert", install)
  XSPerfAccumulate("pfhistory_duplicate_or_clear", io.dropped)
  XSPerfAccumulate("pfhistory_clear", PopCount((0 until entries).map(i => valid(i) && remove(i))))
}

/** Two lossy mailboxes per confirmation source, with per-slice RR arbitration.
  * Every queued and arriving old confirmation observes all clears. No ready
  * returns to a TSHR; overflow drops only history and counts each lost event.
  */
class L2PrefetchHistoryUpdates(val sources: Int, val clearPorts: Int)
    (implicit val p: Parameters) extends Module with HasL2Params {
  private val paWidth = paramL2.physicalAddrWidth - 6
  val io = IO(new Bundle {
    val in = Flipped(Vec(sources, Valid(UInt(paWidth.W))))
    val clear = Flipped(Vec(clearPorts, Valid(UInt(paWidth.W))))
    val out = Decoupled(UInt(paWidth.W))
    val overflow = Output(UInt(log2Ceil(sources + 1).W))
  })
  def killed(pa: UInt): Bool = io.clear.map(c => c.valid && c.bits === pa).reduce(_ || _)
  val valid = RegInit(VecInit(Seq.fill(sources)(VecInit(Seq.fill(2)(false.B)))))
  val addr = Reg(Vec(sources, Vec(2, UInt(paWidth.W))))
  val arb = Module(new RRArbiter(UInt(paWidth.W), sources))
  val overflow = Wire(Vec(sources, Bool()))
  for (s <- 0 until sources) {
    val live = VecInit((0 until 2).map(i => valid(s)(i) && !killed(addr(s)(i))))
    val head = PriorityEncoder(live.asUInt)
    arb.io.in(s).valid := live.asUInt.orR
    arb.io.in(s).bits := addr(s)(head)
    val free = VecInit((0 until 2).map(i => !live(i) || (arb.io.in(s).fire && head === i.U)))
    val target = PriorityEncoderOH(free.asUInt)
    val incoming = io.in(s).valid && !killed(io.in(s).bits)
    overflow(s) := incoming && !free.asUInt.orR
    for (i <- 0 until 2) {
      valid(s)(i) := live(i) && !(arb.io.in(s).fire && head === i.U)
      when(incoming && target(i)) { valid(s)(i) := true.B; addr(s)(i) := io.in(s).bits }
    }
  }
  io.out <> arb.io.out
  io.overflow := PopCount(overflow)
  XSPerfAccumulate("pfhistory_update_overflow", io.overflow)
}

/** Per-transaction invalidation marks, covering both the one-entry REQ RBE
  * and a downstream refill awaiting actual Directory AND DS completion.
  * A mark belongs to that transaction, never permanently to an address.
  * Admission on a clear edge is a NEW transaction (clear precedes admission).
  */
class L2PrefetchHistoryTxn(val clearPorts: Int)(implicit val p: Parameters)
    extends Module with HasL2Params {
  private val paWidth = paramL2.physicalAddrWidth - 6
  val io = IO(new Bundle {
    val clear = Flipped(Vec(clearPorts, Valid(UInt(paWidth.W))))
    val enter = Flipped(Valid(UInt(paWidth.W)))
    val execute = Input(Bool())
    val prefetch = Input(Bool())
    val blockPA = Input(UInt(paWidth.W))
    // Raw REQ satisfaction can also come from an uncommitted local refill.
    val satisfied = Input(Bool())
    val committedHit = Input(Bool())
    val dirAccept = Input(Bool())
    val dataAccept = Input(Bool())
    val dirDone = Input(Bool())
    val dataDone = Input(Bool())
    val lineValid = Input(Bool())
    val cancel = Input(Bool())
    val retire = Input(Bool())
    val update = Output(Vec(2, Valid(UInt(paWidth.W))))
  })
  def killed(pa: UInt): Bool = io.clear.map(c => c.valid && c.bits === pa).reduce(_ || _)
  val queuedPA = Reg(UInt(paWidth.W))
  val queuedInvalid = RegInit(false.B)
  when(killed(queuedPA)) { queuedInvalid := true.B }
  when(io.enter.valid) { queuedPA := io.enter.bits; queuedInvalid := false.B }

  val pending = RegInit(false.B)
  val activePA = Reg(UInt(paWidth.W))
  val activeInvalid = RegInit(false.B)
  val dirAccepted = RegInit(false.B)
  val dataAccepted = RegInit(false.B)
  val oldKilled = activeInvalid || killed(activePA) || io.cancel
  val installed = pending && !oldKilled && dirAccepted && dataAccepted &&
    io.dirDone && io.dataDone && io.lineValid
  io.update(0).valid := io.execute && io.prefetch && io.satisfied &&
    io.committedHit && io.lineValid && !io.cancel && !queuedInvalid && !killed(io.blockPA)
  io.update(0).bits := io.blockPA
  io.update(1).valid := installed
  io.update(1).bits := activePA
  when(pending) {
    when(io.dirAccept) { dirAccepted := true.B }
    when(io.dataAccept) { dataAccepted := true.B }
    when(oldKilled) { activeInvalid := true.B }
  }
  when(installed || io.retire) { pending := false.B }
  // Only an unsatisfied NEW prefetch starts a new downstream transaction.
  // A subsequent hit/demand cannot overwrite the old refill's saved address.
  when(io.execute && io.prefetch && !io.satisfied) {
    pending := true.B
    activePA := io.blockPA
    activeInvalid := queuedInvalid || killed(io.blockPA) || io.cancel
    dirAccepted := false.B
    dataAccepted := false.B
  }
}
