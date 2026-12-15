package oceanus.l2

import chisel3._
import chisel3.util._
import chisel3.util.random.LFSR
import oceanus.chi.bundle.CHIBundleSNP
import oceanus.chi.opcode.CHIRNFOpcodesSNP
import org.chipsalliance.cde.config.Parameters
import utility._

object L2PrefetchBuffer {
  class Line(implicit val p: Parameters) extends Bundle with HasL2Params {
    val blockPA = UInt((paramL2.physicalAddrWidth - 6).W)
    val data = UInt(512.W)
    val unique = Bool()
    val snoopedInvalidation = Bool()
    val pfSource = UInt(L2PfSource.Width.W)
    val pfDepth = UInt(2.W)
  }

  class Result(implicit p: Parameters) extends Bundle {
    val hit = Bool()
    val line = new Line
  }
}

/** Clean, fully associative side storage. No eviction or response traffic.
  * ReadClean admits only UC/SC (checked by L2TSHR), never dirty responsibility.
  * Even a unique resident can therefore be discarded on replacement.
  * Queries run independently of Directory hits; consumption is qualified by
  * REQ execution. A hit transfers the complete line to its demand TSHR on that
  * edge, so the slot can be released immediately without losing stalled data.
  */
class L2PrefetchBuffer(val entries: Int, val lookupPorts: Int)(implicit val p: Parameters)
    extends Module with HasL2Params with CHIRNFOpcodesSNP {
  require(entries > 0 && lookupPorts > 0)
  require(paramL2.blockBytes == 64)

  val io = IO(new Bundle {
    val lookup = Flipped(Vec(lookupPorts, Valid(UInt((paramL2.physicalAddrWidth - 6).W))))
    val result = Output(Vec(lookupPorts, new L2PrefetchBuffer.Result))
    val consume = Input(Vec(lookupPorts, Bool()))
    val fill = Flipped(Decoupled(new L2PrefetchBuffer.Line))
    // Observes the existing accepted downstream request; never intercepts it.
    val rxsnp = Flipped(Valid(new CHIBundleSNP))
    val occupancy = Output(UInt(log2Ceil(entries + 1).W))
    val dropped = Output(Bool())
  })

  val valid = RegInit(VecInit(Seq.fill(entries)(false.B)))
  val lines = Reg(Vec(entries, new L2PrefetchBuffer.Line))
  // Match L2VPipeSNP's to-invalid classification, including forwarding/stash.
  val invalidatingSnoop = io.rxsnp.valid && Seq(
    CHI_SnpUnique, CHI_SnpPreferUnique, CHI_SnpCleanInvalid, CHI_SnpMakeInvalid,
    CHI_SnpUniqueStash, CHI_SnpMakeInvalidStash, CHI_SnpUniqueFwd, CHI_SnpPreferUniqueFwd
  ).map(op => io.rxsnp.bits.Opcode.get === op.asUInt).reduce(_ || _)
  // These snoops leave the local copy shared. Keep the prefetched data, but
  // stop advertising unique permission after the accepted snoop.
  val downgradingSnoop = io.rxsnp.valid && Seq(
    CHI_SnpClean, CHI_SnpNotSharedDirty, CHI_SnpShared,
    CHI_SnpSharedFwd, CHI_SnpCleanFwd, CHI_SnpNotSharedDirtyFwd
  ).map(op => io.rxsnp.bits.Opcode.get === op.asUInt).reduce(_ || _)
  // CHI SNP Addr omits PA[2:0]; storage omits PA[5:0].
  val snoopBlockPA = io.rxsnp.bits.Addr.get >> 3

  val hits = io.lookup.map { query =>
    VecInit((0 until entries).map(i => query.valid && valid(i) && lines(i).blockPA === query.bits))
  }
  for (port <- 0 until lookupPorts) {
    val killed = invalidatingSnoop && snoopBlockPA === io.lookup(port).bits
    io.result(port).hit := hits(port).asUInt.orR && !killed
    val line = Mux1H(hits(port), lines)
    io.result(port).line := line
    // The consumer snapshots this result on the same edge as an accepted
    // snoop. Forward its matching downgrade before the resident register update.
    io.result(port).line.unique := line.unique &&
      !(downgradingSnoop && snoopBlockPA === io.lookup(port).bits)
    assert(PopCount(hits(port)) <= 1.U, "duplicate PA in prefetch buffer")
    assert(!io.consume(port) || io.result(port).hit, "consuming a missing prefetch line")
  }

  val remove = VecInit((0 until entries).map { i =>
    (invalidatingSnoop && snoopBlockPA === lines(i).blockPA) ||
      (0 until lookupPorts).map(port => io.consume(port) && hits(port)(i)).reduce(_ || _)
  })
  val free = VecInit((0 until entries).map(i => !valid(i) || remove(i)))
  val duplicate = (0 until entries).map(i => valid(i) && lines(i).blockPA === io.fill.bits.blockPA).reduce(_ || _)
  val fillKilled = (invalidatingSnoop && snoopBlockPA === io.fill.bits.blockPA) ||
    (0 until lookupPorts).map(port => io.consume(port) && io.lookup(port).bits === io.fill.bits.blockPA).reduce(_ || _)
  val replaceable = VecInit((0 until entries).map(i => valid(i) && !remove(i)))
  // Prefer the lowest free slot, including same-cycle consumption/invalidation.
  // With no free slot, every slot is valid and not being removed. Random maps
  // into [0, entries), including non-power-of-two sizes; no slot-0 fallback.
  // Advance only on an installed full-buffer replacement, with a fixed seed.
  val hasFree = free.asUInt.orR
  val replace = WireDefault(false.B)
  val random = LFSR(16, replace, seed = Some(BigInt(1)))
  val victimRandom = if (entries == 128) {
    // Fold all 16 bits into seven using disjoint 7/7/2-bit pieces. Mix upper
    // folded bits down as well to break the low-bit left-shift correlation.
    // x ^ (x >> 3) is invertible on seven bits, preserving all 128 slots.
    val folded = random(6, 0) ^ random(13, 7) ^ random(15, 14).pad(7)
    folded ^ (folded >> 3)
  } else if (entries == 256) {
    // Two disjoint bytes cover the same 16-bit state. The invertible mix
    // preserves all eight index bits, including the upper half of the slots.
    val folded = random(7, 0) ^ random(15, 8)
    folded ^ (folded >> 3)
  } else random
  // All residents are clean;
  // unique permission alone carries no writeback responsibility.
  val target = Mux(hasFree, PriorityEncoderOH(free.asUInt),
    Random.oneHot(entries, victimRandom) & replaceable.asUInt)
  val install = io.fill.fire && target.orR && !duplicate && !fillKilled &&
    !io.fill.bits.snoopedInvalidation
  replace := install && !hasFree
  // Full-buffer replacement completes on this edge without eviction traffic.
  io.fill.ready := true.B
  io.dropped := io.fill.fire && !install
  for (i <- 0 until entries) {
    when(remove(i)) { valid(i) := false.B }
    when(downgradingSnoop && snoopBlockPA === lines(i).blockPA && valid(i) && !remove(i)) {
      lines(i).unique := false.B
    }
    when(install && target(i)) { valid(i) := true.B; lines(i) := io.fill.bits }
  }
  io.occupancy := PopCount(valid)
  XSPerfAccumulate("pfbuf_fill", install)
  XSPerfAccumulate("pfbuf_drop", io.dropped)
  XSPerfAccumulate("pfbuf_consume", PopCount(io.consume))
  XSPerfAccumulate("pfbuf_snoop_invalidate", PopCount((0 until entries).map(i =>
    valid(i) && invalidatingSnoop && snoopBlockPA === lines(i).blockPA)))

  // One accepted snoop can kill at most one resident block. Read the old
  // sources before a same-edge slot reuse, never the incoming fill's source.
  val observedLossSources = Option.when(L2PrefetchObservation.enabled) {
    val killed = (0 until entries).map(i =>
      valid(i) && invalidatingSnoop && snoopBlockPA === lines(i).blockPA)
    val sources = lines.map(_.pfSource)
    val invalidated = Mux(killed.reduce(_ || _), Mux1H(killed, sources), 0.U)
    val overwritten = Mux(replace, Mux1H(target.asBools, sources), 0.U)
    (invalidated, overwritten)
  }
}
