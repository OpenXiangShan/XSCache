/** ************************************************************************************* Copyright (c) 2026 Institute
  * of Computing Technology, Chinese Academy of Sciences
  *
  * XiangShan is licensed under Mulan PSL v2. You can use this software according to the terms and conditions of the
  * Mulan PSL v2. You may obtain a copy of Mulan PSL v2 at: http://license.coscl.org.cn/MulanPSL2
  *
  * THIS SOFTWARE IS PROVIDED ON AN "AS IS" BASIS, WITHOUT WARRANTIES OF ANY KIND, EITHER EXPRESS OR IMPLIED, INCLUDING
  * BUT NOT LIMITED TO NON-INFRINGEMENT, MERCHANTABILITY OR FIT FOR A PARTICULAR PURPOSE.
  * *************************************************************************************
  */

package xscache.coupledL2.prefetch.compoundBop

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import utility.{MemReqSource, TwoLevelRRArbiter, XSPerfAccumulate}
import xscache.coupledL2.{L2TlbReq, L2ToL1TlbIO, Pbmt, TlbCmd}
import xscache.coupledL2.prefetch.{HasPrefetcherHelper, PrefetchBundle, PrefetchModule, PrefetchReq}

// contextTag is the training page's PPN. It is not an address-space identifier.
class CompoundBufferKey(implicit p: Parameters) extends PrefetchBundle {
  val vaddrNoOffset = UInt((fullVAddrBits - offsetBits).W)
  val contextTag = UInt((fullAddressBits - pageOffsetBits).W)
  val needT = Bool()
  val source = UInt(sourceIdBits.W)
}

class CompoundCandidate(params: CompoundBOPParameters)(implicit p: Parameters) extends PrefetchBundle {
  val full_vaddr = UInt(fullVAddrBits.W)
  val contextTag = UInt((fullAddressBits - pageOffsetBits).W)
  val needT = Bool()
  val source = UInt(sourceIdBits.W)
  val domain = Bool()
  val extra = Bool()
  val issueOffset = SInt(params.offsetWidth.W)
  val samePagePaddrValid = Bool()
  val samePagePaddr = UInt(fullAddressBits.W)

  def bufferKey: CompoundBufferKey = {
    val key = Wire(new CompoundBufferKey)
    key.vaddrNoOffset := full_vaddr(fullVAddrBits - 1, offsetBits)
    key.contextTag := contextTag
    key.needT := needT
    key.source := source
    key
  }
}

class CompoundReqBufferEntry(params: CompoundBOPParameters)(implicit p: Parameters)
    extends PrefetchBundle with HasPrefetcherHelper {
  val paddrValid = Bool()
  val key = new CompoundBufferKey
  val paddrNoOffset = UInt((fullAddressBits - offsetBits).W)
  val replayEn = Bool()
  val replayCnt = UInt(math.max(1, log2Ceil(params.tlbReplayCnt + 1)).W)
  val extra = Bool()
  val issueOffset = SInt(params.offsetWidth.W)

  def fromCandidate(req: CompoundCandidate): Unit = {
    key := req.bufferKey
    paddrValid := req.samePagePaddrValid
    paddrNoOffset := Mux(req.samePagePaddrValid, get_block_addr(req.samePagePaddr), 0.U)
    replayEn := false.B
    replayCnt := 0.U
    extra := req.extra
    issueOffset := req.issueOffset
  }

  def toPrefetchReq(): PrefetchReq = {
    val req = Wire(new PrefetchReq)
    req := 0.U.asTypeOf(req)
    val paddr = Cat(paddrNoOffset, 0.U(offsetBits.W))
    req.tag := parseFullAddress(paddr)._1
    req.set := parseFullAddress(paddr)._2
    req.vaddr.foreach(_ := key.vaddrNoOffset)
    req.needT := key.needT
    req.source := key.source
    req.pfSource := MemReqSource.Prefetch2L2BOP.id.U
    req
  }
}

/** The entry pool follows the legacy BOP allocation and per-entry arbitration policy.
  */
class CompoundPrefetchBuffer(params: CompoundBOPParameters, domain: Int)(implicit p: Parameters)
    extends PrefetchModule with HasPrefetcherHelper {
  require(domain == 0 || domain == 1, "CompoundPrefetchBuffer domain must be V=0 or P=1")
  private val domainParams = Seq(params.vbop, params.pbop)(domain)
  private val entryCount = domainParams.reqBufferEntries
  private val entryBits = math.max(1, log2Ceil(entryCount))
  private val offsetWidth = params.offsetWidth

  val io = IO(new Bundle {
    val in_req = Flipped(DecoupledIO(new CompoundCandidate(params)))
    val probe = Input(Vec(2, new CompoundBufferKey))
    val duplicate = Output(Vec(2, Bool()))
    val allocated = Valid(new CompoundBufferKey)
    val tlb_req = new L2ToL1TlbIO(nRespDups = 1)
    val out_req = DecoupledIO(new PrefetchReq)
    val out_issueOffset = Output(SInt(offsetWidth.W))
    val out_extra = Output(Bool())
  })

  val valids = Seq.fill(entryCount)(RegInit(false.B))
  val entries = Seq.fill(entryCount)(Reg(new CompoundReqBufferEntry(params)))
  val outstanding = Seq.fill(entryCount)(RegInit(false.B))
  val lifetime = Seq.fill(entryCount)(RegInit(false.B))
  val tlb_req_arb = Module(new TwoLevelRRArbiter(new L2TlbReq, entryCount))
  val pf_req_arb = Module(new TwoLevelRRArbiter(new PrefetchReq, entryCount))

  // The outer arbiter can hold a domain for several cycles. Pin the entry inside that domain as well,
  // so a newly eligible entry cannot change the request already visible to a stalled receiver.
  val tlbLocked = RegInit(false.B)
  val tlbLockedEntry = Reg(UInt(entryBits.W))
  val pfLocked = RegInit(false.B)
  val pfLockedEntry = Reg(UInt(entryBits.W))
  when(tlb_req_arb.io.out.valid && !tlb_req_arb.io.out.ready && !tlbLocked) {
    tlbLocked := true.B
    tlbLockedEntry := tlb_req_arb.io.chosen
  }
  when(tlb_req_arb.io.out.fire) { tlbLocked := false.B }
  when(pf_req_arb.io.out.valid && !pf_req_arb.io.out.ready && !pfLocked) {
    pfLocked := true.B
    pfLockedEntry := pf_req_arb.io.chosen
  }
  when(pf_req_arb.io.out.fire) { pfLocked := false.B }

  io.in_req.ready := true.B
  io.tlb_req.req <> tlb_req_arb.io.out
  io.tlb_req.req_kill := false.B
  io.tlb_req.resp.ready := true.B
  io.out_req <> pf_req_arb.io.out
  io.out_issueOffset := Mux1H(pf_req_arb.io.chosenOH, entries.map(_.issueOffset.asUInt)).asSInt
  io.out_extra := Mux1H(pf_req_arb.io.chosenOH, entries.map(_.extra))

  // s0 reserves a free slot. Its s1 key is searchable before the entry becomes visible.
  val alloc = Wire(Vec(entryCount, Bool()))
  val free = VecInit(entries.indices.map(i => !valids(i) && !alloc(i))).asUInt
  val reserve = io.in_req.valid && free.orR
  val s1_valid = RegNext(reserve, false.B)
  val s1_in_req = RegEnable(io.in_req.bits, reserve)
  val s1_invalid_oh = RegEnable(PriorityEncoderOH(free), reserve)
  val s1_alloc_entry = Wire(new CompoundReqBufferEntry(params))
  s1_alloc_entry.fromCandidate(s1_in_req)
  io.allocated.valid := s1_valid
  io.allocated.bits := s1_alloc_entry.key
  for (d <- 0 until 2) {
    val key = io.probe(d)
    val stored = entries.indices.map(i => valids(i) && entries(i).key === key).reduce(_ || _)
    io.duplicate(d) := stored || (s1_valid && s1_alloc_entry.key === key)
  }
  when(io.in_req.valid) {
    assert(io.in_req.bits.domain === (domain == 1).B, "Compound BOP candidate entered the wrong domain")
  }

  // Responses are broadcast without an entry ID. Only the final TLB handshake creates an owner.
  // Carry its slot and allocation lifetime through the s2 translation and s3 PMP check.
  val s2_owner_valid = RegNext(io.tlb_req.req.fire, false.B)
  val s2_owner_entry = RegEnable(tlb_req_arb.io.chosen, io.tlb_req.req.fire)
  val s2_owner_lifetime = RegEnable(Mux1H(tlb_req_arb.io.chosenOH, lifetime), io.tlb_req.req.fire)
  val s3_owner_valid = RegNext(s2_owner_valid && io.tlb_req.resp.valid, false.B)
  val s3_owner_entry = RegEnable(s2_owner_entry, s2_owner_valid && io.tlb_req.resp.valid)
  val s3_owner_lifetime = RegEnable(s2_owner_lifetime, s2_owner_valid && io.tlb_req.resp.valid)
  val s3_tlb_resp = RegEnable(io.tlb_req.resp.bits, s2_owner_valid && io.tlb_req.resp.valid)
  assert(!s2_owner_valid || io.tlb_req.resp.valid, "Compound BOP expects the fixed one-cycle DTLB response")

  val s3_fault = s3_tlb_resp.excp.head.pf.ld || s3_tlb_resp.excp.head.gpf.ld || s3_tlb_resp.excp.head.af.ld ||
    io.tlb_req.pmp_resp.ld || io.tlb_req.pmp_resp.mmio || Pbmt.isUncache(s3_tlb_resp.pbmt)
  val missFirstReplay = Wire(Vec(entryCount, Bool()))
  val missDrop = Wire(Vec(entryCount, Bool()))
  val faultDrop = Wire(Vec(entryCount, Bool()))
  for ((e, i) <- entries.zipWithIndex) {
    alloc(i) := s1_valid && s1_invalid_oh(i)
    val tlbFire = tlb_req_arb.io.in(i).fire
    val pfFire = pf_req_arb.io.in(i).fire
    val owner = s3_owner_valid && s3_owner_entry === i.U && s3_owner_lifetime === lifetime(i)
    val miss = owner && s3_tlb_resp.miss
    missFirstReplay(i) := miss && !e.replayEn
    missDrop(i) := miss && e.replayEn
    faultDrop(i) := owner && !s3_tlb_resp.miss && s3_fault

    when(valids(i) && e.replayCnt.orR) { e.replayCnt := e.replayCnt - 1.U }
    when(tlbFire) {
      assert(!outstanding(i), "Compound BOP sent a duplicate outstanding TLB request")
      outstanding(i) := true.B
    }
    when(owner) {
      assert(valids(i) && outstanding(i), "Compound BOP TLB owner no longer owns its entry")
      outstanding(i) := false.B
      when(missFirstReplay(i)) {
        e.replayEn := true.B
        e.replayCnt := params.tlbReplayCnt.U
      }.elsewhen(missDrop(i) || faultDrop(i)) { valids(i) := false.B }.otherwise {
        e.paddrValid := true.B
        e.paddrNoOffset := get_block_addr(s3_tlb_resp.paddr.head)
        e.replayEn := false.B
        e.replayCnt := 0.U
      }
    }
    when(pfFire) { valids(i) := false.B }
    when(alloc(i)) {
      assert(!valids(i) && !outstanding(i), "Compound BOP allocation overwrote a live entry")
      valids(i) := true.B
      entries(i) := s1_alloc_entry
      lifetime(i) := !lifetime(i)
    }

    tlb_req_arb.io.in(i).valid := valids(i) && !e.paddrValid && !outstanding(i) && !e.replayCnt.orR &&
      (!tlbLocked || tlbLockedEntry === i.U)
    tlb_req_arb.io.in(i).bits := 0.U.asTypeOf(new L2TlbReq)
    tlb_req_arb.io.in(i).bits.vaddr := Cat(e.key.vaddrNoOffset, 0.U(offsetBits.W))
    tlb_req_arb.io.in(i).bits.cmd := TlbCmd.read
    tlb_req_arb.io.in(i).bits.size := 3.U
    tlb_req_arb.io.in(i).bits.isPrefetch := true.B
    pf_req_arb.io.in(i).valid := valids(i) && e.paddrValid && (!pfLocked || pfLockedEntry === i.U)
    pf_req_arb.io.in(i).bits := e.toPrefetchReq()
  }
  assert(PopCount(alloc) <= 1.U, "Compound BOP allocated the same domain more than once")
  when(s3_owner_valid) {
    assert(VecInit(lifetime)(s3_owner_entry) === s3_owner_lifetime, "Compound BOP TLB entry lifetime changed")
  }

  def checkStable[T <: Data](port: DecoupledIO[T]): Unit = {
    val stalled = RegNext(port.valid && !port.ready, false.B)
    val previous = RegEnable(port.bits.asUInt, port.valid && !port.ready)
    when(stalled) { assert(port.valid && port.bits.asUInt === previous, "Compound BOP changed a stalled request") }
  }
  checkStable(io.tlb_req.req)
  checkStable(io.out_req)
  XSPerfAccumulate("candidate", io.in_req.valid)
  XSPerfAccumulate("entry_alloc", io.allocated.valid)
  XSPerfAccumulate("same_page_bypass", io.allocated.valid && s1_in_req.samePagePaddrValid)
  XSPerfAccumulate("drop_full", io.in_req.valid && !free.orR)
  XSPerfAccumulate("tlb_fire", io.tlb_req.req.fire)
  XSPerfAccumulate("tlb_replay", PopCount(missFirstReplay))
  XSPerfAccumulate("tlb_miss_drop", PopCount(missDrop))
  XSPerfAccumulate("tlb_fault_drop", PopCount(faultDrop))
  XSPerfAccumulate("prefetch_fire", io.out_req.fire)
  XSPerfAccumulate("primary_fire", io.out_req.fire && !io.out_extra)
  XSPerfAccumulate("extra_fire", io.out_req.fire && io.out_extra)
  XSPerfAccumulate("entry_wait_tlb", PopCount(VecInit(entries.indices.map(i => valids(i) && !entries(i).paddrValid))))
}

/** Domain weights and stalled grants are independent for translation and PF issue.
  */
class CompoundWeightedArbiter[T <: Data](private val gen: T, weights: Seq[Int]) extends Module {
  require(weights.length == 2 && weights.forall(_ > 0), "Compound arbiter requires two positive weights")
  private val schedule = Seq.fill(weights.head)(false.B) ++ Seq.fill(weights(1))(true.B)
  private val scheduleBits = math.max(1, log2Ceil(schedule.length))
  val io = IO(new Bundle {
    val in = Flipped(Vec(2, DecoupledIO(gen)))
    val out = DecoupledIO(gen)
    val chosen = Output(Bool())
  })
  val ptr = RegInit(0.U(scheduleBits.W))
  val locked = RegInit(false.B)
  val lockedDomain = Reg(Bool())
  val preferred = VecInit(schedule)(ptr)
  // An empty domain lends its turn to the other. Once a request is visible, a stall holds the grant
  // and the schedule advances only when the receiver accepts it.
  val chosen = Mux(locked, lockedDomain, Mux(io.in(preferred).valid, preferred, !preferred))
  io.chosen := chosen
  io.out.valid := io.in(chosen).valid
  io.out.bits := io.in(chosen).bits
  for (domain <- 0 until 2) { io.in(domain).ready := io.out.ready && chosen === (domain == 1).B }
  when(io.out.valid && !io.out.ready && !locked) {
    locked := true.B
    lockedDomain := chosen
  }
  when(io.out.fire) {
    locked := false.B
    ptr := Mux(ptr === (schedule.length - 1).U, 0.U, ptr + 1.U)
  }
}

class CompoundBufferedPrefetch(params: CompoundBOPParameters)(implicit p: Parameters) extends Bundle {
  val req = new PrefetchReq
  val issueOffset = SInt(params.offsetWidth.W)
  val extra = Bool()
}

/** Each candidate probes both entry pools before allocation.
  */
class CompoundPrefetchBuffers(params: CompoundBOPParameters)(implicit p: Parameters)
    extends PrefetchModule with HasPrefetcherHelper {
  val io = IO(new Bundle {
    val in_req = Flipped(Vec(2, DecoupledIO(new CompoundCandidate(params))))
    val candidateAlloc = Output(Vec(2, Bool()))
    val tlb_req = new L2ToL1TlbIO(nRespDups = 1)
    val out_req = DecoupledIO(new PrefetchReq)
    val out_domain = Output(Bool())
    val out_extra = Output(Bool())
    val out_issueOffset = Output(SInt(params.offsetWidth.W))
  })
  val buffers = (0 until 2).map(domain => Module(new CompoundPrefetchBuffer(params, domain)))
  val tlbArb = Module(new CompoundWeightedArbiter(
    new L2TlbReq,
    Seq(params.vbop.tlbWeight, params.pbop.tlbWeight)))
  val issueArb = Module(new CompoundWeightedArbiter(
    new CompoundBufferedPrefetch(params),
    Seq(params.vbop.issueWeight, params.pbop.issueWeight)
  ))
  val keys = VecInit(io.in_req.map(_.bits.bufferKey))
  buffers.foreach(_.io.probe := keys)
  val sameKey = io.in_req(0).valid && io.in_req(1).valid && keys(0) === keys(1)
  // Two offers in the same cycle cannot see each other in either buffer yet. Keep the primary on a tie.
  val firstDomain = io.in_req(0).bits.extra && !io.in_req(1).bits.extra
  val recentHit = WireInit(VecInit(Seq.fill(2)(false.B)))
  if (params.enableRecentFilter) {
    val n = params.recentFilterEntries
    val recentValid = RegInit(VecInit(Seq.fill(n)(false.B)))
    val recentKeys = Reg(Vec(n, new CompoundBufferKey))
    val recentPtr = RegInit(0.U(math.max(1, log2Ceil(n)).W))
    for (d <- 0 until 2) {
      recentHit(d) := (0 until n).map(i => recentValid(i) && recentKeys(i) === keys(d)).reduce(_ || _)
    }
    val allocated = VecInit(buffers.map(_.io.allocated))
    val first = RegNext(firstDomain)
    def next(ptr: UInt): UInt = Mux(ptr === (n - 1).U, 0.U, ptr + 1.U)
    def record(ptr: UInt, domain: Bool): Unit = {
      when(allocated(domain).valid) {
        if (n == 1) {
          recentValid(0) := true.B
          recentKeys(0) := allocated(domain).bits
        } else {
          recentValid(ptr) := true.B
          recentKeys(ptr) := allocated(domain).bits
        }
      }
    }
    record(recentPtr, first)
    val secondPtr = Mux(allocated(first).valid, next(recentPtr), recentPtr)
    record(secondPtr, !first)
    when(allocated(!first).valid) { recentPtr := next(secondPtr) }
      .elsewhen(allocated(first).valid) { recentPtr := secondPtr }
  }

  for (domain <- 0 until 2) {
    val buffer = buffers(domain)
    val buffered = buffers.map(_.io.duplicate(domain)).reduce(_ || _)
    val sameCycle = sameKey && firstDomain =/= (domain == 1).B
    io.in_req(domain).ready := true.B
    buffer.io.in_req.valid := io.in_req(domain).valid && !buffered && !sameCycle && !recentHit(domain)
    buffer.io.in_req.bits := io.in_req(domain).bits
    io.candidateAlloc(domain) := buffer.io.allocated.valid
    tlbArb.io.in(domain) <> buffer.io.tlb_req.req
    buffer.io.tlb_req.resp.valid := io.tlb_req.resp.valid
    buffer.io.tlb_req.resp.bits := io.tlb_req.resp.bits
    buffer.io.tlb_req.pmp_resp := io.tlb_req.pmp_resp
    issueArb.io.in(domain).valid := buffer.io.out_req.valid
    issueArb.io.in(domain).bits.req := buffer.io.out_req.bits
    issueArb.io.in(domain).bits.extra := buffer.io.out_extra
    issueArb.io.in(domain).bits.issueOffset := buffer.io.out_issueOffset
    buffer.io.out_req.ready := issueArb.io.in(domain).ready
    XSPerfAccumulate(s"domain_${domain}_buffer_duplicate_drop", io.in_req(domain).valid && buffered)
    XSPerfAccumulate(s"domain_${domain}_same_key_drop", sameCycle && !buffered)
    if (params.enableRecentFilter) {
      XSPerfAccumulate(
        s"domain_${domain}_recent_drop",
        io.in_req(domain).valid && !buffered && !sameCycle && recentHit(domain)
      )
    }
  }

  io.tlb_req.req <> tlbArb.io.out
  io.tlb_req.req_kill := false.B
  io.tlb_req.resp.ready := true.B
  io.out_req.valid := issueArb.io.out.valid
  io.out_req.bits := issueArb.io.out.bits.req
  issueArb.io.out.ready := io.out_req.ready
  io.out_domain := issueArb.io.chosen
  io.out_extra := issueArb.io.out.bits.extra
  io.out_issueOffset := issueArb.io.out.bits.issueOffset
}
