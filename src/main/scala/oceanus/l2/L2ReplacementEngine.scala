package oceanus.l2

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import utility.sram.SRAMTemplate
import utility.{PerfCounterOptionsKey, XSPerfAccumulate, XSPerfMax, XSPerfReference}

/** The two arrays share a grant. A snapshot or a physical commit always covers one generation. */
class ReplacementRows(c: L2DRRIPRSQConfig)(implicit p: Parameters) extends Module {
  val io = IO(new Bundle {
    val ready = Output(Bool())
    val read = Input(Vec(c.banks, Bool()))
    val write = Input(Vec(c.banks, Bool()))
    val set = Input(Vec(c.banks, UInt(c.setBits.W)))
    val data = Input(Vec(c.banks, UInt((3*c.ways).W)))
    val row = Output(Vec(c.banks, UInt((3*c.ways).W)))
  })
  private val depth = c.sets / c.banks
  private val initialized = Seq.tabulate(c.banks) { b =>
    val index = io.set(b)(log2Ceil(depth)-1,0)
    val repl = Module(new SRAMTemplate(gen = UInt(2.W), set = depth, way = c.ways,
      singlePort = true, shouldReset = true, hasMbist = c.hasMbist, hasSramCtl = c.hasSramCtl,
      suffix = Some(s"${c.sramSuffix}_repl")))
    val org = Module(new SRAMTemplate(gen = Bool(), set = depth, way = c.ways,
      singlePort = true, shouldReset = true, hasMbist = c.hasMbist, hasSramCtl = c.hasSramCtl,
      suffix = Some(s"${c.sramSuffix}_orgb")))
    val mask = Fill(c.ways, true.B)
    repl.io.w(io.write(b), VecInit(Seq.tabulate(c.ways)(i => io.data(b)(2*i+1,2*i))), index, mask)
    org.io.w(io.write(b), VecInit(io.data(b).head(c.ways).asBools), index, mask)
    val rrpv = repl.io.r(io.read(b), index).resp.data.asUInt
    val origin = org.io.r(io.read(b), index).resp.data.asUInt
    io.row(b) := Cat(origin, rrpv)
    assert(!(io.read(b) && io.write(b)))
    when (io.read(b) || io.write(b)) {
      assert(io.ready)
      if (c.banks == 2) assert(io.set(b)(c.setBits-1) === b.U)
    }
    repl.io.resetDone && org.io.resetDone
  }
  io.ready := initialized.reduce(_ && _)
}

/** One fixed context per requester. Rows travel forward on publication. No consumer
  * dereferences a retired tracker's state, even if a response is held indefinitely.
  */
class L2ReplacementEngine(val config: L2DRRIPRSQConfig, groupedReset: Boolean = false)
    (implicit p: Parameters) extends Module {
  val io = IO(new L2DRRIPRSQEngineIO(config))
  private val n = config.tshrs
  private val ways = config.ways
  private val ids = 0 until n
  private val lanes = 0 until ways
  private def mask(xs: Seq[Bool]): UInt = VecInit(xs).asUInt
  // Slice leaves are siblings of the engine reset, never a second stage
  // beneath it. Standalone harnesses may drive the common module reset.
  val trackerReset = Option.when(groupedReset)(IO(Input(Vec(config.trackerGroups, Reset()))))
  private def trackerReg[T <: Data](i: Int, init: T): T = {
    val leaf = trackerReset.map(_(i / config.trackersPerLeaf)).getOrElse(reset)
    withReset(leaf) { RegInit(init) }
  }
  private def flags() = ids.map(i => trackerReg(i, false.B))
  private def trackerBits(next: UInt): UInt = mask(ids.map { i =>
    val bit = trackerReg(i, false.B)
    bit := next(i)
    bit
  })
  private def tagSet(addr: UInt) = addr(config.offsetBits + config.setBits - 1, config.offsetBits)
  private def choose(request: UInt, advance: Bool = true.B): UInt = {
    val upper = RegInit(0.U(request.getWidth.W))
    // Rank the rotating interval first, then the wrapped interval. Compute
    // both exclusive prefixes in parallel; each lane only tests whether an
    // earlier eligible lane exists in its own or the preceding interval.
    def prefix(bits: UInt) = mask((0 until request.getWidth).map(i =>
      if (i == 0) false.B else bits(i-1,0).orR))
    val high = request & upper
    val ahead = prefix(high)
    val wrapped = prefix(request)
    val wrap = !high.orR
    when (request.orR && advance) { upper := ahead | (wrapped & Fill(n, wrap)) }
    // Compute the first request in both intervals independently. Only the
    // fallback term depends on whether the whole upper interval was empty.
    (high & ~ahead) | (request & ~wrapped & Fill(n, wrap))
  }
  private def candidate(row: UInt): UInt = {
    val r = lanes.map(i => row(2*i+1,2*i))
    val three = mask(r.map(_ === 3.U))
    val two = mask(r.map(_ === 2.U))
    val one = mask(r.map(_ === 1.U))
    val max = Mux(three.orR,three,Mux(two.orR,two,one))
    OHToUInt(L2Common.parallelFirstOne(max)._1)
  }
  private def leader(set: UInt, invert: Boolean): Bool = {
    val half = config.setBits / 2
    val low = set(config.setBits-half-1,0)
    set(config.setBits-1,half) === (if (invert) ~low else low)
  }

  val memory = Module(new ReplacementRows(config))
  io.ready := RegNext(memory.io.ready,false.B) && !reset.asBool
  val psel = RegInit(512.U(10.W))
  val uop = Reg(Vec(n, new L2DRRIPRSQUpdatePayload(config)))
  val address = Reg(Vec(n, UInt(config.physicalAddrWidth.W)))
  val miss = Reg(Vec(n, Bool()))
  // Publish one value at the S4 edge. Each current recipient takes its
  // private copy on the following edge. Consecutive publications may
  // replace the shared value, but never an older owner's private copy.
  val storedRow = Reg(Vec(n, UInt((3*ways).W)))
  val prevReplRow = Reg(UInt((3*ways).W))
  val fromCommit = flags()
  // Normal updates and S4 can publish together, but to distinct sets.
  // Each publication has a private recipient bitmap. Capture its value
  // before the shared row can be overwritten by the following cycle.
  val prevNormalRow = Reg(UInt((3*ways).W))
  val fromNormal = flags()
  val row = VecInit(ids.map { i =>
    assert(!(fromCommit(i) && fromNormal(i)))
    when (fromCommit(i)) { storedRow(i) := prevReplRow }
    when (fromNormal(i)) { storedRow(i) := prevNormalRow }
    Mux(fromCommit(i), prevReplRow, Mux(fromNormal(i), prevNormalRow, storedRow(i)))
  })
  val result = Reg(Vec(n, new L2DRRIPRSQReplResp(config)))
  val pending = flags() // accepted through logical publication, inclusive
  val haveBase = flags()
  val s_write = flags()
  val w_dir_rd = flags() // includes a reserved position in the ordered output queue
  val w_response = flags()
  val s_update_done = flags()
  val activeNext = Wire(UInt(n.W))
  val active = trackerBits(activeNext)
  assert(!((mask(pending) | mask(s_write)) & ~active).orR)
  // The arbiter consumes a private registered busy view. Keep abort, write
  // completion and response lifetime explicit and check the view every cycle.
  val busyNext = Wire(UInt(n.W))
  val busy = trackerBits(busyNext)
  assert(busy === (active | mask(w_response) | mask(s_update_done)))

  // Direct requests reserve their own free slot immediately. Fair admission chooses
  // one normal hint among eligible targets, alternating classes under contention.
  val preferRelease = RegInit(false.B)
  val requested = mask(io.replRd.map(_.valid))
  val replacements = requested & ~busy & Fill(n, io.ready)
  // Mask conflicts before arbitration. Initialization gates only admission.
  val available = ~(busy | requested)
  val eligible = if (config.enableUpdateDirectFire) Fill(n, true.B) else available
  val reads = mask(io.dirRd.map(_.valid)) & eligible
  val releases = mask(io.dirRel.map(_.valid)) & eligible
  val doRelease = releases.orR && (!reads.orR || preferRelease)
  val readSel = choose(reads, io.ready && !doRelease) & Fill(n, io.ready && !doRelease)
  val relSel = choose(releases, io.ready && doRelease) & Fill(n, io.ready && doRelease)
  val normalSel = readSel | relSel
  when (io.ready && (reads.orR || releases.orR)) { preferRelease := !doRelease }
  val normals = normalSel & available
  val alloc = normals | replacements
  io.debug.allocated := normals
  io.debug.dropped := normalSel & ~available
  if (!config.enableUpdateDirectFire) assert(!io.debug.dropped.orR)
  for (i <- ids) {
    val req = io.replRd(i)
    req.ready := io.ready
    io.replRdRetry(i) := req.fire && busy(i)
    io.dirRd(i).ready := readSel(i)
    io.dirRel(i).ready := relSel(i)
    io.dirRdUpdateFire(i) := config.enableUpdateDirectFire.B && io.dirRd(i).fire
    io.dirRelUpdateFire(i) := config.enableUpdateDirectFire.B && io.dirRel(i).fire
    val hint = Mux(doRelease, io.dirRel(i).bits, io.dirRd(i).bits)
    when (alloc(i)) {
      pending(i) := true.B
      haveBase(i) := false.B
      uop(i) := hint
      when (replacements(i)) {
        uop(i).DirRel := false.B
        uop(i).DirRd := false.B
        uop(i).ReplRd := true.B
        uop(i).set := tagSet(req.bits.paddr)
        uop(i).prefetch := req.bits.prefetch
        address(i) := req.bits.paddr
        miss(i) := req.bits.miss
      }.otherwise {
        assert(!hint.ReplRd && hint.DirRd === !doRelease && hint.DirRel === doRelease)
        assert(PopCount(hint.wayOH) === 1.U)
      }
    }
    io.replResp(i).valid := w_response(i)
    io.replResp(i).bits := result(i)
    when (io.replResp(i).fire) { w_response(i) := false.B }
    io.dirRelUpdateDone(i) := s_update_done(i)
    s_update_done(i) := false.B
    when (busy(i)) { assert(PopCount(Seq(uop(i).DirRd,uop(i).DirRel,uop(i).ReplRd)) === 1.U) }
  }

  // younger(i)(j) means i must follow j. A held external response alone is
  // outside the ordering domain. The column is invalid before j can be reused.
  val younger = ids.map(i => trackerReg(i, 0.U(n.W)))
  // One common population snapshot replaces 32 identical copies captured
  // under the late admission enables. Narrow on the existing query cycle.
  val priorActive = RegNext(active, 0.U(n.W))
  val justAccepted = RegNext(alloc, 0.U(n.W))
  val admittedHints = RegNext(normals, 0.U(n.W))
  val predecessors = Wire(Vec(n, UInt(n.W)))
  for (i <- ids) {
    // Capture the older population on admission. Give the single hint
    // priority over same-edge replacements and rank peers by tracker index
    // only after all handshakes and sets are registered.
    val peers = admittedHints | (justAccepted & ((BigInt(1) << i)-1).U(n.W))
    val simultaneous = Mux(admittedHints(i), 0.U(n.W), peers)
    val same = mask(ids.map(j => uop(i).set === uop(j).set))
    val keep = younger(i) & active
    younger(i) := Mux(justAccepted(i), ((priorActive & active) | simultaneous) & same, keep)
    predecessors(i) := keep & Fill(n,!justAccepted(i))
    when (active(i)) {
      assert(!predecessors(i)(i))
      assert(!(predecessors(i) & mask(ids.map(j => Mux(justAccepted(j), priorActive(i), younger(j)(i))))).orR,
        "Two live generations form a dependency cycle")
    }
  }

  // Writes are selected in per-set commit order. A new reader arriving after
  // publication but before the write takes that physical write's full row.
  // A same-set predecessor can leave active only on a retry publication
  // or a physical write, both of which supply the base. Thus the registered
  // age row alone blocks a backing read. A scheduled write is always active.
  // The bank dispatch registers are the first cycle of wait state. Keep
  // the arbiter off the path into a second copy of per-tracker wait bits.
  val s_read = Wire(UInt(n.W))
  val canWrite = Wire(UInt(n.W))
  // One fixed-latency pipeline per row bank. The two arrays of a bank
  // always move as a pair. Same-set grants are FIFO through both stages.
  val banks = 0 until config.banks
  private def inBank(set: UInt, b: Int): Bool =
    if (config.banks == 1) true.B else set(config.setBits-1) === b.U
  val debugRead = io.debug.readValid && io.debug.readReady
  // If idle, any offered request is admissible. Do not put the normal
  // winner selection on the path to the debug address register.
  val offers = requested | mask(io.dirRd.map(_.valid)) | mask(io.dirRel.map(_.valid))
  io.debug.readReady := io.ready && !busy.orR && !offers.orR
  assert(io.debug.readReady === (io.ready && !busy.orR && !alloc.orR))
  io.debug.respSet := RegNext(RegNext(io.debug.readSet))
  io.debug.respValid := RegNext(RegNext(debugRead, false.B), false.B)
  val debugRow = if (config.banks == 1) memory.io.row(0) else
    memory.io.row(io.debug.respSet(config.setBits-1))
  io.debug.respRepl := debugRow(2*ways-1,0)
  io.debug.respOrigin := debugRow.head(ways)

  val targets = banks.map(b => mask(uop.map(h => inBank(h.set,b))))
  val grants = banks.map(b => choose((s_read | canWrite) & targets(b)))
  val dispatch = grants.map(g => RegNext(g, 0.U(n.W)))
  val inDispatch = dispatch.reduce(_ | _)
  val launched = dispatch.map(d => RegNext(d, 0.U(n.W)))
  val readPipeline = RegInit(0.U(n.W))
  val writePipeline = RegInit(0.U(n.W))
  val w_read = readPipeline | (inDispatch & mask(pending))
  val w_write = writePipeline | (inDispatch & ~mask(pending))
  val awaitingGrant = mask(s_write) & ~inDispatch
  s_read := mask(ids.map(i => pending(i) && !justAccepted(i) && !haveBase(i) && !w_read(i) && !younger(i).orR))
  canWrite := mask(ids.map(i => awaitingGrant(i) && !(younger(i) & awaitingGrant).orR))
  assert(active === (mask(pending) | mask(s_write) | w_write))
  val captured = RegNext(memory.io.row)
  // Recover the read tag from the persistent owner after launch. Avoid
  // driving tracker comparisons from the SRAM address-launch registers.
  val readSets = launched.map(g => RegNext(RegNext(Mux1H(g, uop.map(_.set)))))
  val returns = banks.map { b =>
    val d = dispatch(b)
    val probe = debugRead && inBank(io.debug.readSet,b)
    val read = RegNext((d & mask(pending)).orR, false.B)
    val write = RegNext((d & mask(s_write)).orR, false.B)
    memory.io.set(b) := RegNext(Mux(probe, io.debug.readSet, Mux1H(d, uop.map(_.set))))
    memory.io.data(b) := RegNext(Mux1H(d, row))
    memory.io.read(b) := read || RegNext(probe, false.B)
    memory.io.write(b) := write
    io.debug.bankRead(b) := read
    io.debug.bankWrite(b) := write
    assert(PopCount(grants(b)) <= 1.U)
    assert((read || write) === launched(b).orR)
    RegNext(RegNext(launched(b) & Fill(n, read), 0.U(n.W)), 0.U(n.W))
  }
  readPipeline := (w_read & ~returns.reduce(_ | _))
  writePipeline := inDispatch & mask(s_write)
  val committing = banks.map(b => launched(b) & Fill(n, memory.io.write(b)))
  io.debug.write := committing.reduce(_ | _)
  io.debug.rrpvRead := io.debug.bankRead.asUInt.orR
  io.debug.originRead := io.debug.rrpvRead
  assert(PopCount(io.debug.write) === PopCount(io.debug.bankWrite))
  if (config.banks == 2) assert(!(grants(0) & grants(1)).orR)
  for (i <- ids) {
    when (inDispatch(i)) {
      assert(pending(i) ^ s_write(i))
      s_write(i) := false.B
    }
    when (io.debug.write(i)) {
      assert(w_write(i) && !(predecessors(i) & (mask(s_write) | w_write.asUInt)).orR)
      s_update_done(i) := uop(i).DirRel && uop(i).wOnly && !config.enableUpdateDirectFire.B
    }
    // Only the original read owner clears w_read. Every waiting peer on
    // this set needs the same base before it can reserve a Directory slot.
    for (b <- banks) {
      when (returns(b)(i)) {
        assert(w_read(i) && pending(i) && readSets(b) === uop(i).set && targets(b)(i),
          "Wrong backing read generation or bank")
      }
    }
    // The first compare cycle precedes the narrowed age row. Do not
    // forward a physical write if a later older write is still in flight.
    val ahead = Mux(justAccepted(i), priorActive & mask(uop.map(_.set === uop(i).set)), predecessors(i))
    val latest = !(ahead & mask(s_write)).orR
    val fromRead = banks.map(b => returns(b).orR && readSets(b) === uop(i).set)
    val fromWrite = banks.map(b => (ahead & committing(b)).orR && latest)
    val sources = fromRead ++ fromWrite
    when (pending(i) && !haveBase(i) && mask(sources).orR) {
      assert(PopCount(sources) === 1.U)
      storedRow(i) := Mux1H(sources, captured.toSeq ++ memory.io.data.toSeq)
      haveBase(i) := true.B
    }
  }

  // A queued launch cannot be overtaken. With the fixed S1..S4 interface,
  // earlier granted replacements will publish no later than this request's S3.
  val replMask = mask(uop.map(_.ReplRd))
  // Cache the outstanding-before-reservation condition at the state boundary.
  // The age row has already discarded inactive columns before they can be
  // reassigned. No active/write mask participates in the grant reduction.
  val unreservedNext = Wire(UInt(n.W))
  val unreserved = trackerBits(unreservedNext)
  assert(unreserved === (mask(pending) & ~mask(w_dir_rd)))
  val blockers = if (config.enableSameSetLateForward) unreserved else mask(pending)
  val s_dir_rd = mask(ids.map { i =>
    unreserved(i) && !justAccepted(i) && replMask(i) && haveBase(i) &&
      !(younger(i) & blockers).orR
  })
  val dirQueue = Module(new Queue(chiselTypeOf(io.replDirectoryRead.bits), 1, pipe = true, flow = false))
  // Candidate work may overlap Directory initialization. Keep the head
  // reserved and invisible to S1 until the independent tag/meta sweep ends.
  io.replDirectoryRead.bits := dirQueue.io.deq.bits
  io.replDirectoryRead.valid := dirQueue.io.deq.valid && io.directoryInitialized
  dirQueue.io.deq.ready := io.replDirectoryRead.ready && io.directoryInitialized
  when (io.replDirectoryRead.valid) { assert(io.ready) }
  assert(!io.ready || memory.io.ready)
  // A reserved tracker is already ordered, even if the queue stops accepting
  // work. Its payload remains live until S4, including intervening forwards.
  val reserve = choose(s_dir_rd, dirQueue.io.enq.ready)
  val issueDir = RegEnable(reserve, 0.U(n.W), dirQueue.io.enq.ready)
  val nextDir = dirQueue.io.enq
  nextDir.valid := issueDir.orR
  nextDir.bits.tracker := OHToUInt(issueDir)
  nextDir.bits.paddr := Mux1H(issueDir, address)
  nextDir.bits.set := tagSet(nextDir.bits.paddr)
  nextDir.bits.miss := Mux1H(issueDir, miss)
  // Rank the publication and the private rows independently. Selecting an
  // owner with a fresh publication no longer precedes the RRPV reduction.
  val privateHints = storedRow.map(candidate)
  val publishedHint = candidate(prevReplRow)
  val freshRows = mask(fromCommit)
  val normalRows = mask(fromNormal)
  val normalHint = candidate(prevNormalRow)
  def pickHint(sel: UInt): UInt = {
    val local = Mux1H(sel & ~(freshRows | normalRows), privateHints)
    local | Mux((sel & freshRows).orR, publishedHint, 0.U) |
      Mux((sel & normalRows).orR, normalHint, 0.U)
  }
  nextDir.bits.candidate := pickHint(issueDir)
  when (nextDir.valid) { assert(nextDir.bits.candidate === candidate(Mux1H(issueDir, row))) }
  for (i <- ids) {
    when (dirQueue.io.enq.ready && reserve(i)) {
      assert(haveBase(i) && !w_dir_rd(i))
      w_dir_rd(i) := true.B
    }
  }

  // Only one normal update publishes per cycle, independently of the fixed
  // Directory result stream. Its set cannot match the simultaneous S4 result.
  val update = RegInit(0.U(n.W))
  val normalReady = mask(ids.map(i => pending(i) && !justAccepted(i) && !replMask(i) && haveBase(i) &&
    !update(i) && !(younger(i) & mask(pending) & ~update).orR))
  update := choose(normalReady)
  val hint = Mux1H(update, uop)
  val normalBase = Mux1H(update, row)
  val oldOrigin = normalBase.head(ways)
  val reuse = (oldOrigin & hint.wayOH).orR
  val releaseInsert = hint.DirRel && (!reuse || (hint.localValid && hint.prefetch))
  val useB = !leader(hint.set,false) && (leader(hint.set,true) || psel(9))
  val insert = Mux(releaseInsert, Cat(true.B, useB), 0.U(2.W))
  val normalNext = Cat(oldOrigin | hint.wayOH, VecInit(lanes.map(i =>
    Mux(hint.wayOH(i) && !(hint.DirRd && hint.prefetch), insert, normalBase(2*i+1,2*i)))).asUInt)

  val response = io.replDirectoryReadResp
  response.ready := true.B
  when (response.valid) { assert(io.ready, "No Directory return before memory initialization") }
  val commit = response.bits
  val returnedOwner = UIntToOH(commit.tracker, n) & Fill(n, response.fire)
  // S3 selects the next owner's full row. If S4 publishes its immediate
  // predecessor on this edge the bypass below also captures that new row.
  val s3 = io.replDirectoryS3
  // A production S3 has exactly one S4 successor. Predecode once, and
  // retain the returned owner check even though it no longer drives fanout.
  val owner = if (config.enableSameSetLateForward) {
    val decoded = RegNext(UIntToOH(s3.bits, n) & Fill(n, s3.valid), 0.U(n.W))
    assert(decoded === returnedOwner, "Wrong or missing S4 transfer")
    decoded
  } else returnedOwner
  // Decode the accepted grant before S3. A stalled request does not enter
  // the pipeline. Keep the live S3 tracker as an independent check.
  val s3Select = if (config.enableSameSetLateForward) {
    val port = io.replDirectoryRead
    val accepted = UIntToOH(port.bits.tracker, n) & Fill(n, port.fire)
    val delayed = RegNext(RegNext(accepted, 0.U(n.W)), 0.U(n.W))
    assert(delayed === (UIntToOH(s3.bits, n) & Fill(n, s3.valid)), "S3 grant mismatch")
    delayed
  } else UIntToOH(s3.bits, n)
  val s3Base = Mux1H(s3Select, row)
  val olderAtS3 = predecessors(s3.bits) & mask(pending)
  // With fixed S1..S4 timing only adjacent grants can require same-edge
  // bypass. Qualify by actual grants, not by presentation of a stalled head.
  val matrixDirect = (olderAtS3 & owner).orR
  val direct = if (config.enableSameSetLateForward) {
    val port = io.replDirectoryRead
    val previous = RegNext(port.bits.set)
    val adjacent = port.fire && RegNext(port.fire, false.B) && previous === port.bits.set
    val forward = RegNext(RegNext(adjacent, false.B), false.B)
    when (s3.valid) { assert(forward === matrixDirect, "Grant order disagrees with S3 predecessor") }
    forward
  } else matrixDirect
  val nextBase = Wire(UInt((3*ways).W))
  val base = if (config.enableSameSetLateForward) {
    val staged = RegNext(nextBase)
    val expected = RegNext(s3.bits)
    val expectedValid = RegNext(s3.valid, false.B)
    when (response.fire) {
      assert(expectedValid && expected === commit.tracker,
        "S4 does not follow the same S3 owner")
      assert(staged === Mux1H(owner, row), "S3 captured stale row for S4")
    }
    staged
  } else Mux1H(owner, row)
  val set = if (config.enableSameSetLateForward) RegNext(uop(s3.bits).set)
            else Mux1H(owner, uop.map(_.set))
  val prefetch = if (config.enableSameSetLateForward) RegNext(uop(s3.bits).prefetch)
                 else (owner & mask(uop.map(_.prefetch))).orR
  val rrpv = lanes.map(i => base(2*i+1,2*i))
  val age = ~Mux1H(commit.wayOH, rrpv)
  val refill = VecInit(lanes.map(i => Mux(commit.wayOH(i), Cat(false.B,prefetch),
    Mux(commit.hasInvalid, rrpv(i), rrpv(i) + age)))).asUInt
  // Form the full post-aging alternatives from the staged row. A late
  // committed way selects both the actual row and the matching next hint.
  // Keep hasInvalid out of the age and rank cones. Both alternatives
  // implement exactly the same two-bit wrap and lowest-index tie break.
  def possibleRow(v: Int, invalid: Boolean): UInt = VecInit(lanes.map { i =>
    if (i == v) Cat(false.B, prefetch)
    else if (invalid) rrpv(i)
    else rrpv(i) + ~rrpv(v)
  }).asUInt
  val onValid = lanes.map(v => possibleRow(v, invalid = false))
  val onInvalid = lanes.map(v => possibleRow(v, invalid = true))
  val alternatives = lanes.map(v => Mux(commit.hasInvalid, onInvalid(v), onValid(v)))
  val selected = Mux1H(commit.wayOH, alternatives)
  // The Directory returns exactly one of retry or a one-hot victim.
  // Treat retry as a parallel, unmodified row rather than a final mux
  // after every victim. Origin is unchanged when the way mask is empty.
  val retained = Mux(commit.retry, base(2*ways-1,0), 0.U)
  val committed = Cat(base.head(ways) & ~commit.wayOH, selected | retained)
  when (response.fire) {
    assert(commit.retry === !commit.wayOH.orR, "Retry must exclude all committed ways")
    assert(committed === Mux(commit.retry, base, Cat(base.head(ways) & ~commit.wayOH, refill)))
  }
  when (response.fire) {
    assert(set === Mux1H(owner, uop.map(_.set)))
    assert(prefetch === (owner & mask(uop.map(_.prefetch))).orR)
    assert(commit.retry || selected === refill, "Incorrect aging on delayed victim selection")
  }
  // One new result per cycle, but independent held responses. Split the
  // wide tag load across groups of eight. A stalled owner retains the tag
  // privately on the next edge, even when another group member commits.
  val firstCycle = RegNext(owner, 0.U(n.W))
  val sharedTags = Seq.tabulate(config.trackerGroups) { g =>
    val lo = g * config.trackersPerLeaf
    val hi = math.min(n, lo + config.trackersPerLeaf) - 1
    RegEnable(commit.tag, owner(hi, lo).orR)
  }
  when (response.fire) {
    assert(owner.orR && (owner & mask(w_dir_rd)).orR, "Directory returned an unowned transaction")
    assert(commit.retry || PopCount(commit.wayOH) === 1.U)
    assert(!update.orR || set =/= hint.set)
    when (!commit.retry && commit.trainPsel) {
      when (leader(set,false) && !psel.andR) { psel := psel + 1.U }
        .elsewhen (leader(set,true) && psel.orR) { psel := psel - 1.U }
    }
  }

  // Ordered publication is a broadcast to the current generation of each
  // younger tracker. Include same-edge admissions. A retry publishes the
  // unmodified snapshot for dependants and creates no physical write.
  val reservedNow = reserve & Fill(n,dirQueue.io.enq.ready)
  unreservedNext := (unreserved & ~reservedNow & ~update) | alloc
  io.debug.published := update | owner
  val retrying = owner & Fill(n,commit.retry)
  activeNext := (active & ~io.debug.write & ~retrying) | alloc
  val heldResponses = mask(io.replResp.map(r => r.valid && !r.ready))
  val notifying = io.debug.write & mask(uop.map(h => h.DirRel && h.wOnly && !config.enableUpdateDirectFire.B))
  busyNext := activeNext | owner | heldResponses | notifying
  // Retain exactly one cycle of publication by value for admission on the
  // publishing edge. Same-set publication this cycle wins over this bypass.
  val prevReplValid = RegNext(response.fire, false.B)
  val prevReplSet = RegNext(set)
  prevReplRow := committed
  val prevNormalValid = RegNext(update.orR, false.B)
  val prevNormalSet = RegNext(hint.set)
  prevNormalRow := normalNext
  for (i <- ids) {
    val currentSet = uop(i).set
    val prevRepl = prevReplValid && currentSet === prevReplSet
    val prevNormal = prevNormalValid && currentSet === prevNormalSet
    when (justAccepted(i) && (prevRepl || prevNormal)) {
      assert(!(prevRepl && prevNormal))
      storedRow(i) := Mux(prevRepl, prevReplRow, prevNormalRow)
      haveBase(i) := true.B
    }
    val recv = response.fire && currentSet === set
    val normal = update.orR && currentSet === hint.set
    fromCommit(i) := pending(i) && recv
    fromNormal(i) := pending(i) && normal
    when (fromNormal(i)) {
      assert(haveBase(i) && prevNormal && !justAccepted(i), "Stale normal update generation")
    }
    when (fromCommit(i)) {
      assert(haveBase(i) && prevRepl && !justAccepted(i), "Stale publication generation")
    }
    when (pending(i) && (recv || normal)) {
      assert(!(recv && normal))
      assert(justAccepted(i) || io.debug.published(i) || (predecessors(i) & io.debug.published).orR)
      haveBase(i) := true.B
    }
    when (io.debug.published(i)) {
      assert(pending(i) && haveBase(i) && !(predecessors(i) & mask(pending)).orR,
        "Publication overtook an older operation")
      pending(i) := false.B
      s_write(i) := !owner(i) || !commit.retry
    }
    when (owner(i)) {
      assert(w_dir_rd(i) && uop(i).ReplRd && !w_response(i))
      w_dir_rd(i) := false.B
      w_response(i) := true.B
      result(i).retry := commit.retry
      result(i).way := OHToUInt(commit.wayOH)
      result(i).meta := commit.meta
    }
    val freshAddress = Cat(sharedTags(i / config.trackersPerLeaf), uop(i).set, 0.U(config.offsetBits.W))
    when (firstCycle(i)) {
      assert(w_response(i))
      io.replResp(i).bits.paddr := freshAddress
      when (!io.replResp(i).ready) { result(i).paddr := freshAddress }
    }
    when (w_response(i)) { assert(!pending(i) && uop(i).ReplRd) }
    when (s_update_done(i)) { assert(!active(i) && uop(i).DirRel) }
  }
  nextBase := Mux(direct, committed, s3Base)
  val late = Mux1H(commit.wayOH, lanes.map(v =>
    Mux(commit.hasInvalid, candidate(onInvalid(v)), candidate(onValid(v)))))
  // The one-hot sum for a retry is zero. Resolve the bypass and the
  // independent S3 selection in parallel, including an adjacent retry.
  val regularHint = pickHint(s3Select)
  io.replDirectoryS3Candidate := Mux(direct, late, 0.U) |
    Mux(!direct || commit.retry, regularHint, 0.U)
  when (s3.valid) {
    assert(io.replDirectoryS3Candidate === candidate(nextBase), "Parallel refinement mismatch")
    assert(mask(pending)(s3.bits) && mask(w_dir_rd)(s3.bits) && mask(haveBase)(s3.bits), "S3 has no candidate owner")
    assert(!(olderAtS3 & ~owner).orR,
      "Directory S3 candidate was not resolved by its older same-set response")
    assert(!direct || olderAtS3 === owner, "Late bypass must use the immediate predecessor")
  }
  // Instrumentation is elaboration-only. Sum waiting *trackers* per cycle,
  // not just cycles with any waiter. With a drained window, divide by the
  // corresponding grant count for average additional arbitration latency.
  if (p.lift(PerfCounterOptionsKey).exists(_.enablePerfPrint)) {
    def count(name: String, events: UInt): Unit =
      XSPerfAccumulate(s"engine_$name", Mux(io.ready, events, 0.U))
    def trackers(bits: UInt): UInt = PopCount(ids.map(i => bits(i)))
    val issued = grants.reduce(_ | _)
    val replPending = mask(pending) & replMask
    val held = mask(io.replResp.map(r => r.valid && !r.ready))
    count("ready_cycles", io.ready)
    count("tracker_cycles", trackers(busy))
    XSPerfMax("engine_occupancy", trackers(busy), io.ready)
    count("candidate_cycles", trackers(replPending & ~mask(w_dir_rd)))
    count("dependency_cycles", trackers(mask(ids.map(i => pending(i) && !justAccepted(i) &&
      !haveBase(i) && !w_read(i) && younger(i).orR))))
    count("read_pipeline_cycles", trackers(w_read))
    count("write_pipeline_cycles", trackers(w_write))
    count("write_order_cycles", trackers(awaitingGrant & ~canWrite))
    count("normal_pending_cycles", trackers(mask(pending) & ~replMask))
    count("normal_admission_wait", PopCount(io.dirRd.map(x => x.valid && !x.ready)) +&
      PopCount(io.dirRel.map(x => x.valid && !x.ready)))
    // One physical grant moves both the RRPV and origin rows.
    count("row_read_wait", trackers(s_read & ~issued))
    count("row_read_grants", trackers(s_read & issued))
    count("row_write_wait", trackers(canWrite & ~issued))
    count("row_write_grants", trackers(canWrite & issued))
    count("directory_arb_wait", trackers(s_dir_rd & ~reservedNow))
    count("directory_port_wait", io.replDirectoryRead.valid && !io.replDirectoryRead.ready)
    count("directory_grants", io.replDirectoryRead.fire)
    count("directory_reserved_cycles", trackers(mask(w_dir_rd)))
    count("allocation_retry", PopCount(io.replRdRetry))
    count("directory_retry", response.fire && commit.retry)
    count("replacements", trackers(replacements))
    count("response_stall", trackers(held))
    count("response_cycles", trackers(replPending | mask(w_response)))
    count("responses", PopCount(io.replResp.map(_.fire)))
    for ((name, release) <- Seq("hit" -> false, "release" -> true)) {
      val selected = doRelease === release.B
      val kind = if (release) mask(uop.map(_.DirRel)) else mask(uop.map(_.DirRd))
      count(s"${name}_accepted", selected && normals.orR)
      count(s"${name}_completed", trackers(io.debug.write & kind))
      count(s"${name}_dropped", selected && io.debug.dropped.orR)
    }
    count("direct_accepted", config.enableUpdateDirectFire.B && normals.orR)
    count("direct_dropped", io.debug.dropped.orR)
    count("release_done", PopCount(s_update_done))
    val train = response.fire && !commit.retry && commit.trainPsel
    count("psel_up", train && leader(set, false) && !psel.andR)
    count("psel_down", train && leader(set, true) && psel.orR)
    XSPerfReference("engine_psel", psel)
    for (b <- banks) {
      val write = memory.io.write(b)
      count(s"bank_${b}_writes", write)
      count(s"bank_${b}_reads", memory.io.read(b))
      val data = RegEnable(memory.io.data(b), 0.U((3*ways).W), write)
      val index = RegEnable(memory.io.set(b), 0.U(config.setBits.W), write)
      XSPerfReference(s"engine_bank_${b}_last_set", index)
      XSPerfReference(s"engine_bank_${b}_last_rrpv", data(2*ways-1,0))
      XSPerfReference(s"engine_bank_${b}_last_origin", data.head(ways))
    }
  }

  io.debug.psel := psel
  io.debug.valid := VecInit(busy.asBools)
  io.debug.trackerOccupancy := PopCount(busy)
  for (i <- ids) { io.debug.code(i) := Cat(uop(i).DirRel,uop(i).DirRd,uop(i).ReplRd) }
}

case class L2DRRIPRSQConfig(
  sramSuffix: String = "l2_rsq",
  tshrs: Int = 32,
  sets: Int = 1024,
  ways: Int = 8,
  physicalAddrWidth: Int = 24,
  tagWidth: Int = 8,
  metaWidth: Int = 8,
  offsetBits: Int = 6,
  hasMbist: Boolean = false,
  hasSramCtl: Boolean = false,
  enableUpdateDirectFire: Boolean = false,
  banks: Int = 2,
  enableSameSetLateForward: Boolean = true
) {
  require(tshrs > 1, "The engine requires at least two trackers")
  require(banks == 1 || banks == 2)
  require(sets >= 4 && isPow2(sets), "Replacement sets must be a power of two at least four")
  require(ways >= 4 && isPow2(ways), "Replacement ways must be a power of two at least four")
  require(physicalAddrWidth > offsetBits + log2Ceil(sets), "Physical address does not contain a tag")
  require(tagWidth == physicalAddrWidth - offsetBits - log2Ceil(sets), "Inconsistent replacement tag width")
  require(metaWidth > 0, "Replacement response meta width must be positive")
  val trackersPerLeaf = 8
  val trackerGroups = (tshrs + trackersPerLeaf - 1) / trackersPerLeaf
  val setBits: Int = log2Ceil(sets)
  val wayBits: Int = log2Ceil(ways)
  val tshrBits: Int = log2Ceil(tshrs) max 1
}

object L2DRRIPRSQConfig {
  def fromL2(paramL2: L2Params, tagAliasWidth: Int): L2DRRIPRSQConfig = {
    require(paramL2.replacement == "drrip")
    val offset = log2Ceil(paramL2.blockBytes)
    val sets = log2Ceil(paramL2.sets)
    L2DRRIPRSQConfig(
      sramSuffix = "l2",
      tshrs = paramL2.mshrSize,
      sets = paramL2.sets,
      ways = paramL2.ways,
      physicalAddrWidth = paramL2.physicalAddrWidth,
      tagWidth = paramL2.physicalAddrWidth - offset - sets,
      metaWidth = 5 + tagAliasWidth,
      offsetBits = offset,
      hasMbist = paramL2.hasMbist,
      hasSramCtl = paramL2.hasSramCtl,
      enableUpdateDirectFire = paramL2.enableUpdateDirectFire
    )
  }
}

class L2DRRIPRSQUOPs extends Bundle {
  val DirRd = Bool()
  val ReplRd = Bool()
  val DirRel = Bool()
}

class L2DRRIPRSQUpdatePayload(val config: L2DRRIPRSQConfig) extends L2DRRIPRSQUOPs {
  val set = UInt(config.setBits.W)
  val wayOH = UInt(config.ways.W)
  val prefetch = Bool()
  val localValid = Bool()
  val wOnly = Bool()
}

class L2DRRIPRSQReplRdRequest(val config: L2DRRIPRSQConfig) extends Bundle {
  val paddr = UInt(config.physicalAddrWidth.W)
  val prefetch = Bool()
  val miss = Bool()
}

class L2DRRIPRSQReplResp(val config: L2DRRIPRSQConfig) extends Bundle {
  val retry = Bool()
  val way = UInt(config.wayBits.W)
  val paddr = UInt(config.physicalAddrWidth.W)
  val meta = UInt(config.metaWidth.W)
}

class L2DRRIPRSQReplDirectoryRead(val config: L2DRRIPRSQConfig) extends Bundle {
  val tracker = UInt(config.tshrBits.W)
  val paddr = UInt(config.physicalAddrWidth.W)
  val set = UInt(config.setBits.W)
  val candidate = UInt(config.wayBits.W)
  val miss = Bool()
}

class L2DRRIPRSQReplDirectoryReadResp(val config: L2DRRIPRSQConfig) extends Bundle {
  val tracker = UInt(config.tshrBits.W)
  val retry = Bool()
  val wayOH = UInt(config.ways.W)
  val hasInvalid = Bool()
  val trainPsel = Bool()
  val tag = UInt(config.tagWidth.W)
  val meta = UInt(config.metaWidth.W)
}

class L2DRRIPRSQDebug(val config: L2DRRIPRSQConfig) extends Bundle {
  val readValid = Input(Bool())
  val readSet = Input(UInt(config.setBits.W))
  val readReady = Output(Bool())
  val respValid = Output(Bool())
  val respSet = Output(UInt(config.setBits.W))
  val respRepl = Output(UInt((2 * config.ways).W))
  val respOrigin = Output(UInt(config.ways.W))
  val psel = Output(UInt(10.W))
  val rrpvRead = Output(Bool())
  val originRead = Output(Bool())
  val bankRead = Output(Vec(config.banks,Bool()))
  val bankWrite = Output(Vec(config.banks,Bool()))

  val allocated = Output(UInt(config.tshrs.W))
  val dropped = Output(UInt(config.tshrs.W))
  val write = Output(UInt(config.tshrs.W))
  val published = Output(UInt(config.tshrs.W))
  val trackerOccupancy = Output(UInt((log2Ceil(config.tshrs + 1) max 1).W))
  val valid = Output(Vec(config.tshrs, Bool()))
  val code = Output(Vec(config.tshrs, UInt(3.W)))
}

class L2DRRIPRSQEngineIO(val config: L2DRRIPRSQConfig) extends Bundle {
  val ready = Output(Bool())
  val directoryInitialized = Input(Bool())

  val replRd = Vec(config.tshrs, Flipped(Decoupled(new L2DRRIPRSQReplRdRequest(config))))
  val dirRd = Vec(config.tshrs, Flipped(Decoupled(new L2DRRIPRSQUpdatePayload(config))))
  val dirRel = Vec(config.tshrs, Flipped(Decoupled(new L2DRRIPRSQUpdatePayload(config))))

  val replDirectoryRead = Decoupled(new L2DRRIPRSQReplDirectoryRead(config))
  val replDirectoryReadResp = Flipped(Decoupled(new L2DRRIPRSQReplDirectoryReadResp(config)))
  val replDirectoryS3 = Flipped(Valid(UInt(config.tshrBits.W)))
  val replDirectoryS3Candidate = Output(UInt(config.wayBits.W))

  val replRdRetry = Output(Vec(config.tshrs, Bool()))
  val replResp = Vec(config.tshrs, Decoupled(new L2DRRIPRSQReplResp(config)))
  val dirRdUpdateFire = Output(Vec(config.tshrs, Bool()))
  val dirRelUpdateFire = Output(Vec(config.tshrs, Bool()))
  val dirRelUpdateDone = Output(Vec(config.tshrs, Bool()))

  val debug = new L2DRRIPRSQDebug(config)
}

/** One direct, unencoded REQ endpoint. Retry qualifies only a request fire. */
class L2ReplacementREQPort(c: L2DRRIPRSQConfig) extends Bundle {
  val rd = Decoupled(new L2DRRIPRSQReplRdRequest(c))
  val retry = Input(Bool())
  val resp = Flipped(Decoupled(new L2DRRIPRSQReplResp(c)))
}

class L2ReplacementPort(c: L2DRRIPRSQConfig) extends Bundle {
  val req = new L2ReplacementREQPort(c)
  val hit = Decoupled(new L2DRRIPRSQUpdatePayload(c))
  val release = Decoupled(new L2DRRIPRSQUpdatePayload(c))
  val releaseDone = Input(Bool())
}
