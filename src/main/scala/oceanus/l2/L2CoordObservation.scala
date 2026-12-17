package oceanus.l2

import chisel3._
import chisel3.util._
import oceanus.compactchi.CCHIOpcode
import org.chipsalliance.cde.config.Parameters
import utility._
import scala.collection.mutable

/** Read-only OFF-path observation. No shadow tags or protocol changes. All
  * events for a sampled line use the same predicate, including warmup.
  * The exact suppression matrix does not depend on trace completeness.
  */
object L2CoordObservation {
  import L2PrefetchObservation.read
  private val groups = Seq("stream", "vbop", "other")
  private def group(s: UInt): UInt =
    Mux(s === L2PfSource.Stream.U, 0.U, Mux(s === L2PfSource.BOP.U, 1.U, 2.U))

  // A power-of-two stride must not pin the sample to a set or a slice.
  // Fold shifted chunks too: plain XOR would constrain map4 parity.
  // Each aligned 512-line block has exactly one selected physical line.
  private def sampled(line: UInt): Bool = {
    val x = line.pad(42)
    val a = x(17, 9)
    val b = x(26, 18)
    val c = x(35, 27)
    x(8, 0) === (a ^ (a >> 2) ^ b ^ (b >> 1) ^ c ^ (c >> 3) ^ x(41, 36))
  }

  def apply(top: L2Top)(implicit p: Parameters): Unit = {
    require(top.paramL2.blockBytes == 64 && top.paramL2.physicalAddrWidth <= 48)
    val now = RegInit(0.U(64.W))
    now := now + 1.U
    XSPerfReference("pfcoord_cycle", now)
    val counts = mutable.LinkedHashMap.empty[String, mutable.ArrayBuffer[UInt]]
    def add(k: String, n: UInt): Unit = counts.getOrElseUpdate(k, mutable.ArrayBuffer.empty) += n
    def sources(k: String, en: Bool, src: UInt): Unit = {
      val g = group(src)
      groups.zipWithIndex.foreach { case (name, i) => add(s"${k}_$name", en && g === i.U) }
    }

    // One packet per active lane, including concurrent event bits. Stop only
    // between complete cycles. Never silently classify a truncated trace.
    val requested = mutable.ArrayBuffer.empty[Bool]
    val printed = RegInit(0.U(32.W))
    val room = printed < 131072.U
    val owner = chisel3.XSCompatibility.currentModule
    XSLog.registerCaller { ctrl =>
      val boundary = read(now)
      val startCycle = RegEnable(boundary + 1.U, 0.U(64.W), ctrl.clean)
      XSPerfPrint(owner)(ctrl.dump, p"pfcoord_start_cycle, $startCycle\n")
    }
    def packet(en: Bool, line: UInt, kind: Int, si: Int, slot: UInt, src: UInt,
               op: UInt, detail: UInt, reqs: UInt, fills: UInt): Unit = {
      val selected = en && sampled(line)
      requested += selected
      XSPerfPrint(owner)(room && selected,
        p"pfcoord_evt, $now $kind $si $slot $line $src $op $detail $reqs $fills\n")
    }

    // First offered cycle at each external port, before L2 arbitration.
    // A held valid is one request. The slot field here is the port index.
    top.postSAM_UpREQs.zipWithIndex.foreach { case (port, i) =>
      val held = RegNext(port.valid && !port.ready, false.B)
      val ctx = top.io.pfTrain.flatMap(_.lift(i)).map(_.reqSource).getOrElse(0.U(5.W))
      val opcode = port.bits.Opcode
      val readOp = Seq(CCHIOpcode.ReadShared, CCHIOpcode.ReadUnique, CCHIOpcode.MakeUnique,
        CCHIOpcode.ReadOnce).map(o => opcode === o.U).reduce(_ || _)
      packet(port.valid && !held && readOp, port.bits.Addr >> 6, 6, 0, i.U, 0.U,
        opcode, Cat(ctx, port.bits.SrcID.pad(12), port.bits.TxnID.pad(12)), 0.U, 0.U)
    }

    top.vbopStub.foreach { v =>
      val f = v.reqFilter
      val accept = read(f.accepted)
      val tlb = v.io.tlb.resp
      add("vbop_generate", read(v.generate))
      add("vbop_filter_in", read(f.io.in.valid))
      add("vbop_filter_accept", accept)
      add("vbop_samepage", accept && read(f.io.in.bits.translated))
      add("vbop_tlb_ok", tlb.fire && !tlb.bits.dropped)
      add("vbop_tlb_drop", tlb.fire && tlb.bits.dropped)
      add("vbop_pa_out", v.io.req.fire)
    }
    top.io.pfRecv.foreach { r =>
      add("stream_recv_raw", r.addr_valid && L2PfSource.fromMemReqSource(r.pf_source) === L2PfSource.Stream.U)
    }

    for ((slice, si) <- top.slices.zipWithIndex) {
      val reqs = RegInit(0.U(48.W))
      val fills = RegInit(0.U(48.W))
      val incoming = mutable.ArrayBuffer.empty[Bool]
      val marks = mutable.ArrayBuffer.empty[Bool]
      val in = slice.io.UpRXREQ
      val internal = in.bits.SrcID === top.config.pfSrcID.U
      val source = Mux(internal, L2PrefetchTxnID.decode(in.bits.TxnID), 0.U)
      val direct = top.pfRecvReqs.lift(si).map(_.fire).getOrElse(false.B)
      val ingress = in.bits.Addr >> 6
      val externalRead = !internal && Seq(CCHIOpcode.ReadShared, CCHIOpcode.ReadUnique,
        CCHIOpcode.MakeUnique).map(o => in.bits.Opcode === o.U).reduce(_ || _)
      val valids = slice.tshrs.map(t => read(t.io.valid))
      val addresses = slice.tshrs.map(t => read(t.tshr_paddr) >> 6)
      val matches = valids.zip(addresses).map { case (v, a) => v && a === ingress }
      val full = valids.dropRight(3).reduce(_ && _)
      val stall = in.valid && !in.ready
      val sameLine = matches.reduce(_ || _)
      val blocked = stall && externalRead && full && !sameLine
      val cpuBlocked = blocked && top.io.pfTrain.map { trains =>
        trains.zip(top.config.upstream.type1).map { case (train, port) =>
          in.bits.SrcID === port.nid.U && MemReqSource.isCPUReq(train.reqSource)
        }.reduce(_ || _)
      }.getOrElse(false.B)
      add("cpu_blocked", cpuBlocked)
      val blockTime = RegInit(0.U(48.W))
      when(cpuBlocked) { blockTime := blockTime + 1.U }
      add("external_blocked", blocked)
      add("external_same_line_wait", stall && externalRead && sameLine)
      add("pf_same_line_wait", stall && internal && sameLine)
      add("req_stall", stall)
      add("occupancy", PopCount(valids))
      add("shared_full", full)
      val reused = slice.tshrs.map(t => read(t.io.fromAlloc.reuse.REQ))
      val fresh = slice.tshrs.map(t => read(t.io.fromAlloc.alloc.REQ))
      val slot = OHToUInt(VecInit(fresh.zip(reused).map { case (a,b) => a || b }))
      val reuse = reused.reduce(_ || _)
      add("bad_slot", in.fire && PopCount(fresh ++ reused) =/= 1.U)
      add("unknown_internal", in.fire && internal && source === 0.U)
      val context = slice.io.UpRXREQTrain.map(_.reqSource).getOrElse(0.U(5.W))
      sources("alloc", in.fire && internal && !reuse, source)
      sources("reuse", in.fire && internal && reuse, source)
      sources("direct", direct, source)
      incoming += direct
      packet(in.fire, ingress, 3, si, slot, source, in.bits.Opcode,
        Cat(in.bits.SrcID.pad(12), in.bits.TxnID.pad(12), context, internal, direct, reuse), reqs, fills)

      // Queue ID zero is the mixed Recv fallback. Source is always decoded
      // from the affected entry, including the *victim* on overwrite.
      val queues = top.pfObservationQueues.toSeq.collect { case (i,s,q) if i == si => (s,q) } ++
        top.recvFallback.lift(si).map(q => (0,q))
      queues.foreach { case (qid,q) =>
        val e = q.io.enq
        val d = q.io.deq
        val es = L2PrefetchTxnID.decode(e.bits.TxnID)
        val ds = L2PrefetchTxnID.decode(d.bits.TxnID)
        val issued = top.pfQueues(si)
        val delivered = if (qid == 0) d.fire else d.fire && issued.fire &&
          L2PrefetchTxnID.decode(issued.bits.TxnID) === qid.U
        val removed = d.fire && !delivered
        incoming += e.fire
        sources("enqueue", e.fire, es)
        sources("overwrite", q.io.overwrite, ds)
        sources("drain", removed, ds)
        sources("dequeue", delivered, ds)
        packet(e.fire, e.bits.Addr >> 6, 1, si, qid.U, es, 0.U, 0.U, reqs, fills)
        packet(q.io.overwrite || d.fire, d.bits.Addr >> 6, 2, si, qid.U, ds, 0.U,
          Cat(q.io.overwrite, removed), reqs, fills)
      }

      for ((t, ti) <- slice.tshrs.zipWithIndex) {
        val r = t.vPipeREQ
        val exec = read(r.rxreq_fire)
        val pf = read(r.requestFromPrefetch)
        val external = read(r.rxreq_demand)
        val exSrc = Mux(exec && pf, read(r.rxreqPfSource), 0.U)
        val opcode = read(r.io.UpRXREQ.bits.Opcode)
        val origin = r.io.UpRXREQTrain.map(x => read(x.reqSource)).getOrElse(0.U(5.W))
        val prior = Mux(read(t.meta.hit), read(t.meta.pfSource), 0.U)
        val written = read(t.meta_write_REQ_meta.pfSource)
        val install = read(t.meta_write_REQ_mask.pfSource) && written =/= 0.U &&
          read(t.meta_write_REQ_mask.state) && read(t.meta_write_REQ_meta.state) =/= L2Directory.MetaState.I
        val first = read(r.prefetched_hit_consume)
        val suppressed = read(r.io.bopPerf.redundant)
        val down = read(r.io.bopPerf.issuedDownstream)
        val active = read(r.io.bopPerf.activePrefetch)
        val activeSrc = read(r.io.bopPerf.activePrefetchSource)
        val grant = read(t.proxyDir.io.rd_accept)
        val data = read(r.dn_rxdat_compdata_first) || read(r.dn_rxdat_datasepresp_first)
        val retry = active && read(r.p_txreq_reissue) && read(r.io.DnTXREQ.valid) && read(r.io.DnTXREQ.ready)
        val ack = active && read(r.io.DnRXRSP.valid) && read(r.io.DnRXRSP.bits.Opcode.get) === 3.U
        val credit = active && read(r.io.fromPCreditPool)
        val release = valids(ti) && read(t.tshr_dealloc)
        val invalidate = read(t.meta_write_invalidates) && read(t.meta.hit)
        val evict = invalidate && read(r.meta_wr_state_evictback_I)
        val snoop = invalidate && read(t.meta_write_SNP_mask.state)
        val changed = read(t.meta_write_allocates)
        val commit = read(t.meta_commit_valid)
        val tag = read(t.tag_write_REQ_mask)
        val stateChange = read(t.meta_write_REQ_mask.state) &&
          (!read(t.meta.hit) || read(t.meta_write_REQ_meta.state) =/= read(t.meta.state))
        val modified = read(t.meta_write_EVT_mask.state) || read(t.meta_write_EVT_mask.dirty) ||
          read(t.meta_write_SA_mask.state) || read(t.meta_write_SNP_mask.state)
        val line = addresses(ti)
        marks += install
        sources("issue", down, activeSrc)
        sources("return", data && active, activeSrc)
        sources("install", install, written)
        sources("remark", install && prior =/= 0.U && !first, prior)
        sources("execute", exec && !external, exSrc)
        sources("reissue", retry, activeSrc)
        sources("retry_ack", ack, activeSrc)
        sources("credit", credit, activeSrc)
        sources("unused_evict", read(t.io.bopPerf(L2BOPPerf.UselessEvict)), prior)
        sources("unused_snoop", read(t.io.bopPerf(L2BOPPerf.UselessSnoop)), prior)
        val cpu = MemReqSource.isCPUReq(origin)
        for ((name, op) <- Seq("rs" -> CCHIOpcode.ReadShared, "ru" -> CCHIOpcode.ReadUnique,
          "mu" -> CCHIOpcode.MakeUnique)) {
          val consumed = first && opcode === op.U
          sources(s"first_$name", consumed, prior)
          sources(s"cpu_first_$name", consumed && cpu, prior)
        }
        val prevGroup = Mux(prior === 0.U, 3.U, group(prior))
        val currentGroup = group(exSrc)
        for ((a,i) <- groups.zipWithIndex; (b,j) <- (groups :+ "unmarked").zipWithIndex) {
          add(s"suppress_${a}_on_$b", suppressed && currentGroup === i.U && prevGroup === j.U)
        }
        // Charge only the fresh REQ's allocation-to-execution interval.
        // Retrospective cohort, including carry-in, booked on execution.
        val pending = RegInit(false.B)
        val start = Reg(UInt(48.W))
        val startBlocked = Reg(UInt(48.W))
        when(exec || release || read(t.tshr_alloc)) { pending := false.B }
        when(fresh(ti) && internal) {
          pending := true.B
          start := now(47,0)
          startBlocked := blockTime
        }
        add("pending_abort", pending && !exec && (release || read(t.tshr_alloc)))
        val cross = suppressed && pending && ((prevGroup === 0.U && currentGroup === 1.U) ||
          (prevGroup === 1.U && currentGroup === 0.U))
        add("fresh_pf_dir_grant", grant && pending)
        add("cross_fresh", cross)
        add("cross_fresh_slots", Mux(cross, now(47,0) - start, 0.U))
        add("cross_fresh_cpu_blocked_slots", Mux(cross, blockTime + cpuBlocked.asUInt - startBlocked, 0.U))
        add("pf_reuse_active_cross", reused(ti) && internal && active &&
          ((source === L2PfSource.BOP.U && activeSrc === L2PfSource.Stream.U) ||
            (source === L2PfSource.Stream.U && activeSrc === L2PfSource.BOP.U)))
        val flags = VecInit(Seq(exec, suppressed, down, data && active, install, first, invalidate,
          evict, snoop, changed, modified, retry, credit, grant, release, read(t.meta_drop))).asUInt
        val detail = Cat(exec && external, stateChange, tag, commit, ack, Mux(exec, origin, 0.U(5.W)), Mux(install, written, 0.U),
          Mux(down || data || retry || credit || ack, activeSrc, 0.U), Mux(exec || invalidate, prior, 0.U), flags)
        packet(valids(ti) && (flags.orR || ack || commit || tag), line, 4, si, ti.U, exSrc, Mux(exec, opcode, 0.U),
          detail, reqs, fills)
      }
      reqs := reqs + PopCount(incoming.toSeq)
      fills := fills + PopCount(marks.toSeq)
    }
    val tx = top.chiLink.io.out.txreq
    val txOp = tx.flit.Opcode.get
    val linkRead = tx.flitv && Seq(1,2,3,4,7,0x26,0x41,0x4c).map(txOp === _.U).reduce(_ || _)
    add("link_read", linkRead)
    packet(linkRead, tx.flit.Addr.get >> 6, 5, 0, tx.flit.TxnID.get, 0.U, txOp,
      tx.flit.AllowRetry.get, 0.U, 0.U)
    val n = PopCount(requested.toSeq)
    when(room) { printed := printed + n }
    add("records", Mux(room, n, 0.U))
    add("lost", Mux(room, 0.U, n))
    XSPerfReference("pfcoord_records_total", printed + Mux(room, n, 0.U))
    XSPerfReference("pfcoord_slices", top.slices.size.U)
    val totals = counts.map { case (k, xs) =>
      val total = if (xs.forall(_.isInstanceOf[Bool])) PopCount(xs.toSeq.map(_.asBool))
        else VecInit(xs.toSeq).reduceTree(_ +& _)
      XSPerfAccumulate(s"pfcoord_$k", total)
      k -> total
    }
    // Delta accounts span perf.clean. They are independent of the PA sample.
    for (g <- groups) {
      def n(k: String): UInt = totals.getOrElse(s"${k}_$g", 0.U)
      def balance(name: String, plus: UInt, minus: UInt): Unit = {
        val live = RegInit(0.U(48.W))
        val after = live + plus - minus
        live := after
        XSLog.registerCaller { ctrl =>
          val end = read(after)
          val start = RegEnable(end, 0.U(48.W), ctrl.clean)
          XSPerfPrint(owner)(ctrl.dump, p"pfcoord_start_${name}_$g, $start\n")
          XSPerfPrint(owner)(ctrl.dump, p"pfcoord_end_${name}_$g, $end\n")
        }
      }
      balance("queue", n("enqueue"), n("overwrite") +& n("drain") +& n("dequeue"))
      balance("rbe", n("alloc") +& n("reuse"), n("execute"))
      balance("resident", n("install"), n("first_rs") +& n("first_ru") +& n("first_mu") +&
        n("unused_evict") +& n("unused_snoop") +& n("remark"))
    }
  }
}
