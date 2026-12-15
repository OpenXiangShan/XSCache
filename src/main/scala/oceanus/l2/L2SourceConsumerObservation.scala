package oceanus.l2

import chisel3._
import chisel3.util._
import oceanus.compactchi.CCHIOpcode
import org.chipsalliance.cde.config.Parameters
import utility._

/** Exact first RS/RU/MU per prefetch lifetime, across all slices of one L2.
  * The existing live Meta and buffer slot are the records. No sampled table,
  * address matching, or changes to the functional interfaces are needed.
  */
object L2SourceConsumerObservation {
  import L2PrefetchObservation.read

  private val sources = Seq("sms" -> L2PfSource.SMS, "bop" -> L2PfSource.BOP,
    "pbop" -> L2PfSource.PBOP, "stream" -> L2PfSource.Stream, "stride" -> L2PfSource.Stride,
    "tp" -> L2PfSource.TP, "berti" -> L2PfSource.Berti, "nl" -> L2PfSource.NL, "cdp" -> L2PfSource.CDP)

  private val consumers = Seq("rs" -> CCHIOpcode.ReadShared, "ru" -> CCHIOpcode.ReadUnique,
    "mu" -> CCHIOpcode.MakeUnique)

  // A zero source denotes no event. Tap each leaf once, before expanding by source.
  private class Events(t: L2TSHR) {
    private val req = t.vPipeREQ
    private val priorPfSource = read(t.meta.pfSource)
    private val written = read(t.meta_write_REQ_meta.pfSource)
    private val mark = read(t.meta_write_REQ_mask.pfSource) && written =/= 0.U &&
      read(t.meta_write_REQ_mask.state) && read(t.meta_write_REQ_meta.state) =/= L2Directory.MetaState.I
    private val hit = read(t.meta.hit)
    private val consumed = read(req.prefetched_hit_consume)
    private val fromRO = read(req.p_rxreq_readonce)
    // The local write makes the new generation visible to RBE followers.
    // A later Directory writeback is not another install. ReadOnce preserves
    // the generation transferred from the buffer, even across perf.clean.
    val install = Mux(mark && !fromRO, written, 0.U)
    val moveIn = Mux(mark && fromRO, written, 0.U)
    val remarked = Mux(mark && hit && !consumed, priorPfSource, 0.U)
    val first = Mux(consumed, priorPfSource, 0.U)
    val evict = read(t.io.bopPerfSource(L2BOPPerf.UselessEvict))
    val snoop = read(t.io.bopPerfSource(L2BOPPerf.UselessSnoop))
    val opcode = read(req.io.UpRXREQ.bits.Opcode)

    private val remove = t.io.pfConsume.map(x => read(x)).getOrElse(false.B)
    private val buf = t.io.pfResult.map(x => read(x.line.pfSource)).getOrElse(0.U)
    private val refill = read(req.io.pfRefill)
    private val exclusive = opcode === CCHIOpcode.ReadUnique.U || opcode === CCHIOpcode.MakeUnique.U
    private val serve = refill && opcode === CCHIOpcode.ReadShared.U
    private val move = refill && opcode === CCHIOpcode.ReadOnce.U
    // Directory wins dual hits. On a directory miss RU/MU remove the copy
    // and take the normal downstream path, without using its data/permission.
    private val use = serve || (remove && !hit && exclusive)
    val bufFirst = Mux(use, buf, 0.U)
    val moveOut = Mux(move, buf, 0.U)
    val discard = Mux(remove && !move && !use, buf, 0.U)
  }

  def apply(slices: Seq[L2TSHRCtrl])(implicit p: Parameters): Unit = {
    val events = slices.flatMap(_.tshrs).map(t => new Events(t))
    val buffers = slices.flatMap(_.prefetchBuffer)
    val installed = buffers.map(b => Mux(read(b.install), read(b.io.fill.bits.pfSource), 0.U))
    val losses = buffers.map(_.observedLossSources.get)
    val invalidated = losses.map(x => read(x._1))
    val overwritten = losses.map(x => read(x._2))
    val owner = chisel3.XSCompatibility.currentModule

    for ((src, id) <- sources) {
      def count(xs: Seq[UInt]): UInt = if (xs.isEmpty) 0.U else PopCount(xs.map(_ === id.U))
      def emit(name: String, n: UInt): UInt = {
        XSPerfAccumulate(s"pfsrc_$name", n)
        n
      }

      val l2 = emit(s"install_${src}_l2", count(events.map(_.install)))
      val buf = emit(s"install_${src}_buf", count(installed))
      emit(s"install_$src", l2 +& buf)
      val (l2Uses, bufUses) = consumers.map { case (name, op) =>
        val a = emit(s"first_${src}_l2_$name", PopCount(events.map(e => e.first === id.U && e.opcode === op.U)))
        val b = emit(s"first_${src}_buf_$name", PopCount(events.map(e => e.bufFirst === id.U && e.opcode === op.U)))
        emit(s"first_${src}_$name", a +& b)
        (a, b)
      }.unzip

      val evict = emit(s"unused_${src}_l2_evict", count(events.map(_.evict)))
      val snoop = emit(s"unused_${src}_l2_snoop", count(events.map(_.snoop)))
      val remark = emit(s"unused_${src}_l2_remark", count(events.map(_.remarked)))
      val overwrite = emit(s"unused_${src}_buf_overwrite", count(overwritten))
      val kill = emit(s"unused_${src}_buf_snoop", count(invalidated))
      val discard = emit(s"unused_${src}_buf_discard", count(events.map(_.discard)))
      val lostL2 = emit(s"unused_${src}_l2", evict +& snoop +& remark)
      val lostBuf = emit(s"unused_${src}_buf", overwrite +& kill +& discard)
      emit(s"unused_$src", lostL2 +& lostBuf)
      val leave = emit(s"ro_${src}_leave_buf", count(events.map(_.moveOut)))
      val arrive = emit(s"ro_${src}_enter_l2", count(events.map(_.moveIn)))

      // XSPerfAccumulate prints next_counter including the dump edge, then
      // clears the accumulator on clean. Snapshot *post-edge* live balances
      // on clean so an event on that edge belongs only to the preceding window.
      def balance(in: UInt, out: UInt): UInt = {
        val live = RegInit(0.U(32.W))
        val next = live + in - out
        live := next
        next
      }
      val endL2 = balance(l2 +& arrive, lostL2 +& l2Uses.reduce(_ +& _))
      val endBuf = balance(buf, lostBuf +& leave +& bufUses.reduce(_ +& _))
      val moving = balance(leave, arrive)
      XSLog.registerCaller { ctrl =>
        def snapshot(value: UInt): (UInt, UInt) = {
          val end = read(value)
          val start = RegEnable(end, 0.U(32.W), ctrl.clean)
          (start, end)
        }
        val (a0, a1) = snapshot(endL2)
        val (b0, b1) = snapshot(endBuf)
        val (m0, m1) = snapshot(moving)
        def printValue(name: String, n: UInt): Unit =
          XSPerfPrint(owner)(ctrl.dump, p"pfsrc_$name, $n\n")
        printValue(s"start_${src}_l2", a0)
        printValue(s"start_${src}_buf", b0)
        printValue(s"start_$src", a0 +& b0)
        printValue(s"still_resident_${src}_l2", a1)
        printValue(s"still_resident_${src}_buf", b1)
        printValue(s"still_resident_$src", a1 +& b1)
        printValue(s"ro_${src}_pending_start", m0)
        printValue(s"ro_${src}_pending_end", m1)
      }
    }
  }
}
