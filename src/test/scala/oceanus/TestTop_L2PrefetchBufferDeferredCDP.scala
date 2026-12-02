package oceanus

import chisel3._
import chisel3.aop.Select
import chisel3.util.experimental.BoringUtils
import oceanus.l2._
import org.chipsalliance.cde.config.Parameters

/** Read-only probes: select existing block-local signals without editing RTL.
  * No force, cancellation, extra state, or alternative scan equation is added.
  */
class DeferredCDPProbe(implicit p: Parameters) extends Bundle {
  val activePrefetch = Bool()
  val cdpBufferValid = Bool()
  val cdpPending = Bool()
  val cdpRetiringScan = Bool()
  val cdpFull = Bool()
  val cdpHasContext = Bool()
  val cdpPrefetchScan = Bool()
  val dealloc = Bool()
  val context = new L2CDPContext
}

object DeferredCDPProbe {
  def connect(out: DeferredCDPProbe, t: L2TSHR): Unit = {
    val data = Select.registers(t) ++ Select.wires(t) ++ Select.ops(t).map(_._2)
    def named(name: String): Data = {
      val found = data.filter(_.instanceName == name).distinct
      require(found.size == 1, s"expected one existing $name in ${t.instanceName}, got ${found.size}")
      found.head
    }
    def bit(name: String): Bool = BoringUtils.bore(named(name).asInstanceOf[Bool])
    out.activePrefetch := BoringUtils.bore(t.vPipeREQ.io.bopPerf.activePrefetch)
    out.cdpBufferValid := bit("cdpBufferValid")
    out.cdpPending := BoringUtils.bore(t.cdpPending.asInstanceOf[Bool])
    out.cdpRetiringScan := bit("cdpRetiringScan")
    out.cdpFull := bit("cdpFull")
    out.cdpHasContext := bit("cdpHasContext")
    out.cdpPrefetchScan := bit("cdpPrefetchScan")
    out.dealloc := BoringUtils.bore(t.tshr_dealloc)
    out.context := BoringUtils.bore(named("cdpContext").asInstanceOf[L2CDPContext])
  }
}
