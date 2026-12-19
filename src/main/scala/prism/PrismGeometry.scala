package xscache.prism

import chisel3.util.isPow2
import xscache.coupledL2.L2Param
import xscache.openLLC.OpenLLCParam

object PrismGeometry {
  def l2(cache: L2Param, banks: Int, addressBits: Int, beatBytes: Int): Unit = {
    cache.prism.foreach { config =>
      require(banks == 4, "PRISM requires four L2 banks")
      require(addressBits == 48, "PRISM requires 48-bit physical addresses")
      require(cache.blockBytes == 64 && beatBytes == 32, "PRISM requires 64-byte lines and 32-byte beats")
      require(!cache.enableCHIAsyncBridge.getOrElse(false), "PRISM requires a synchronous CHI connection")
      if (config.moduleTestGeometry) {
        require(isPow2(cache.sets) && cache.sets <= 1024 && isPow2(cache.ways) && cache.ways <= 8)
        println(s"PRISM isolated L2 test geometry sets=${cache.sets} ways=${cache.ways}")
      } else {
        require(cache.sets == 1024 && cache.ways == 8, "PRISM production L2 requires 1024 sets and eight ways per bank")
        require(cache.reqKey.contains(PrismOriginKey), "PRISM requires the independent original-PC sideband")
        require(cache.clientCaches.forall(_.pcBitOpt.isEmpty), "PRISM uses its independent 64-bit original-PC sideband")
      }
    }
  }

  def llc(cache: OpenLLCParam): Unit = {
    val config = cache.prism.getOrElse(throw new IllegalArgumentException("PRISM metadata requires explicit parameters"))
    require(cache.banks == 4 && cache.ways == 16, "PRISM requires four LLC banks with sixteen ways each")
    require(cache.fullAddressBits == 48, "PRISM requires 48-bit physical addresses")
    require(cache.blockBytes == 64 && cache.beatBytes == 32, "PRISM requires 64-byte lines and 32-byte beats")
    if (config.moduleTestGeometry) {
      require(isPow2(cache.sets) && cache.sets <= 8192)
      println(s"PRISM isolated LLC test geometry sets=${cache.sets} ways=${cache.ways}")
    } else {
      require(cache.sets == 8192, "PRISM production LLC requires 8192 sets per bank")
    }
  }
}
