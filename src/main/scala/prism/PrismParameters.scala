package xscache.prism

import chisel3._
import chisel3.util._
import freechips.rocketchip.util._

case class PrismParams(
  interval: Long = 10000000L,
  window: Int = 100000,
  sampleAtReset: Boolean = false,
  warmupInsts: Long = 1000000L,
  moduleTestGeometry: Boolean = false,
  trace: Boolean = false
) {
  require(window > 0 && interval > window)
  require(warmupInsts >= 0)
}

/** Original CPU read identity, preserved across protocol conversion and merging. */
class PrismOrigin extends Bundle {
  val pc = UInt(64.W)
  val pcValid = Bool()
  val isLoad = Bool()
  val isFetch = Bool()
}

/** Identity checked at each buffered CHI boundary. Travels beside the protocol flit. */
class PrismLinkRecord extends Bundle {
  val origin = new PrismOrigin
  val address = UInt(48.W)
  val transaction = UInt(12.W)
  val source = UInt(12.W)
}

case object PrismOriginKey extends ControlKey[PrismOrigin]("prismOrigin")
case class PrismOriginField() extends BundleField[PrismOrigin](
  PrismOriginKey, Output(new PrismOrigin), field => field := 0.U.asTypeOf(field))

class PrismDirectoryControl extends Bundle {
  val readMask = UInt(16.W)
  val allocateMask = UInt(16.W)
  val inspect = Bool()
  val inspectWay = UInt(4.W)
}

object PrismWays {
  def metadata(allocation: PrismAllocation): UInt = {
    val markov = Mux(allocation.markovWays === 8.U, "hff00".U(16.W), "h8000".U(16.W))
    val pat = MuxLookup(allocation.patWays, 0.U(16.W))(Seq(1.U -> "h0080".U, 2.U -> "h00c0".U))
    markov | pat
  }

  /** Preserve the base PLRU tree's bit layout while pruning unavailable subtrees. */
  def victim(state: UInt, eligible: UInt, ways: Int = 16): UInt = {
    require(isPow2(ways) && ways >= 2)
    if (ways == 2) {
      Mux(eligible(1) && (!eligible(0) || state(0)), 1.U(1.W), 0.U(1.W))
    } else {
      val half = ways / 2
      val lowMask = eligible(half - 1, 0)
      val highMask = eligible(ways - 1, half)
      val chooseHigh = highMask.orR && (!lowMask.orR || state(ways - 2))
      Cat(chooseHigh, Mux(chooseHigh,
        victim(state(ways - 3, half - 1), highMask, half),
        victim(state(half - 2, 0), lowMask, half)))
    }
  }
}
