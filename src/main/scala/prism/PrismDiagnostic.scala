package xscache.prism

import chisel3._
import org.chipsalliance.cde.config.Field

case class PrismReplayChange(window: BigInt, oldMarkov: Int, oldPat: Int, markov: Int, pat: Int)

/** Explicit elaboration-only settings for the independent quota/issue diagnostic. */
case class PrismDiagnostic(
  replay: Boolean = false,
  suppress: Boolean = false,
  changes: Vector[PrismReplayChange] = Vector.empty,
  sourceWindows: BigInt = 0,
  scriptSha256: String = ""
) {
  require(!suppress || replay)
  require(replay || changes.isEmpty)
  require(sourceWindows >= 0 && sourceWindows < (BigInt(1) << 64))
  private var previousWindow = BigInt(0)
  private var previousAllocation = (8, 0)
  changes.foreach { change =>
    require(change.window > previousWindow && change.window <= sourceWindows)
    require((change.oldMarkov, change.oldPat) == previousAllocation)
    require(Set(1, 8).contains(change.markov) && change.pat >= 0 && change.pat <= 2)
    require((change.markov, change.pat) != previousAllocation)
    previousWindow = change.window
    previousAllocation = (change.markov, change.pat)
  }
}

case object PrismDiagnosticKey extends Field[Option[PrismDiagnostic]](None)

/** A common L2 clock and retirement reference, also observed by the LLC banks. */
class PrismDiagnosticReference extends Bundle {
  val valid = Bool()
  val cycle = UInt(64.W)
  val retired = UInt(64.W)
  val retire = UInt(64.W)
}

class PrismSamplingReference extends Bundle {
  val reference = new PrismDiagnosticReference
  val sequence = UInt(64.W)
}
