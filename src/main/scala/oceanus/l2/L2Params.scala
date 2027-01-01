package oceanus.l2

import org.chipsalliance.cde.config.Field
import org.chipsalliance.cde.config.Parameters
import oceanus.chi.HasCHIParameters
import chisel3._
import chisel3.util.{log2Ceil, log2Up}
import utility.Code

/**
  * Cache geometry is per Directory/slice: `sets` x `ways` lines of `blockBytes`,
  * with `mshrSize` TSHR slots and a `physicalAddrWidth`-bit physical address.
  * `dataSRAMSplit` sets the data banking factor. `enableDataECC` enables the
  * codec selected by `dataECC`; `hasMbist` and `hasSramCtl` control DFT support.
  * Each slice owns one DRRIP engine with banked RRPV and origin SRAMs.
  * `enableDRRIPReleaseUpdate` controls EVT policy training.
  * `enableReplUpdateDirectFire` controls when the TSHR can retire a hit or
  * release hint. Neither option suppresses victim selection, tag, metadata,
  * data or lock operations.
  *
  * The hitFastPath* fields gate the hit-latency/occupancy optimizations
  * (documented in the L2 proxy-FSM optimization series). Each is independent,
  * elaboration-time only, and defaults on; disabling a fix removes its bypass
  * logic. The DirRd/ReplRd response interfaces remain split in either mode:
  *   - hitFastPathDsRespFlow: clear the DS wait on the combinational
  *     DSBufRdResp pulse instead of the registered DSReadFSM Done.
  *   - hitFastPathDsRespIssue: issue CompData on the selected DS response
  *     completion instead of waiting for the registered DS wait to clear.
  *   - hitFastPathDirRespFlow: fire the REQ vPipe on the combinational
  *     DirRdResp pulse instead of the registered DirReadFSM Done.
  *   - hitFastPathEarlyInactive: resolve the proxies' write FSMs one cycle
  *     early via an exact free-at-edge prediction of the REQ vPipe.
  *
  * enableDnRxInputPipeline registers downstream RXRSP/RXDAT at each TSHR
  * controller input. This elaboration-time option defaults on; disabling it
  * restores the direct input routing.
  *
  * enableUpRxInputPipeline registers upstream RXRSP/RXDAT together before
  * TSHR selection and response processing. It adds one cycle to upstream
  * response processing, without adding a request-entry or DirRd stage.
  * Disabling it restores direct upstream response routing.
  *
  * dnRxSnpInputMode, upRxReqInputMode and upRxEvtInputMode independently
  * select direct, one-entry piped, or two-entry non-piped SKID routing before
  * the corresponding TSHR allocator input. All default to SKID. PIPE and SKID
  * add one initial admission cycle without combinational flow-through. PIPE
  * retains the queue ready path for full-queue replacement; SKID cuts it and
  * can absorb two entries before applying backpressure.
  *
  * dnTxReqOutputMode, dnTxRspOutputMode and dnTxDatOutputMode independently
  * select DIRECT, one-entry SKID_HALF, or two-entry SKID routing after each
  * downstream TX arbiter. All default to SKID. Both SKID modes add one initial
  * downstream issue cycle without flow-through and cut external ready from the
  * arbiter and TSHR handshake consumers. SKID_HALF cannot replace a full entry
  * on dequeue and therefore introduces an output bubble after a full drain;
  * SKID supports one transfer per cycle after its initial fill.
  *
  * bypassResetGen defaults false: L2Top uses utility.ResetGen for asynchronous
  * assertion and synchronous release. The reset tree uses registered
  * asynchronous branches with bounded-fanout trunks. Enabling bypass preserves
  * the legacy synchronous reset tree and warns that reset timing might fail.
  * Payload pruning only removes reset from Directory/DataStorage data qualified
  * by resettable valid state.
  *
  * grhsimAssertionMessageFallback replaces %m in assertion messages with a
  * static OceanusL2 label. It is enabled by default and does not change assertion predicates.
  *
  * These are case-class defaults, not the release-top overrides. Top_L2Top uses
  * 8 ways, 1024 sets, 32 TSHRs by default, ECC enabled, and MBIST enabled.
  */
case class L2Params(
    physicalAddrWidth: Int = 48,
    mshrSize: Int = 64,
    ways: Int = 4,
    sets: Int = 128,
    blockBytes: Int = 64,
    dataSRAMSplit: Int = 4,
    enableDataECC: Boolean = false,
    hasMbist: Boolean = false,
    hasSramCtl: Boolean = false,
    dataECC: Option[String] = Some("secded"),
    replacement: String = "drrip",
    enableDRRIPReleaseUpdate: Boolean = true,
    enableDnRxInputPipeline: Boolean = true,
    enableUpRxInputPipeline: Boolean = true,
    dnRxSnpInputMode: String = "skid",
    upRxReqInputMode: String = "skid",
    upRxEvtInputMode: String = "skid",
    dnTxReqOutputMode: String = "skid",
    dnTxRspOutputMode: String = "skid",
    dnTxDatOutputMode: String = "skid",
    bypassResetGen: Boolean = false,
    resetInputPipelineStages: Int = 1,
    resetTreeTshrGroupSize: Int = 1,
    resetTreeTrunkCount: Int = 16,
    enableResetPayloadPruning: Boolean = true,
    hitFastPathDsRespFlow: Boolean = true,
    hitFastPathDirRespFlow: Boolean = true,
    hitFastPathEarlyInactive: Boolean = true,
    hitFastPathDsRespIssue: Boolean = true,
    // Both modes arbitrate hit and release hints. By default, a hint waits
    // for a free tracker. Releases also wait for the policy SRAM write.
    // When enabled, the TSHR retires either hint on the selected handshake.
    // The engine drops the hint if its tracker is busy or reserved for a
    // victim request; otherwise it completes the update in the background.
    enableReplUpdateDirectFire: Boolean = false,
    // Admit a fresh, unmerged REQ at allocation when the Directory slot is idle. Enabled by default.
    enableEarlyDirRead: Boolean = true,
    // Admit local S4 hits early, including ReadOnce without an L1 hint.
    enableEarlyDSRead: Boolean = true,
    // Hold a whole CompData line across both arbitration levels.
    enablePairedUpTXDAT: Boolean = true,
    // Precise hints require paired UpTXDAT and continuously ready return ports.
    // Disable hints if any upstream data sink can apply backpressure.
    enableL1Hint: Boolean = true,
    // Probe the Directory for an incoming REQ that becomes the next SKID head.
    enableSpeculativeDirRead: Boolean = true,
    grhsimAssertionMessageFallback: Boolean = true,
    // Split by set, never by owner ID. The single-bank option keeps the original slice.
    enableDualBank: Boolean = true,
    // Optional comparison point: serialize only the two victim issue ports.
    serializeVictimIssue: Boolean = false,
) {
    require(!enableSpeculativeDirRead || (upRxReqInputMode == "skid" && enableEarlyDirRead),
      "Speculative Directory reads require a REQ SKID and early Directory admission")
    require(!enableL1Hint || enablePairedUpTXDAT, "Precise hints require paired UpTXDAT")
    require(resetInputPipelineStages >= 0, "Reset input pipeline depth must be non-negative")
    require(resetTreeTshrGroupSize > 0, "Reset-tree TSHR group size must be positive")
    require(resetTreeTrunkCount >= 0, "Reset-tree trunk count must be non-negative")
    Seq(dnRxSnpInputMode, upRxReqInputMode, upRxEvtInputMode).foreach(mode =>
      require(Seq("direct", "pipe", "skid").contains(mode),
        s"Entry input mode must be direct, pipe, or skid: $mode"))
    Seq(dnTxReqOutputMode, dnTxRspOutputMode, dnTxDatOutputMode).foreach(mode =>
      require(Seq("direct", "skid_half", "skid").contains(mode),
        s"Downstream TX output mode must be direct, skid_half, or skid: $mode"))
    require(replacement == "drrip", s"Oceanus L2 supports only drrip, got $replacement")
}

// All three arrays retain the low row bits. XOR the highest set bit with
// row bit 3 so a short sequential stream can use both ports in each slice.
object L2ArrayBank {
  def index(set: UInt, bits: Int): Bool =
    if (bits > 4) set(bits - 1) ^ set(3) else set(bits - 1)
}

case object L2ParamsKey extends Field[L2Params](L2Params())
case object L2SliceDirStateProbeEnableKey extends Field[Boolean](false)

trait HasL2Params extends HasCHIParameters {

    implicit val p: Parameters

    val paramL2 = p(L2ParamsKey)

    def mshrIndexWidth = log2Up(paramL2.mshrSize) + 1
    def nMSHR = paramL2.mshrSize
    def offsetBits = log2Ceil(paramL2.blockBytes)
    def setBits = log2Ceil(paramL2.sets)
    def wayBits = log2Ceil(paramL2.ways)
    def tagWidth = paramL2.physicalAddrWidth - offsetBits - setBits
    def blocks = paramL2.sets * paramL2.ways
    def arrayBanks = if (paramL2.enableDualBank) 2 else 1
    def arrayRowBits = setBits - log2Ceil(arrayBanks)
    def arrayRow(set: UInt): UInt = set(arrayRowBits - 1, 0)
    def arrayBank(set: UInt): UInt =
      if (paramL2.enableDualBank) L2ArrayBank.index(set, setBits) else 0.U
    def blockBits = paramCHI.dataWidth * 2
    def beatBytes = paramCHI.dataWidth / 8
    def dataBankSplit = paramL2.dataSRAMSplit
    def dataBankBits = blockBits / dataBankSplit
    def encBankBits = cacheParams.dataCode.width(dataBankBits)
    def encDataPadBits = 0
    def cacheParams = paramL2
    def enableDataECC = paramL2.enableDataECC
    def l2AssertionMessage(message: String): String =
      if (paramL2.grhsimAssertionMessageFallback) message.replace("%m", "OceanusL2") else message

    require(paramCHI.dataWidth == 256, "L2 requires CHI data width to be 256 bits")
}

object L2Params {
    implicit final class L2ParamsOps(private val p: L2Params) extends AnyVal {
        def dataCode: Code = Code.fromString(p.dataECC)
    }
}
