package oceanus.l2.tshr

import chisel3._
import chisel3.util._
import oceanus.l2._
import oceanus.compactchi._
import oceanus.chi.bundle._
import oceanus.chi.opcode._
import utility._
import freechips.rocketchip.util._
import org.chipsalliance.cde.config.Parameters

class L2VPipeEVT(
    clientComponents: Seq[CCHIComponent],
    val sliceNum: Int
)(implicit val p: Parameters)
    extends Module
    with HasL2Params
    with CHIRNFOpcodesREQ
    with CHIRNFOpcodesRSP
    with CHIRNFOpcodesDAT {

  val io = IO(new Bundle {
    val consts = Input(new L2TSHRConsts(sliceNum))

    val UpRXEVT = Flipped(Valid(new FlitEVT))
    val UpTXRSP = Decoupled(new FlitDnRSP)
    val UpRXDAT = Flipped(Valid(new FlitUpDAT))

    val tshr_paddr = Input(UInt(paramL2.physicalAddrWidth.W))
    val tshr_dirResult = Input(new L2Directory.MetaReadResult)
    val tshr_meta = Input(new L2Directory.Meta) // live TSHR meta (commit-time base)

    // A REQ/SNP vPipe of this TSHR is writing meta.state this cycle. Peer meta
    // writes are hard-timed single-cycle pulses (downstream data arrival /
    // snoop commit); the EVT commit is upstream-tolerant, so it yields.
    val peer_meta_write_state = Input(Bool())

    val tshr_meta_write_en = Output(new L2Directory.MetaWriteMask)
    val tshr_meta_write_meta = Output(new L2Directory.Meta)

    val at_commit = Output(Bool()) // parked at sWaitCommit (for TSHR-level assertions)

    val EVT_active = Output(Bool())
    // Level: a WriteBackFull is being serviced and its upstream data beats
    // have not fully arrived yet (gates the peer REQ pipe's EvictBack
    // downstream CopyBackWrData issue). Clean Evict never asserts this.
    val EVT_data_pending = Output(Bool())
    val evtDataReadyOut = Output(Bool())

    // DRRIP release-type update (commit path): single-cycle pulse at this
    // episode's validated release commit. WayValid-entered episodes are dropped
    // here unconditionally — they train at the allocation entrance instead (or
    // not at all when the entrance update is disabled; no DirRel fallback).
    // Elaborated only when the DirRel path is enabled.
    val tshr_repl_release = if (paramL2.enableDRRIPReleaseUpdate) Some(Output(Bool())) else None

    val blockRBE = Output(new L2RBE.PathVPipeBlock)
    val free = Output(Bool())
  })

  val Seq(
    sIdle,
    sSendCompDBIDResp,
    sWaitData,
    sWaitCommit,
    sSendComp
  ) = Enum(5)

  val state = RegInit(sIdle)

  val pIsWbFull = RegInit(false.B)
  val pSrcId = Reg(UInt(8.W))
  val pTxnId = Reg(UInt(8.W))
  val pTraceTag = Reg(UInt(1.W))
  val pReqWay = Reg(UInt(4.W))
  val pWayValid = RegInit(false.B) // entrance-time flit WayValid (DirRel suppression)
  val pEntState = Reg(UInt(2.W)) // entrance-time directory state (assertion use only)
  val dataArmed = RegInit(false.B)
  val dirHit = RegInit(false.B)
  val inflightEvict = RegInit(false.B)
  val commitPending = RegInit(false.B) // WriteBackFull meta commit deferred past a peer meta.state write

  io.EVT_active := inflightEvict
  io.EVT_data_pending := pIsWbFull && (state === sSendCompDBIDResp || state === sWaitData)
  io.evtDataReadyOut := RegNext(io.UpRXDAT.valid &&
    io.UpRXDAT.bits.TxnID === io.consts.tshrId &&
    io.UpRXDAT.bits.Opcode === CCHIOpcode.CopyBackWrData.U &&
    io.UpRXDAT.bits.DataID === 1.U, false.B) // upstream DataID: packed beat index {0,1}

  io.free := state === sIdle

  io.blockRBE.EVT := !io.free
  io.blockRBE.SNP := io.EVT_active
  io.blockRBE.EVB := io.EVT_active
  io.blockRBE.REQ := io.EVT_active

  val dirResult = io.tshr_dirResult

  val opcode = io.UpRXEVT.bits.Opcode
  val isEvict = opcode === CCHIOpcode.Evict.U
  val isWbFull = opcode === CCHIOpcode.WriteBackFull.U

  val copyBackWrDataMatch =
    dataArmed &&
      io.UpRXDAT.valid &&
      io.UpRXDAT.bits.TxnID === io.consts.tshrId &&
      io.UpRXDAT.bits.Opcode === CCHIOpcode.CopyBackWrData.U
  val isBeat0 = copyBackWrDataMatch && io.UpRXDAT.bits.DataID === 0.U
  val isBeat2 = copyBackWrDataMatch && io.UpRXDAT.bits.DataID === 1.U // upstream DataID: packed beat index {0,1}
  val evtDataReady = RegNext(isBeat2, false.B)

  // Commit stall: a REQ/SNP vPipe writing meta.state this cycle takes the slot
  // (peer writes are hard-timed single-cycle pulses from downstream data
  // arrival / snoop commit); the EVT commit is upstream-tolerant and yields.
  val commitStall = io.peer_meta_write_state

  val wbCommitFire = state === sSendCompDBIDResp && io.UpTXRSP.fire
  // WriteBackFull meta commit point: the CompDBIDResp handshake — the
  // writeback's acceptance point — or the first peer-free cycle after it when a
  // peer meta.state write owned the handshake cycle.
  val wbCommitNow = pIsWbFull && (wbCommitFire || commitPending) && !commitStall

  when (state === sIdle && io.UpRXEVT.valid) {
    pIsWbFull := isWbFull
    pTxnId := io.UpRXEVT.bits.TxnID
    pSrcId := io.UpRXEVT.bits.SrcID
    pTraceTag := io.UpRXEVT.bits.TraceTag
    pReqWay := dirResult.way
    pWayValid := io.UpRXEVT.bits.WayValid
    pEntState := dirResult.state
    dirHit := dirResult.hit
    dataArmed := false.B
    commitPending := false.B
    inflightEvict := true.B
    state := Mux(
      isWbFull,
      sSendCompDBIDResp,
      Mux(dirResult.hit, sWaitCommit, sSendComp)
    )
  }

  when (wbCommitFire) {
    dataArmed := true.B
    state := sWaitData
    commitPending := commitStall
  }

  when (state === sWaitData && evtDataReady) {
    state := sWaitCommit
  }

  // Deferred commit lands on the first peer-free cycle after the handshake.
  when (commitPending && !commitStall) {
    commitPending := false.B
  }

  // Commit windows for the TSHR-level race assertion. WBFull commits at the
  // CompDBIDResp handshake (fc38d04), so its sWaitCommit park carries no
  // pending meta write: only the handshake and a deferred commit are real
  // commit windows. Clean Evict still commits in sWaitCommit and keeps the
  // full park as its window.
  io.at_commit := (state === sWaitCommit && !pIsWbFull) || commitPending || wbCommitFire

  when (state === sWaitCommit) {
    when (pIsWbFull) {
      when (!commitPending) {
        state := sIdle
        dataArmed := false.B
        inflightEvict := false.B
      }
    }.elsewhen (!commitStall) {
      state := sSendComp
    }
  }

  when (state === sSendComp && io.UpTXRSP.fire) {
    state := sIdle
    dataArmed := false.B
    inflightEvict := false.B
  }

  io.UpTXRSP.valid := state === sSendCompDBIDResp || state === sSendComp
  io.UpTXRSP.bits.TxnID := pTxnId
  io.UpTXRSP.bits.SrcID := io.consts.sliceNID
  io.UpTXRSP.bits.TgtID := pSrcId
  io.UpTXRSP.bits.DBID := io.consts.tshrId
  io.UpTXRSP.bits.Opcode := Mux(state === sSendCompDBIDResp, CCHIOpcode.CompDBIDResp.U, CCHIOpcode.Comp.U)
  io.UpTXRSP.bits.RespErr := 0.U
  io.UpTXRSP.bits.Resp := 0.U
  io.UpTXRSP.bits.CBusy := 0.U
  io.UpTXRSP.bits.WayValid := true.B
  io.UpTXRSP.bits.Way := pReqWay
  io.UpTXRSP.bits.TraceTag := pTraceTag

  // Commit against the LIVE TSHR meta: another vPipe (e.g. a stash refill, an
  // SA-free opcode that never snoops the client) may have written meta between
  // this EVB's entrance and commit. The client-drop mapping must apply to the
  // state current at commit, and the live dirty/alias/way must be preserved.
  val nextStateAfterClientDrop = WireDefault(L2Directory.MetaState.I)
  nextStateAfterClientDrop := MuxLookup(
    io.tshr_meta.state,
    L2Directory.MetaState.I
  )(Seq(
    L2Directory.MetaState.UU -> L2Directory.MetaState.US,
    L2Directory.MetaState.US -> L2Directory.MetaState.US,
    L2Directory.MetaState.S -> L2Directory.MetaState.S,
    L2Directory.MetaState.I -> L2Directory.MetaState.I
  ))

  val newMeta = Wire(new L2Directory.Meta)
  newMeta := io.tshr_meta
  newMeta.state := nextStateAfterClientDrop
  newMeta.clients(0) := false.B
  when (pIsWbFull) {
    newMeta.dirty := true.B
  }

  val metaMask = Wire(new L2Directory.MetaWriteMask)
  metaMask.state := false.B
  metaMask.dirty := false.B
  metaMask.alias := false.B
  // MainPipe.metaW_s3_c preserves source, depth and access history, even
  // when this release commits before the full directory response.
  metaMask.pfSource := false.B
  metaMask.accessed := false.B
  metaMask.prefetch := false.B
  newMeta.prefetch := false.B
  metaMask.clients.foreach(_ := false.B)
  // Commit points: WriteBackFull at the CompDBIDResp handshake (wbCommitNow);
  // clean Evict at sWaitCommit as before. A WriteBackFull directory miss still
  // drives the mask (the assertion below forbids that case).
  when ((wbCommitNow || (state === sWaitCommit && !pIsWbFull && !commitStall)) &&
    (pIsWbFull || dirHit)) {
    metaMask.state := true.B
    metaMask.prefetch := true.B
    metaMask.clients(0) := true.B
    when (pIsWbFull) {
      metaMask.dirty := true.B
    }
  }

  io.tshr_meta_write_en := metaMask
  io.tshr_meta_write_meta := newMeta

  // DRRIP release train (commit path): pulse at this episode's validated
  // release commit — metaMask.state is asserted exactly at the commit points
  // above. WayValid-entered episodes are dropped unconditionally: they train
  // at the allocation entrance instead (or not at all when the entrance
  // update is disabled; no DirRel fallback by design).
  io.tshr_repl_release.foreach(_ := metaMask.state && !pWayValid &&
    (paramL2.replacement == "drrip").B)

  assert(!(copyBackWrDataMatch && evtDataReady), "EVT: unexpected extra CopyBackWrData after evtDataReady")
  assert(!(state === sWaitData && !dataArmed), "EVT: data arrived before CompDBIDResp armed reception")
  assert(!(wbCommitNow && pEntState === L2Directory.MetaState.S),
    "EVT: WriteBackFull must not originate from shared-clean directory state")
  assert(!(wbCommitNow && newMeta.state === L2Directory.MetaState.UU && !newMeta.clients.asUInt.orR),
    "EVT: directory writeback must not leave unique-owner state without any client")
  // A WriteBackFull must always hit a tracked line in this inclusive L2: on a miss the
  // copyback data would be absorbed into a dead Data Storage entry while the meta write
  // would clobber whatever line occupies 'dirResult.way' (hardcoded to 0 on a miss).
  assert(!(wbCommitNow && !dirHit),
    "EVT: WriteBackFull missed the directory - L1 copyback data would be silently dropped (inclusion broken)")

  // Starvation tripwire: peer meta.state writes are single-cycle pulses, so the
  // commit stall must be short; an unbounded stall here is a new livelock.
  val stallCycles = RegInit(0.U(8.W))
  when (((state === sWaitCommit && !pIsWbFull) || commitPending) && commitStall) {
    stallCycles := stallCycles + 1.U
  } .otherwise {
    stallCycles := 0.U
  }
  assert(stallCycles < 64.U, "EVT vPipe @ %m commit starved by peer meta writes")
}
