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
    val tshr_meta = Input(new L2Directory.Meta) // live commit-time view, including pending-fill metadata
    val prefill_meta_valid = Input(Bool())
    val dir_read_done = Input(Bool())

    // A REQ/SNP vPipe of this TSHR is writing meta.state this cycle. Peer meta
    // writes are hard-timed single-cycle pulses (downstream data arrival /
    // snoop commit); the EVT commit is upstream-tolerant, so it yields.
    val peer_meta_write_state = Input(Bool())

    val tshr_meta_write_en = Output(new L2Directory.MetaWriteMask)
    // These write intents qualify REQ replacement lock release only.
    // The separate release port below supplies the way for policy updates.
    val repl_lock_meta_write_fixed = Output(Bool())
    val repl_lock_meta_write_on_grant = Output(Bool())
    val tshr_meta_write_meta = Output(new L2Directory.Meta)

    val EVT_active = Output(Bool())
    // Level: a WriteBackFull is being serviced and its upstream data beats
    // have not fully arrived yet (gates the peer REQ pipe's EvictBack
    // downstream CopyBackWrData issue). Clean Evict never asserts this.
    val EVT_data_pending = Output(Bool())
    val EVT_data_pending_flow = Output(Bool())
    val evtDataReadyOut = Output(Bool())

    // The release way and the functional metadata mask share one acceptance edge.
    val release = Valid(UInt(wayBits.W))

    val blockRBE = Output(new L2RBE.PathVPipeBlock)
    val free = Output(Bool())
  })

  val Seq(
    sIdle,
    sValidateWay,
    sSendCompDBIDResp,
    sWaitData,
    sWaitCommit,
    sSendComp
  ) = Enum(6)

  val state = RegInit(sIdle)

  val pIsWbFull = RegInit(false.B)
  val pSrcId = Reg(UInt(8.W))
  val pTxnId = Reg(UInt(8.W))
  val pTraceTag = Reg(UInt(1.W))
  val pWay = Reg(UInt(wayBits.W))
  val pEntState = Reg(UInt(2.W)) // entrance-time directory state (assertion use only)
  val dataArmed = RegInit(false.B)
  val seenData0 = RegInit(false.B)
  val seenData2 = RegInit(false.B)
  val dirHit = RegInit(false.B)
  val inflightEvict = RegInit(false.B)
  val commitPending = RegInit(false.B) // WriteBackFull meta commit deferred past a peer meta.state write

  io.EVT_active := inflightEvict
  io.EVT_data_pending := pIsWbFull && (state === sValidateWay || state === sSendCompDBIDResp || state === sWaitData)

  io.free := state === sIdle

  io.blockRBE.EVT := !io.free
  io.blockRBE.SNP := io.EVT_active
  io.blockRBE.EVB := io.EVT_active
  io.blockRBE.REQ := io.EVT_active

  val dirResult = io.tshr_dirResult

  val opcode = io.UpRXEVT.bits.Opcode
  val isEvict = opcode === CCHIOpcode.Evict.U
  val isWbFull = opcode === CCHIOpcode.WriteBackFull.U
  val evtAccept = state === sIdle && io.UpRXEVT.valid
  io.EVT_data_pending_flow := io.EVT_data_pending || (evtAccept && isWbFull)
  val evtReleaseWay = Mux(io.UpRXEVT.bits.WayValid,
    io.UpRXEVT.bits.Way(wayBits - 1, 0), dirResult.way)
  val evtRelease = evtAccept && (isEvict || isWbFull) &&
    (io.UpRXEVT.bits.WayValid || dirResult.hit) && !io.prefill_meta_valid
  io.release.valid := evtRelease
  io.release.bits := evtReleaseWay
  val cleanWayOnly = isEvict && io.UpRXEVT.bits.WayValid && !io.dir_read_done
  val acceptHit = dirResult.hit || cleanWayOnly
  when (evtRelease && io.UpRXEVT.bits.WayValid) {
    assert(io.UpRXEVT.bits.Way < paramL2.ways.U, "EVT: flit way outside slice")
    when (io.dir_read_done && dirResult.hit) {
      assert(dirResult.way === evtReleaseWay, "EVT: flit and Directory ways disagree")
    }
  }

  val copyBackWrDataMatch =
    dataArmed &&
      io.UpRXDAT.valid &&
      io.UpRXDAT.bits.TxnID === io.consts.tshrId &&
      io.UpRXDAT.bits.Opcode === CCHIOpcode.CopyBackWrData.U
  val isBeat0 = copyBackWrDataMatch && io.UpRXDAT.bits.DataID === 0.U
  val isBeat2 = copyBackWrDataMatch && io.UpRXDAT.bits.DataID === 1.U // upstream DataID: packed beat index {0,1}
  val evtDataReady = RegNext((isBeat0 && seenData2) || (isBeat2 && seenData0), false.B)
  io.evtDataReadyOut := evtDataReady

  when (isBeat0) {
    seenData0 := true.B
  }
  when (isBeat2) {
    seenData2 := true.B
  }

  // Commit stall: a REQ/SNP vPipe writing meta.state this cycle takes the slot
  // (peer writes are hard-timed single-cycle pulses from downstream data
  // arrival / snoop commit); the EVT commit is upstream-tolerant and yields.
  val commitStall = io.peer_meta_write_state

  val wbCommitFire = state === sSendCompDBIDResp && io.UpTXRSP.fire
  // WriteBackFull meta commit point: the CompDBIDResp handshake — the
  // writeback's acceptance point — or the first peer-free cycle after it when a
  // peer meta.state write owned the handshake cycle.
  val wbCommitNow = pIsWbFull && (wbCommitFire || commitPending) && !commitStall

  when (evtAccept) {
    pIsWbFull := isWbFull
    pTxnId := io.UpRXEVT.bits.TxnID
    pSrcId := io.UpRXEVT.bits.SrcID
    pTraceTag := io.UpRXEVT.bits.TraceTag
    pEntState := dirResult.state
    pWay := evtReleaseWay
    dirHit := acceptHit
    dataArmed := false.B
    seenData0 := false.B
    seenData2 := false.B
    commitPending := false.B
    inflightEvict := true.B
    state := Mux(
      isWbFull,
      Mux(io.dir_read_done, sSendCompDBIDResp, sValidateWay),
      Mux(acceptHit, sWaitCommit, sSendComp)
    )
  }

  // A flit way suffices for the hint, not for the inclusive copyback checks.
  // Wait for this lifetime's metadata before granting the upstream DBID.
  // TODO: This leaves the WayValid WriteBackFull bypass incomplete. Future work
  // should remove its Directory-read dependency and this validation wait.
  when (state === sValidateWay && io.dir_read_done) {
    assert(dirResult.way === pWay, "EVT: WriteBackFull validation way mismatch")
    dirHit := dirResult.hit
    pEntState := dirResult.state
    state := sSendCompDBIDResp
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
  io.UpTXRSP.bits.WayValid := false.B
  io.UpTXRSP.bits.Way := 0.U
  io.UpTXRSP.bits.TraceTag := pTraceTag

  // Client-drop commit preserves the coherence state, including UU with no
  // remaining clients. Other live fields retain their values from tshr_meta.
  val newMeta = Wire(new L2Directory.Meta)
  newMeta := io.tshr_meta
  newMeta.clients(0) := false.B
  when (pIsWbFull) {
    newMeta.dirty := true.B
  }

  val metaMask = Wire(new L2Directory.MetaWriteMask)
  metaMask.state := false.B
  metaMask.dirty := false.B
  metaMask.alias := false.B
  // Release can bypass the full Directory read. Only clear the training
  // mark, leaving source/depth and accessed untouched even on WayValid.
  metaMask.pfMarked := evtRelease
  newMeta.pfMarked := false.B
  metaMask.accessed := false.B
  metaMask.pfSource := false.B
  metaMask.clients.foreach(_ := false.B)
  metaMask.prefetch := evtRelease
  newMeta.prefetch := false.B
  // Commit points: WriteBackFull at the CompDBIDResp handshake (wbCommitNow);
  // clean Evict at sWaitCommit as before. A WriteBackFull directory miss still
  // drives the mask (the assertion below forbids that case).
  when ((wbCommitNow || (state === sWaitCommit && !pIsWbFull && !commitStall)) &&
    (pIsWbFull || dirHit)) {
    // During prefill the client commit can occur without a DRRIP release.
    metaMask.pfMarked := true.B
    metaMask.clients(0) := true.B
    when (pIsWbFull) {
      metaMask.dirty := true.B
    }
  }

  // Prefetch clearing, deferred WriteBackFull commit and clean Evict client
  // removal do not depend on the current UpTXRSP grant. A peer that stalls
  // the EVT commit already writes metadata, so it also blocks lock release.
  // Include future EVT metadata writes here if they do not need a grant.
  io.repl_lock_meta_write_fixed := evtRelease || (pIsWbFull && commitPending) ||
    (!pIsWbFull && state === sWaitCommit && dirHit)

  // WriteBackFull sets dirty and clears the client bit on the CompDBIDResp
  // handshake unless a peer defers the commit. L2TSHR checks EVT selection
  // and the Directory proxy checks UpTXRSP readiness before blocking release.
  // Include future EVT metadata writes triggered by this handshake here.
  io.repl_lock_meta_write_on_grant := pIsWbFull && state === sSendCompDBIDResp

  assert(metaMask.asUInt.orR === (evtRelease || (!commitStall &&
    (io.repl_lock_meta_write_fixed || (io.repl_lock_meta_write_on_grant && io.UpTXRSP.ready)))))
  io.tshr_meta_write_en := metaMask
  io.tshr_meta_write_meta := newMeta

  assert(!(isBeat0 && seenData0), "EVT: duplicated CopyBackWrData DataID 0")
  assert(!(isBeat2 && seenData2), "EVT: duplicated CopyBackWrData DataID 2")
  assert(!(state === sWaitData && !dataArmed), "EVT: data arrived before CompDBIDResp armed reception")
  assert(!(wbCommitNow && pEntState === L2Directory.MetaState.S),
    "EVT: WriteBackFull must not originate from shared-clean directory state")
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
