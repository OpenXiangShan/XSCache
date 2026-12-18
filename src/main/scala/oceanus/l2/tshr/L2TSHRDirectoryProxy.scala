package oceanus.l2.tshr

import chisel3._
import chisel3.util._
import utility._
import oceanus.chi.bundle._
import oceanus.compactchi._
import oceanus.compactchi.CCHIOpcode._
import oceanus.l2._
import oceanus.l2.L2Directory._
import oceanus.l2.L2DataStorage._
import oceanus.l2.tshr._
import org.chipsalliance.cde.config.Parameters


class L2TSHRDirectoryProxy(val id: Int)(implicit val p: Parameters) extends Module with HasL2Params {

  class DirReadFSM extends Bundle {
    val PreArb = Bool()     // sending Read Request to Directory, waiting for Arbiter completion
    val PostArb = Bool()    // Read Request has been accepted by Directory
    val Done = Bool()       // Read Response has been received from Directory
    def NotYet = !PreArb && !PostArb && !Done
  }

  object DirReadFSM {
    def init = {
      val initState = Wire(new DirReadFSM)
      initState.elements.foreach(_._2 := false.B)
      initState
    }
  }

  class DirWriteFSM extends Bundle {
    val PreArb = Bool()     // sending Write Request to Directory, waiting for Arbiter completion
    val Done = Bool()       // Write Request has been accepted by Directory and observable to later requests
    def NotYet =            // haven't sent Write Request to Directory
      !PreArb && !Done
  }

  object DirWriteFSM {
    def init = {
      val initState = Wire(new DirWriteFSM)
      initState.elements.foreach(_._2 := false.B)
      initState
    }
  }

  val io = IO(new Bundle {

    val tshrId = Input(UInt(mshrIndexWidth.W))

    val toDir = Output(new L2Directory.PathToDirectory)
    val fromDir = Input(new L2Directory.PathFromDirectory)

    val tshr_valid = Input(Bool())
    val tshr_paddr = Input(UInt(paramL2.physicalAddrWidth.W))

    val tshr_alloc = Input(Bool())
    val tshr_reuse = Input(Bool())
    val tshr_inactive = Input(Bool())
    val tshr_inactivate = Input(Bool())
    val tshr_dealloc = Input(Bool())

    val read_arbed = Input(Bool())
    val read_en = Input(Bool())
    val meta = Input(new L2Directory.Meta)
    val meta_way = Input(UInt(wayBits.W))

    val meta_modify = Input(Bool())
    val release_meta_fixed = Input(Bool())
    val release_meta_on_ready = Input(Bool())
    val response_ready = Input(Bool())
    val meta_modified = Input(new L2Directory.MetaWriteMask)
    val tag_modify = Input(Bool())
    val tag_modified = Input(Bool())

    val rd_idle = Output(Bool())
    val rd_accept = Output(Bool())
    val rd_done = Output(Bool())
    val rd_done_flow = Output(Bool())

    val repl_lock_candidate = Input(Bool())
    val repl_lock_req = Input(Bool())
    val repl_lock_way = Input(UInt(wayBits.W))
    val repl_lock_s4_oh = Input(UInt(paramL2.ways.W))
    val repl_lock_held_oh = Input(UInt(paramL2.ways.W))
    val repl_lock_conflict = Output(Bool())
    val repl_lock_release = Input(Bool())

    val wb_locked = Input(Bool())
    val snoop_active = Input(Bool())
    val wb_cancel = Input(Bool())
    val wb_aux = Input(Bool())
    val wb_accept = Output(Bool())
    val wb_done = Output(Bool())
  })

  // Whether the meta was aggressively immediately trying to be written back on every modification.
  val configAggressiveWrite = false

  val fromDir_en = io.fromDir.TSHRID === io.tshrId

  val fromDir_DirRdArbComp = fromDir_en && io.fromDir.DirRdArbComp
  val fromDir_DirRdResp = fromDir_en && io.fromDir.DirRdResp
  val fromDir_DirWbArbComp = fromDir_en && io.fromDir.DirWbArbComp

  // DIRWRITE-ALLOC-Q: delay only the DirWrite scheduling view of inactivity.
  // This register is not used by allocation, RBE entry, or vPipe processing;
  // it can postpone, but never accelerate, Done and its consumers.
  val dir_write_alloc_q = RegNext(io.tshr_inactivate || io.tshr_inactive, false.B)
  val tshr_inactive = dir_write_alloc_q

  // Directory read states
  val state_dirRead = RegInit(new DirReadFSM, DirReadFSM.init)
  val state_dirRead_next = WireInit(state_dirRead)

  state_dirRead := state_dirRead_next

  when (state_dirRead.NotYet && io.read_en) {
    state_dirRead_next.PreArb := !io.read_arbed
    state_dirRead_next.PostArb := io.read_arbed
  }
  when (fromDir_DirRdArbComp) {
    state_dirRead_next.PreArb := false.B
    state_dirRead_next.PostArb := true.B
  }
  when (fromDir_DirRdResp) {
    state_dirRead_next.PostArb := false.B
    state_dirRead_next.Done := true.B
  }
  when (io.tshr_dealloc) {
    state_dirRead_next := DirReadFSM.init
  }

  io.rd_idle := state_dirRead.NotYet
  io.rd_accept := io.toDir.DirRd && fromDir_DirRdArbComp
  io.rd_done := state_dirRead.Done
  io.rd_done_flow := state_dirRead.Done || fromDir_DirRdResp

  assert(!(fromDir_DirRdArbComp && !state_dirRead.PreArb), "receiving DirRdArbComp on unexpected state (expecting PreArb)")
  assert(!(fromDir_DirRdResp && !state_dirRead.PostArb), "receiving DirRdResp on unexpected state (expecting PostArb)")
  assert(PopCount(state_dirRead.asUInt) <= 1.U, "multiple active states in DirReadFSM")

  FSMPerfHistogram(s"L2TSHR_${id}_DirReadFSM_PreArb", state_dirRead.PreArb, state_dirRead_next.PreArb)
  FSMPerfHistogram(s"L2TSHR_${id}_DirReadFSM_PostArb", state_dirRead.PostArb, state_dirRead_next.PostArb)
  FSMPerfHistogram(s"L2TSHR_${id}_DirReadFSM_Done", state_dirRead.Done, state_dirRead_next.Done)
  FSMPerfHistogram(s"L2TSHR_${id}_DirReadFSM_NotYet", state_dirRead.NotYet, state_dirRead_next.NotYet)

  FSMTransPerfHistogram(s"L2TSHR_${id}_DirReadFSM_Done_to_NotYet", state_dirRead.Done, state_dirRead_next.NotYet)

  // Directory write states
  val state_dirWrite = RegInit(new DirWriteFSM, DirWriteFSM.init)
  val state_dirWrite_next = WireInit(state_dirWrite)

  state_dirWrite := state_dirWrite_next

  val wb_trigger = (io.meta_modify || io.meta_modified.any || io.tag_modify || io.tag_modified || io.wb_aux) && !io.wb_cancel
  val wb_trigger_now = (io.meta_modify || io.tag_modify || io.wb_aux) && !io.wb_cancel
  // DIRWB-ACCEPT-REARM-SETTLE: only the lock release waits for a quiet write.
  val releaseWriteSettling = io.repl_lock_release &&
    (io.meta_modify || io.tag_modify || io.snoop_active)

  if (configAggressiveWrite) {

    when (state_dirWrite.NotYet) {

      /*
      1.
      */
      when (io.wb_cancel) {
        // 1. [] -> DirWrite_Done
        state_dirWrite_next.Done := true.B
      }.elsewhen (wb_trigger) {
        // 2. [] -> DirWrite_PreArb
        state_dirWrite_next.PreArb := true.B
      }.elsewhen (io.tshr_valid && tshr_inactive) {
        // 3. [] -> DirWrite_Done
        state_dirWrite_next.Done := true.B
      }
    }

    when (state_dirWrite.PreArb) {

      /*
      1. 
      */
      when (fromDir_DirWbArbComp) {
        when (wb_trigger_now || releaseWriteSettling) {
          // Keep PreArb for a new write or a deferred lock release.
        }.otherwise {
          // 2. DirWrite_PreArb -> DirWrite_Done
          state_dirWrite_next.PreArb := false.B
          state_dirWrite_next.Done := true.B
        }
      }.elsewhen (io.wb_cancel) {
        // 3. DirWrite_PreArb -> DirWrite_Done
        state_dirWrite_next.PreArb := false.B
        state_dirWrite_next.Done := true.B
      }
    }

    when (state_dirWrite.Done) {

      /*
      1. 
      */
      when (wb_trigger) {
        // 1. DirWrite_Done -> DirWrite_PreArb
        state_dirWrite_next.Done := false.B
        state_dirWrite_next.PreArb := true.B
      }
    }
  } else {

    when (state_dirWrite.NotYet) {

      /* 
      1.  
      */
      when (io.wb_cancel) {
        // 1. [] -> DirWrite_Done
        state_dirWrite_next.Done := true.B
      }.elsewhen (io.tshr_valid && (tshr_inactive || io.wb_aux)) {
        when (wb_trigger) {
        // 2. [] -> DirWrite_PreArb
        state_dirWrite_next.PreArb := true.B
        }.otherwise {
          // 3. [] -> DirWrite_Done
          state_dirWrite_next.Done := true.B
        }
      }
    }

    when (state_dirWrite.PreArb) {

      /*
      1.
      */
      when (fromDir_DirWbArbComp) {
        when (wb_trigger_now || releaseWriteSettling) {
          // Keep PreArb for a new write or a deferred lock release.
        }.otherwise {
          // 2. DirWrite_PreArb -> DirWrite_Done
          state_dirWrite_next.PreArb := false.B
          state_dirWrite_next.Done := true.B
        }
      }.elsewhen (io.wb_cancel) {
        // 3. DirWrite_PreArb -> DirWrite_Done
        state_dirWrite_next.PreArb := false.B
        state_dirWrite_next.Done := true.B
      }
    }

    when (state_dirWrite.Done) {

      /*
      1.
      */
      when (wb_trigger) {
        when (io.wb_aux) {
          // 1. DirWrite_Done -> DirWrite_PreArb
          state_dirWrite_next.Done := false.B
          state_dirWrite_next.PreArb := true.B
        }.otherwise {
          // 2. DirWrite_Done -> []
          state_dirWrite_next.Done := false.B
        }
      }
    }
  }

  when (io.tshr_dealloc) {
    state_dirWrite := DirWriteFSM.init
  }

  io.wb_accept := io.toDir.DirWb && fromDir_DirWbArbComp
  io.wb_done := state_dirWrite.Done

  assert(!(fromDir_DirWbArbComp && !state_dirWrite.PreArb), "receiving DirWbArbComp on unexpected state (expecting PreArb)")
  assert(PopCount(state_dirWrite.asUInt) <= 1.U, "multiple active states in DirWriteFSM")

  // interactions with Directory
  io.toDir.TSHRID := io.tshrId
  io.toDir.PADDR := io.tshr_paddr
  // The REQ vPipe registers a hit decision after consuming the Directory
  // result. Its allocation already owns the physical address on that edge.
  val hitSet = io.tshr_paddr(offsetBits + setBits - 1, offsetBits)
  io.toDir.REPL_LOCK_SET_EARLY := hitSet
  val previousHitSet = RegNext(hitSet)
  when (io.repl_lock_candidate) {
    assert(previousHitSet === hitSet, "Address changed across the deferred hit decision")
  }
  io.toDir.WAY := io.meta_way
  io.toDir.META := io.meta
  io.toDir.META_WEN := io.meta_modified
  io.toDir.TAG_WEN := io.tag_modified
  io.toDir.ReplLock := io.repl_lock_req
  io.toDir.ReplLockCandidate := io.repl_lock_candidate
  io.toDir.REPL_LOCK_WAY := io.repl_lock_way
  io.toDir.REPL_LOCK_HELD_OH := io.repl_lock_held_oh
  io.toDir.REPL_LOCK_S4_OH := io.repl_lock_s4_oh
  // Keep the way reserved until fixed metadata, tag, and snoop activity are
  // quiet. A response-qualified metadata change is checked only when the
  // upstream response channel is ready to grant it.
  val releaseIfBlocked = io.repl_lock_release && !io.release_meta_fixed && !io.tag_modify && !io.snoop_active
  val releaseIfReady = releaseIfBlocked && !io.release_meta_on_ready
  io.toDir.REPL_LOCK_RELEASE := Mux(io.response_ready, releaseIfReady, releaseIfBlocked)
  assert(io.toDir.REPL_LOCK_RELEASE === (io.repl_lock_release && !releaseWriteSettling),
    "Release must exactly match the settled tag and metadata decision")
  io.repl_lock_conflict := fromDir_en && io.fromDir.ReplLockConflict
  io.toDir.DirWb := state_dirWrite.PreArb && !io.wb_locked
  // A WayValid Evict can leave a partial write pending before the first
  // read. If a peer reuses this TSHR, hold PreArb until that write grants.
  io.toDir.DirRd := state_dirRead.PreArb && !io.toDir.DirWb

  when (io.toDir.REPL_LOCK_RELEASE && io.toDir.DirWb) {
    assert(!(io.meta_modify || io.tag_modify || io.snoop_active),
      "ReplLock release before local tag/meta/snoop settled")
    assert(io.toDir.WAY === io.toDir.REPL_LOCK_WAY, "ReplLock release way mismatch")
  }

  assert(!(io.repl_lock_release && io.wb_cancel),
    "ReplLock release cannot be canceled")

  assert(PopCount(Seq(io.toDir.DirRd, io.toDir.DirWb)) <= 1.U,
    "DirRd and DirWb operations to Directory overlapped")

  FSMPerfHistogram(s"L2TSHR_${id}_DirWriteFSM_PreArb", state_dirWrite.PreArb, state_dirWrite_next.PreArb)
  FSMPerfHistogram(s"L2TSHR_${id}_DirWriteFSM_Done", state_dirWrite.Done, state_dirWrite_next.Done)
  FSMPerfHistogram(s"L2TSHR_${id}_DirWriteFSM_NotYet", state_dirWrite.NotYet, state_dirWrite_next.NotYet)
}
