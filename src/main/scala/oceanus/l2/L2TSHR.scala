package oceanus.l2

// Intent (1c-2): snapshot each eligible REQ scan context before old Meta clears;
// emit once with full data, forwarding the arriving second half immediately.

import chisel3._
import chisel3.util._
import utility._
import oceanus.chi.bundle._
import oceanus.compactchi._
import oceanus.compactchi.CCHIOpcode._
import oceanus.l2._
import oceanus.l2.L2Common._
import oceanus.l2.L2Directory._
import oceanus.l2.L2DataStorage._
import oceanus.l2.tshr._
import org.chipsalliance.cde.config.Parameters
import freechips.rocketchip.util.RotateVector.left
import freechips.rocketchip.util.SeqToAugmentedSeq
import oceanus.l2.tshr.L2TSHRDirectoryProxy
import xscache.oceanus.compactchi.HasCCHIParameters


/* Per-instance identities routed as ports instead of constructor constants,
   so that all TSHR/slice instances elaborate to identical modules and
   firtool can deduplicate them into a single definition. */
class L2SliceConsts(val sliceNum: Int)(implicit val p: Parameters) extends Bundle with HasL2Params {
  val sliceIdx = UInt(log2Ceil(math.max(sliceNum, 2)).W)
  val sliceNID = UInt(8.W) // CCHI flit SrcID width, see oceanus.compactchi Flit bundles
  val nodeId = UInt(paramCHI.nodeIdWidth.W)
  val clientNID = UInt(8.W) // NID of the (single) coherent upstream client, see L2ClientTable
  val pfSrcID = UInt(p(xscache.oceanus.compactchi.CCHIParametersKey).UpstreamNodeID_Width.W)
}

class L2TSHRConsts(sliceNum: Int)(implicit p: Parameters) extends L2SliceConsts(sliceNum) {
  val tshrId = UInt(mshrIndexWidth.W)
}

class L2TSHR(val sliceNum: Int, val tshrId: Int, val pfTrainEnable: Boolean = false)(implicit val p: Parameters) extends Module
    with HasL2Params
    with HasCCHIParameters {

  val io = IO(new Bundle {

    val consts = Input(new L2TSHRConsts(sliceNum))
    val req_reset = Input(Reset())
    val snp_reset = Input(Reset())
    val evt_reset = Input(Reset())

    val replacement = new L2ReplacementPort(L2DRRIPRSQConfig.fromL2(paramL2, paramCCHI.TagAlias_Width))
    val toDir = Output(new L2Directory.PathToDirectory)
    val fromDir = Input(new L2Directory.PathFromDirectory)
    val earlyDirReadAccepted = Option.when(paramL2.enableEarlyDirRead)(Input(Bool()))

    val toDS = Output(new L2DataStorage.PathTSHRToDataStorage)
    val fromDS = Input(new L2DataStorage.PathDataStorageToTSHR)
    val earlyDSReadEligible = Option.when(paramL2.enableEarlyDSRead)(Output(Bool()))
    val earlyDSReadNeedsUnique = Option.when(paramL2.enableEarlyDSRead)(Output(Bool()))
    val earlyDSReadReady = Option.when(paramL2.enableEarlyDSRead)(Input(Bool()))

    val toAlloc = Output(new L2TSHRAlloc.PathFromTSHR)
    val fromAlloc = Input(new L2TSHRAlloc.PathToTSHR)

    val UpRXEVT = Input(new FlitEVT)                    // L1 EVT
    val DnRXSNP = Input(new CHIBundleSNP)               // HN SNP
    val UpRXEVB = Input(new L2VPipeREQ.FlitEVB)         // L2 EVB
    val UpRXREQTrain = if (pfTrainEnable) Some(Input(new L2PrefetchTrainContext)) else None
    val UpRXREQ = Input(new FlitREQ)                    // L1/L2 REQ

    val DnTXREQ = Decoupled(new CHIBundleREQ)           // HN REQ

    val UpTXSNP = Decoupled(new FlitSNP)                // SNP to L1

    val UpTXEVB = Decoupled(new L2VPipeREQ.FlitEVB)   // EVB from L2 to L2
    val evb_retry = Input(Bool())

    val UpRXRSP = Flipped(Valid(new FlitUpRSP))       // RSP from L1
    val UpRXDAT = Flipped(Valid(new FlitUpDAT))       // DAT from L1
    val UpTXRSP = Decoupled(new FlitDnRSP)            // RSP to L1
    val UpTXDAT = Decoupled(new FlitDnDAT)            // DAT to L1
    // The paired selector reads both halves. Keep the original beat
    // semantics on the individual TSHR port, including in legacy mode.
    val UpTXDAT_lower   = Option.when(paramL2.enablePairedUpTXDAT)(Output(UInt(256.W)))
    val UpTXDAT_upper   = Option.when(paramL2.enablePairedUpTXDAT)(Output(UInt(256.W)))
    val UpTXDAT_prepare = Option.when(paramL2.enablePairedUpTXDAT)(Output(Bool()))
    val UpTXDAT_launch  = Option.when(paramL2.enablePairedUpTXDAT)(Output(Bool()))
    val UpTXDAT_pair    = Option.when(paramL2.enablePairedUpTXDAT)(Output(Bool()))
    val UpTXDAT_direct  = Option.when(paramL2.enablePairedUpTXDAT)(Output(Bool()))

    val DnRXRSP = Flipped(Valid(new CHIBundleRSP))    // RSP from HN
    val DnRXDAT = Flipped(Valid(new CHIBundleDAT))    // DAT from HN
    val DnTXRSP = Decoupled(new CHIBundleRSP)         // RSP to HN
    val DnTXDAT = Decoupled(new CHIBundleDAT)         // DAT to HN

    val toPCreditPool = Valid(new L2PCreditPool.Entry)
    val fromPCreditPool = Input(Bool())

    val toClientTableREQ = Output(UInt(paramCCHI.UpstreamNodeID_Width.W))
    val fromClientTableREQ = Input(Vec(1, Bool())) // TODO: parameterize with coherent l2 client count

    val toClientTableEVT = Output(UInt(paramCCHI.UpstreamNodeID_Width.W))
    val fromClientTableEVT = Input(Vec(1, Bool())) // TODO: parameterize with coherent l2 client count

    val peer_unlock_dir = Output(Vec(paramL2.mshrSize, Bool()))
    val peer_unlock_ds = Output(Vec(paramL2.mshrSize, Bool()))

    val self_unlock_dir = Input(Bool())
    val self_unlock_dir_tshrId = Input(UInt(mshrIndexWidth.W))
    val self_unlock_ds = Input(Bool())

    val peer_unlock_ack = Output(Bool())
    val peer_unlock_ack_tshrId = Output(UInt(mshrIndexWidth.W))
    val self_unlock_dir_ack = Input(Bool())

    val valid = Output(Bool())

    val bopPerf = Output(Vec(L2BOPPerf.names.size, Bool()))
    val bopPerfSource = Output(Vec(L2BOPPerf.names.size, UInt(L2PfSource.Width.W)))

    val bopTrain = Valid(new L2PrefetchTrain(pfTrainEnable))
    val cdpData = Valid(new L2CDPLine)
    val cdpTrain = Valid(new L2CDPTrain)
    val cdpEvict = Valid(new L2CDPEvict)
  })

  // TSHR valid
  val tshr_alloc = io.fromAlloc.alloc.asUInt.orR
  val tshr_reuse = io.fromAlloc.reuse.asUInt.orR
  val tshr_enter = tshr_alloc || tshr_reuse

  val tshr_enter_EVT = io.fromAlloc.alloc.EVT || io.fromAlloc.reuse.EVT
  val tshr_enter_SNP = io.fromAlloc.alloc.SNP || io.fromAlloc.reuse.SNP
  val tshr_enter_EVB = io.fromAlloc.alloc.EVB || io.fromAlloc.reuse.EVB
  val tshr_enter_REQ = io.fromAlloc.alloc.REQ || io.fromAlloc.reuse.REQ

  val tshr_enter_EVT_WayValid_Evict = tshr_enter_EVT && io.UpRXEVT.WayValid && io.UpRXEVT.Opcode === Evict.U
  // WayValid can start either EVT immediately. A dirty copyback also reads
  // the line in parallel to validate hit, way and state before CompDBIDResp.
  // TODO: WayValid WriteBackFull still requests this validation read. Future work
  // should let that case proceed without a Directory lookup.
  val tshr_enter_dirRead = tshr_enter_REQ || tshr_enter_SNP || tshr_enter_EVB ||
                           (tshr_enter_EVT && !tshr_enter_EVT_WayValid_Evict)

  val rrip_acquire = tshr_enter_REQ && (io.UpRXREQ.Opcode === ReadShared.U ||
                                        io.UpRXREQ.Opcode === ReadUnique.U ||
                                        io.UpRXREQ.Opcode === MakeUnique.U)

  // Stash hits change neither RRPV nor origin. Skip the hit request entirely;
  // the REQ vPipe still supplies the prefetch bit on a replacement read.
  val rrip_update = RegInit(false.B)
  // A peer entering during a pending REQ read must not erase its hit eligibility.
  when (tshr_alloc || tshr_enter_REQ) {
    rrip_update := rrip_acquire
  }

  // TSHR payloads
  val tshr_paddr = Reg(UInt(paramL2.physicalAddrWidth.W))

  when (tshr_alloc) {
    tshr_paddr := io.fromAlloc.paddr
  }

  io.toAlloc.paddr := tshr_paddr

  val tshr_inactive_rbe = Wire(Bool())
  val tshr_inactive_vpipe = Wire(Bool())
  val tshr_inactive = tshr_inactive_rbe && tshr_inactive_vpipe

  // combinational one-cycle-early prediction of the TSHR going inactive,
  // resolving one cycle ahead of tshr_inactive.
  val tshr_inactivate = Wire(Bool())

  val tshr_wb_done_dir = Wire(Bool())
  val tshr_wb_done_ds = Wire(Bool())

  val tshr_dealloc = tshr_inactive && tshr_wb_done_dir && tshr_wb_done_ds && !tshr_enter

  val tshr_valid = RegInit(false.B)

  when (tshr_alloc) {
    tshr_valid := true.B
  }

  when (tshr_dealloc) {
    tshr_valid := false.B
  }

  io.valid := tshr_valid


  private def vPipeReset(input: Reset): Reset = {
    if (paramL2.bypassResetGen) input.asBool else input.asAsyncReset
  }

  val vPipeREQ = withReset(vPipeReset(io.req_reset)) {
    Module(new L2VPipeREQ(Seq(/*TODO: client devices*/), sliceNum, pfTrainEnable))
  }
  vPipeREQ.io.evb_retry := io.evb_retry

  // meta
  val dirResult = Reg(new L2Directory.MetaReadResult)
  io.replacement.req <> vPipeREQ.io.replacement

  /* NOTICE: For current design, any partial write to meta would never assert 'meta_valid'.
             Any later read request on full meta line would result in a Directory Read if no any read done yet.
             Because it was extremely rare that partial meta write could be merged into a full meta line.
             And the later result from Directory Read would not override modified fields except 'way' and 'hit' fields,
             which were only possible to be accurate after a Directory Read. */
  val meta = dirResult
  val meta_valid = Wire(Bool())

  val meta_drop = Wire(Bool()) // modified meta drop by REQ L2 eviction

  val meta_modify = WireInit(false.B)
  val meta_modified = RegInit(L2Directory.MetaWriteMask.empty)
  val tag_modify = WireInit(false.B)
  val tag_modified = RegInit(false.B)

  val meta_write_SA_meta = Wire(new L2Directory.Meta)
  val meta_write_SA_mask = Wire(new L2Directory.MetaWriteMask)

  val meta_write_EVT_meta = Wire(new L2Directory.Meta)
  val meta_write_EVT_mask = Wire(new L2Directory.MetaWriteMask)

  val meta_write_SNP_meta = Wire(new L2Directory.Meta)
  val meta_write_SNP_mask = Wire(new L2Directory.MetaWriteMask)

  val meta_write_REQ_meta = Wire(new L2Directory.Meta)
  val meta_write_REQ_mask = Wire(new L2Directory.MetaWriteMask)
  val tag_write_REQ_mask = Wire(Bool())

  val meta_commit_valid = Wire(Bool())

  when (meta_commit_valid) {
    meta_modified := L2Directory.MetaWriteMask.empty
    tag_modified := false.B
  }

  val local_peer_writes = !vPipeREQ.io.prefill_active
  val local_req_writes = local_peer_writes || vPipeREQ.io.tshr_tag_write_en

  when (io.fromDir.DirRdResp && io.fromDir.TSHRID === io.consts.tshrId) {
    when (local_peer_writes) {
      meta_modified.unmaskAndWrite(meta, io.fromDir.META)
    }
    meta.way := io.fromDir.META.way
    meta.hit := io.fromDir.META.hit
  }

  val victim = io.replacement.req.resp
  when (victim.fire && !victim.bits.retry) {
    meta.way := victim.bits.way
  }

  when (local_peer_writes) {
    meta_write_SA_mask.maskAndWrite(meta, meta_modified, meta_write_SA_meta)
    meta_write_EVT_mask.maskAndWrite(meta, meta_modified, meta_write_EVT_meta)
    meta_write_SNP_mask.maskAndWrite(meta, meta_modified, meta_write_SNP_meta)
  }
  when (local_req_writes) {
    meta_write_REQ_mask.maskAndWrite(meta, meta_modified, meta_write_REQ_meta)
  }

  // P1 keeps history/mark/access updates pending without re-arming DirWb on this edge.
  val req_meta_modify = local_req_writes && meta_write_REQ_mask.anyExceptPrefetchMeta
  meta_modify := (local_peer_writes && (meta_write_SA_mask.asUInt.orR ||
                                        meta_write_EVT_mask.asUInt.orR ||
                                        meta_write_SNP_mask.asUInt.orR)) ||
                 req_meta_modify

  // Local coherence fields and their modification masks freeze together during
  // prefill. The replacement handoff is the only REQ write allowed in that window.
  val meta_write_allocates =
    (local_peer_writes && (
      (meta_write_SA_mask.state && meta_write_SA_meta.state =/= L2Directory.MetaState.I) ||
      (meta_write_SNP_mask.state && meta_write_SNP_meta.state =/= L2Directory.MetaState.I) ||
      (meta_write_EVT_mask.state && meta_write_EVT_meta.state =/= L2Directory.MetaState.I))) ||
    (local_req_writes && meta_write_REQ_mask.state && meta_write_REQ_meta.state =/= L2Directory.MetaState.I)

  val meta_write_invalidates =
    (local_peer_writes && (
      (meta_write_SA_mask.state && meta_write_SA_meta.state === L2Directory.MetaState.I) ||
      (meta_write_SNP_mask.state && meta_write_SNP_meta.state === L2Directory.MetaState.I) ||
      (meta_write_EVT_mask.state && meta_write_EVT_meta.state === L2Directory.MetaState.I))) ||
    (local_req_writes && meta_write_REQ_mask.state && meta_write_REQ_meta.state === L2Directory.MetaState.I)

  when (meta_write_allocates) {
    meta.hit := true.B
  }

  when (meta_write_invalidates) {
    meta.hit := false.B
  }

  when (tag_write_REQ_mask) {
    tag_modify := true.B
    tag_modified := true.B
  }

  when (meta_drop) {
    meta_modify := false.B
    meta_modified := L2Directory.MetaWriteMask.empty
    tag_modify := false.B
    tag_modified := false.B
  }

  assert(PopCount(Seq(
    local_peer_writes && meta_write_SA_mask.state,
    local_peer_writes && meta_write_EVT_mask.state,
    local_peer_writes && meta_write_SNP_mask.state,
    local_req_writes && meta_write_REQ_mask.state
  )) <= 1.U, "TSHR @ %m multiple active local writes on meta.state")
  assert(PopCount(Seq(
    local_peer_writes && meta_write_SA_mask.dirty,
    local_peer_writes && meta_write_EVT_mask.dirty,
    local_peer_writes && meta_write_SNP_mask.dirty,
    local_req_writes && meta_write_REQ_mask.dirty
  )) <= 1.U, "TSHR @ %m multiple active local writes on meta.dirty")
  assert(PopCount(Seq(
    local_peer_writes && meta_write_SA_mask.pfSource,
    local_peer_writes && meta_write_EVT_mask.pfSource,
    local_peer_writes && meta_write_SNP_mask.pfSource,
    local_req_writes && meta_write_REQ_mask.pfSource
  )) <= 1.U, "TSHR @ %m multiple active local writes on meta.pfSource")

  // EVT and a direct hit can both clear the mark. They must agree.
  when (local_peer_writes && meta_write_EVT_mask.pfMarked) {
    assert(!meta_write_EVT_mask.pfSource && !meta_write_EVT_mask.accessed && !meta_write_EVT_meta.pfMarked)
    when (meta_write_REQ_mask.pfMarked) { assert(!meta_write_REQ_meta.pfMarked) }
    when (meta_write_SNP_mask.pfMarked) { assert(!meta_write_SNP_meta.pfMarked) }
  }
  assert(!(local_peer_writes && meta_write_REQ_mask.accessed && meta_write_SNP_mask.accessed))

  assert(!(tshr_dealloc && meta_modified.asUInt.orR), "TSHR @ %m deallocated with un-committed modified meta")

  assert(!(meta_valid && meta.state =/= L2Directory.MetaState.I && !meta.hit),
    "TSHR @ %m tracked state with stale miss hit-flag")

  
  // TSHR Buffer
  val tshr_buffer_0 = Reg(UInt(256.W))
  val tshr_buffer_2 = Reg(UInt(256.W))

  // Non-PD SnpRespData is a clean duplicate of an L2-owned line. Discard it
  // without cancelling the Data Storage read for the authoritative copy.
  val drop_clean_snp_data = io.UpRXDAT.fire &&
    io.UpRXDAT.bits.Opcode === CCHIOpcode.SnpRespData.U && !io.UpRXDAT.bits.Resp(2)

  val tshr_buffer_wen_UpRXDAT_0 = io.UpRXDAT.fire && io.UpRXDAT.bits.DataID === 0.U && !drop_clean_snp_data
  val tshr_buffer_wen_UpRXDAT_2 = io.UpRXDAT.fire && io.UpRXDAT.bits.DataID === 1.U && !drop_clean_snp_data // upstream DataID: packed beat index {0,1}

  val tshr_buffer_wen_DnRXDAT_0 = io.DnRXDAT.fire && io.DnRXDAT.bits.DataID.get === 0.U
  val tshr_buffer_wen_DnRXDAT_2 = io.DnRXDAT.fire && io.DnRXDAT.bits.DataID.get === 2.U

  val tshr_buffer_wen_RXDAT_0 = tshr_buffer_wen_UpRXDAT_0 || tshr_buffer_wen_DnRXDAT_0
  val tshr_buffer_wen_RXDAT_2 = tshr_buffer_wen_UpRXDAT_2 || tshr_buffer_wen_DnRXDAT_2

  val tshr_buffer_commit = WireInit(false.B)

  val tshr_buffer_drop = WireInit(false.B)

  val tshr_buffer_halfWritten_0_q = RegInit(false.B)
  val tshr_buffer_halfWritten_2_q = RegInit(false.B)

  val tshr_buffer_fullModified_q = RegInit(false.B)
  val tshr_buffer_halfModified = tshr_buffer_halfWritten_0_q || tshr_buffer_halfWritten_2_q
  val tshr_buffer_modified = tshr_buffer_fullModified_q || tshr_buffer_halfModified

  val tshr_buffer_rxdat_after_ds_arb_q = RegInit(false.B)
  val early_ds_read_accepted = WireDefault(false.B)
  when (io.fromDS.DSBufRdArbComp || early_ds_read_accepted) {
    tshr_buffer_rxdat_after_ds_arb_q := false.B
  }
  when (tshr_buffer_wen_RXDAT_0 || tshr_buffer_wen_RXDAT_2) {
    tshr_buffer_rxdat_after_ds_arb_q := true.B
  }
  when (io.fromDS.DSBufRdResp || tshr_dealloc) {
    tshr_buffer_rxdat_after_ds_arb_q := false.B
  }

  val tshr_buffer_wen_DS = io.fromDS.DSBufRdResp && !tshr_buffer_modified && !tshr_buffer_rxdat_after_ds_arb_q

  val tshr_buffer_wen_last = WireInit(false.B)

  when (tshr_buffer_wen_DS) {
    tshr_buffer_0 := io.fromDS.DATA(255, 0)
    tshr_buffer_2 := io.fromDS.DATA(511, 256)
  }

  assert(!(tshr_dealloc && tshr_buffer_modified), "TSHR @ %m deallocated with un-committed modified data")

  when (tshr_buffer_wen_UpRXDAT_0) { tshr_buffer_0 := io.UpRXDAT.bits.Data }
  when (tshr_buffer_wen_UpRXDAT_2) { tshr_buffer_2 := io.UpRXDAT.bits.Data }

  when (tshr_buffer_wen_DnRXDAT_0) { tshr_buffer_0 := io.DnRXDAT.bits.Data.get }
  when (tshr_buffer_wen_DnRXDAT_2) { tshr_buffer_2 := io.DnRXDAT.bits.Data.get }

  /*
  tshr_buffer_halfWritten_x_q: Indicating that the TSHR Buffer was partially/halfy written.

  tshr_buffer_fullModified_q: Indicating that there were dirty data in the TSHR Buffer, but not asserted 
                              on TSHR Buffer was partially/halfly written, preventing writing to Data Storage
                              too early.

  tshr_buffer_wen_last: Indicating that the whole line TSHR Buffer is getting ready, and going to be no more
                        partially/halfly written.
  */

  when (tshr_buffer_wen_RXDAT_0) {
    when (tshr_buffer_halfWritten_2_q) {
      tshr_buffer_halfWritten_2_q := false.B
      tshr_buffer_fullModified_q := true.B
      tshr_buffer_wen_last := true.B
    }.otherwise {
      tshr_buffer_halfWritten_0_q := true.B
      tshr_buffer_fullModified_q := false.B
    }
  }

  when (tshr_buffer_wen_RXDAT_2) {
    when (tshr_buffer_halfWritten_0_q) {
      tshr_buffer_halfWritten_0_q := false.B
      tshr_buffer_fullModified_q := true.B
      tshr_buffer_wen_last := true.B
    }.otherwise {
      tshr_buffer_halfWritten_2_q := true.B
      tshr_buffer_fullModified_q := false.B
    }
  }

  when (tshr_buffer_commit || tshr_buffer_drop) {
    tshr_buffer_fullModified_q := false.B
  }

  /*
  *NOTICE: Multiple write on a partial/half entry of TSHR Buffer is not supported for now, while this could be
           easy to implement with seperate counters.
           Consider this support on future changes or assertions.
  */
  assert(!(tshr_buffer_halfWritten_0_q && tshr_buffer_wen_RXDAT_0), "double write on buffer DataID 0 from RXDAT")
  assert(!(tshr_buffer_halfWritten_2_q && tshr_buffer_wen_RXDAT_2), "double write on buffer DataID 2 from RXDAT")

  /*
  *NOTICE: Multiple source concurrent write on TSHR Buffer is not supported for now. 
  */
  private val tshr_buffer_halfWritten_UpRXDAT_0_q = RegInit(false.B) // Debug only for now
  private val tshr_buffer_halfWritten_UpRXDAT_2_q = RegInit(false.B) // Debug only for now
  private val tshr_buffer_halfWritten_DnRXDAT_0_q = RegInit(false.B) // Debug only for now
  private val tshr_buffer_halfWritten_DnRXDAT_2_q = RegInit(false.B) // Debug only for now

  when (tshr_buffer_wen_UpRXDAT_0) {
    when (tshr_buffer_halfWritten_UpRXDAT_2_q) {
      tshr_buffer_halfWritten_UpRXDAT_2_q := false.B
    }.otherwise {
      tshr_buffer_halfWritten_UpRXDAT_0_q := true.B
    }
  }
  when (tshr_buffer_wen_UpRXDAT_2) {
    when (tshr_buffer_halfWritten_UpRXDAT_0_q) {
      tshr_buffer_halfWritten_UpRXDAT_0_q := false.B
    }.otherwise {
      tshr_buffer_halfWritten_UpRXDAT_2_q := true.B
    }
  }
  when (tshr_buffer_wen_DnRXDAT_0) {
    when (tshr_buffer_halfWritten_DnRXDAT_2_q) {
      tshr_buffer_halfWritten_DnRXDAT_2_q := false.B
    }.otherwise {
      tshr_buffer_halfWritten_DnRXDAT_0_q := true.B
    }
  }
  when (tshr_buffer_wen_DnRXDAT_2) {
    when (tshr_buffer_halfWritten_DnRXDAT_0_q) {
      tshr_buffer_halfWritten_DnRXDAT_0_q := false.B
    }.otherwise {
      tshr_buffer_halfWritten_DnRXDAT_2_q := true.B
    }
  }

  assert(!(tshr_buffer_wen_UpRXDAT_0 && tshr_buffer_halfWritten_UpRXDAT_0_q), "double write on buffer from UpRXDAT (0, 0)")
  assert(!(tshr_buffer_wen_UpRXDAT_0 && tshr_buffer_halfWritten_DnRXDAT_0_q), "multiple source write on buffer from DnRXDAT then UpRXDAT (0, 0)")
  assert(!(tshr_buffer_wen_UpRXDAT_0 && tshr_buffer_halfWritten_DnRXDAT_2_q), "multiple source write on buffer from DnRXDAT then UpRXDAT (2, 0)")
  assert(!(tshr_buffer_wen_UpRXDAT_2 && tshr_buffer_halfWritten_UpRXDAT_2_q), "double write on buffer from UpRXDAT (2, 2)")
  assert(!(tshr_buffer_wen_UpRXDAT_2 && tshr_buffer_halfWritten_DnRXDAT_0_q), "multiple source write on buffer from DnRXDAT then UpRXDAT (0, 2)")
  assert(!(tshr_buffer_wen_UpRXDAT_2 && tshr_buffer_halfWritten_DnRXDAT_2_q), "multiple source write on buffer from DnRXDAT then UpRXDAT (2, 2)")
  assert(!(tshr_buffer_wen_DnRXDAT_0 && tshr_buffer_halfWritten_DnRXDAT_0_q), "double write on buffer from DnRXDAT (0, 0)")
  assert(!(tshr_buffer_wen_DnRXDAT_0 && tshr_buffer_halfWritten_UpRXDAT_0_q), "multiple source write on buffer from UpRXDAT then DnRXDAT (0, 0)")
  assert(!(tshr_buffer_wen_DnRXDAT_0 && tshr_buffer_halfWritten_UpRXDAT_2_q), "multiple source write on buffer from UpRXDAT then DnRXDAT (2, 0)")
  assert(!(tshr_buffer_wen_DnRXDAT_2 && tshr_buffer_halfWritten_DnRXDAT_2_q), "double write on buffer from DnRXDAT (2, 2)")
  assert(!(tshr_buffer_wen_DnRXDAT_2 && tshr_buffer_halfWritten_UpRXDAT_0_q), "multiple source write on buffer from UpRXDAT then DnRXDAT (0, 2)")
  assert(!(tshr_buffer_wen_DnRXDAT_2 && tshr_buffer_halfWritten_UpRXDAT_2_q), "multiple source write on buffer from UpRXDAT then DnRXDAT (2, 2)")
  

  // Phase 1b: request and optional context share one RBE Queue entry.
  // A demand queued behind active prefetch keeps its own VPN until execution.
  // RBEs
  val rbeEVT = Module(new L2RBE(new FlitEVT /*TODO: strip PA here*/))
  val rbeSNP = Module(new L2RBE(new CHIBundleSNP /*TODO: strip PA here*/))
  val rbeEVB = Module(new L2RBE(new L2VPipeREQ.FlitEVB))
  val rbeREQ = Module(new L2RBE(new L2BufferedREQ(pfTrainEnable)))

  io.toAlloc.busy.EVT := !rbeEVT.io.in.ready
  io.toAlloc.busy.SNP := !rbeSNP.io.in.ready
  io.toAlloc.busy.EVB := !rbeEVB.io.in.ready
  io.toAlloc.busy.REQ := !rbeREQ.io.in.ready

  // RBE drain priority chain: EVT > SNP > EVB > REQ.
  // NOTE: keyed on io.valid (queue occupancy, registered) rather than io.out.valid
  // (drain fire) — the latter closes a combinational cycle through vPipeSNP.blockRBE.EVT
  rbeSNP.io.blockFromTSHR := rbeEVT.io.valid
  rbeEVB.io.blockFromTSHR := rbeEVT.io.valid || rbeSNP.io.valid
  rbeREQ.io.blockFromTSHR := rbeEVT.io.valid || rbeSNP.io.valid || rbeEVB.io.valid

  // PathVPipeBlock.EVB is only meaningful on the vPipe (blockRBE) side;
  // there is no EVB vPipe to block an RBE, so tie it off here
  Seq(rbeEVT, rbeSNP, rbeEVB, rbeREQ).foreach(_.io.blockFromVPipe.EVB := false.B)

  rbeEVT.io.in.bits := io.UpRXEVT
  rbeSNP.io.in.bits := io.DnRXSNP
  rbeEVB.io.in.bits := io.UpRXEVB
  rbeREQ.io.in.bits.req := io.UpRXREQ
  rbeREQ.io.in.bits.train.foreach(_ := io.UpRXREQTrain.get)

  rbeEVT.io.in.valid := tshr_enter_EVT
  rbeSNP.io.in.valid := tshr_enter_SNP
  rbeEVB.io.in.valid := tshr_enter_EVB
  rbeREQ.io.in.valid := tshr_enter_REQ

  rbeEVT.io.directoryReadNeed := !((rbeEVT.io.out.bits.Opcode === Evict.U || rbeEVT.io.out.bits.Opcode === WriteBackFull.U) && rbeEVT.io.out.bits.WayValid)
  rbeSNP.io.directoryReadNeed := true.B
  rbeEVB.io.directoryReadNeed := true.B
  rbeREQ.io.directoryReadNeed := true.B

  tshr_inactive_rbe := !rbeEVT.io.valid && !rbeSNP.io.valid && !rbeEVB.io.valid && !rbeREQ.io.valid &&
                       !rbeEVT.io.in.valid && !rbeSNP.io.in.valid && !rbeEVB.io.in.valid && !rbeREQ.io.in.valid

  val dirResult_flowable = if (paramL2.hitFastPathDirRespFlow) {
    val dirRdResp_for_me = io.fromDir.DirRdResp && io.fromDir.TSHRID === io.consts.tshrId
    val dirReq_fire_fastpath = dirRdResp_for_me && rbeREQ.io.out.fire
    Mux(dirReq_fire_fastpath, io.fromDir.META, dirResult)
  } else {
    dirResult
  }

  // Post RBE Data Storage Read Decision
  val ds_read_rbeEVT_en = Wire(Bool())
  val ds_read_rbeSNP_en = Wire(Bool())
  val ds_read_rbeREQ_en = Wire(Bool())

  ds_read_rbeEVT_en := false.B
  ds_read_rbeSNP_en := false.B
  ds_read_rbeREQ_en := false.B
  
  // TODO


  // -- vPipes and TSHR local modules
  val vPipeEVT = withReset(vPipeReset(io.evt_reset)) {
    Module(new L2VPipeEVT(Seq(/*TODO: client devices*/), sliceNum))
  }
  val vPipeSNP = withReset(vPipeReset(io.snp_reset)) {
    Module(new L2VPipeSNP(Seq(/*TODO: client devices*/), sliceNum))
  }
  val snoopAgent = Module(new L2SnoopAgent(sliceNum))

  vPipeEVT.io.consts := io.consts
  vPipeSNP.io.consts := io.consts
  vPipeREQ.io.consts := io.consts
  snoopAgent.io.consts := io.consts

  tshr_inactive_vpipe := vPipeEVT.io.free && vPipeSNP.io.free && vPipeREQ.io.free

  // TSHR inactivation exact prediction (hitFastPathEarlyInactive)
  // The proxies use this to resolve their write FSMs one cycle early;
  // tshr_dealloc still keys on the real tshr_inactive.
  tshr_inactivate := (if (paramL2.hitFastPathEarlyInactive)
                        vPipeREQ.io.free_next && vPipeEVT.io.free && vPipeSNP.io.free && tshr_inactive_rbe
                      else false.B)

  // connections between SNP vPipe and Snoop Agent
  snoopAgent.io.uopFromSNP.valid := vPipeSNP.io.toSA.SnpMakeInvalid ||
                                    vPipeSNP.io.toSA.SnpToInvalid ||
                                    vPipeSNP.io.toSA.SnpToShared ||
                                    vPipeSNP.io.toSA.SnpToClean
  snoopAgent.io.uopFromSNP.bits := vPipeSNP.io.toSA
  vPipeSNP.io.fromSA := snoopAgent.io.fromSAForSNP

  // connections between REQ vPipe and Snoop Agent
  snoopAgent.io.uopFromREQ.valid := vPipeREQ.io.toSA.SnpMakeInvalid ||
                                    vPipeREQ.io.toSA.SnpToInvalid ||
                                    vPipeREQ.io.toSA.SnpToShared ||
                                    vPipeREQ.io.toSA.SnpToClean
  snoopAgent.io.uopFromREQ.bits := vPipeREQ.io.toSA
  vPipeREQ.io.fromSA := snoopAgent.io.fromSAForREQ

  // Prefill is authoritative throughout its operation, including I and conflict-hit
  // phases. prefill_meta_valid remains a separate unresolved-way safety gate.
  val prefillDirResult = Wire(new L2Directory.MetaReadResult)
  prefillDirResult := dirResult
  when (vPipeREQ.io.prefill_active) {
    prefillDirResult.state := vPipeREQ.io.prefill_meta.state
    prefillDirResult.dirty := vPipeREQ.io.prefill_meta.dirty
    prefillDirResult.clients := vPipeREQ.io.prefill_meta.clients
    prefillDirResult.alias := vPipeREQ.io.prefill_meta.alias
    prefillDirResult.prefetch := vPipeREQ.io.prefill_meta.prefetch
    prefillDirResult.pfMarked := vPipeREQ.io.prefill_meta.pfMarked
    prefillDirResult.accessed := vPipeREQ.io.prefill_meta.accessed
    prefillDirResult.pfSource := vPipeREQ.io.prefill_meta.pfSource
    prefillDirResult.cdpPfDepth := vPipeREQ.io.prefill_meta.cdpPfDepth
    prefillDirResult.hit := true.B
  }

  val evtCommitMeta = Wire(new L2Directory.Meta)
  evtCommitMeta := meta
  when (vPipeREQ.io.prefill_active) {
    evtCommitMeta := vPipeREQ.io.prefill_meta
  }

  // connections between TSHR local / RX and Snoop Agent
  snoopAgent.io.tshr_paddr := tshr_paddr
  snoopAgent.io.tshr_dirResult := Mux(vPipeREQ.io.prefill_active, prefillDirResult, dirResult_flowable)
  snoopAgent.io.UpRXRSP := io.UpRXRSP
  snoopAgent.io.UpRXDAT := io.UpRXDAT

  // connections between RBEs / RX and EVT vPipe
  rbeEVT.io.blockFromVPipe.EVT := vPipeEVT.io.blockRBE.EVT
  rbeSNP.io.blockFromVPipe.EVT := vPipeEVT.io.blockRBE.SNP
  rbeEVB.io.blockFromVPipe.EVT := vPipeEVT.io.blockRBE.EVB
  rbeREQ.io.blockFromVPipe.EVT := vPipeEVT.io.blockRBE.REQ

  vPipeEVT.io.UpRXEVT := rbeEVT.io.out

  vPipeEVT.io.UpRXDAT := io.UpRXDAT

  // connections between RBEs / RX and SNP vPipe
  rbeEVT.io.blockFromVPipe.SNP := vPipeSNP.io.blockRBE.EVT
  rbeSNP.io.blockFromVPipe.SNP := vPipeSNP.io.blockRBE.SNP
  rbeEVB.io.blockFromVPipe.SNP := vPipeSNP.io.blockRBE.EVB
  rbeREQ.io.blockFromVPipe.SNP := vPipeSNP.io.blockRBE.REQ

  vPipeSNP.io.DnRXSNP := rbeSNP.io.out

  // connections between RBEs / RX and REQ vPipe
  // Preserve the direct DS response until both beats leave. New peers can
  // queue, but cannot start a conflicting operation on the shared buffer.
  val txdat_protect = WireDefault(false.B)
  rbeEVT.io.blockFromVPipe.REQ := vPipeREQ.io.blockRBE.EVT || txdat_protect
  rbeSNP.io.blockFromVPipe.REQ := vPipeREQ.io.blockRBE.SNP || txdat_protect
  rbeEVB.io.blockFromVPipe.REQ := vPipeREQ.io.blockRBE.EVB
  rbeREQ.io.blockFromVPipe.REQ := vPipeREQ.io.blockRBE.REQ

  vPipeREQ.io.UpRXREQ.valid := rbeREQ.io.out.valid
  vPipeREQ.io.UpRXREQ.bits := rbeREQ.io.out.bits.req
  vPipeREQ.io.UpRXREQTrain.foreach(_ := rbeREQ.io.out.bits.train.get)
  vPipeREQ.io.UpRXEVB := rbeEVB.io.out
  vPipeREQ.io.UpRXEVB_before_dir := rbeEVB.io.outBeforeDirectory

  io.bopTrain := vPipeREQ.io.bopTrain
  io.cdpTrain := vPipeREQ.io.cdpTrain
  io.cdpEvict := vPipeREQ.io.cdpEvict

  // RequestBuffer.mergeAMask rejects NtoT behind PREFETCH_READ. Internal
  // hints are StashShared here, so only an NtoB (ReadShared) can merge.
  // Keep the association with the one-entry RBE until execution, even when
  // the CDP observer is absent. A later resident hit retains its source.
  val mergeEnter = io.fromAlloc.reuse.REQ && vPipeREQ.io.prefetchMergeOpen &&
    io.UpRXREQ.SrcID =/= io.consts.pfSrcID && io.UpRXREQ.Opcode === ReadShared.U && io.UpRXREQ.ExpCompData
  val mergeWait = RegInit(false.B)
  when (tshr_enter_REQ) { mergeWait := mergeEnter }
  when (tshr_dealloc || vPipeREQ.io.UpRXREQ.valid || meta_write_invalidates) { mergeWait := false.B }
  vPipeREQ.io.queuedMerge := mergeWait

  val cdpPending = if (p(L2CDPObserveEnableKey)) RegInit(false.B) else false.B
  if (p(L2CDPObserveEnableKey)) {
    val cdpContext = Reg(new L2CDPContext)
    val cdpStart = vPipeREQ.io.cdpStart
    // Suppress the original CDP prefetch scan until the queued demand
    // executes. REQ supplies its merged refill context, including zero depth.
    val cdpMergedStart = mergeWait && cdpStart.valid && dirResult_flowable.hit
    val cdpCurrent = Mux(cdpStart.valid, cdpStart.bits, cdpContext)
    val cdpHasContext = cdpStart.valid || (cdpPending && !vPipeREQ.io.UpRXREQ.valid)
    // DS rd_done also asserts when the FIRST RXDAT cancels a pending read: it
    // is not a full-line-valid bit. Track completeness independently of dirty
    // commit bookkeeping. A grant can reuse data already present at issue.
    val cdpBufferValid = RegInit(false.B)
    val cdpRxData = tshr_buffer_wen_RXDAT_0 || tshr_buffer_wen_RXDAT_2
    when(cdpRxData || tshr_dealloc) { cdpBufferValid := false.B }
    when(tshr_buffer_wen_last || tshr_buffer_wen_DS) { cdpBufferValid := true.B }
    val cdpPrefetchScan = !cdpCurrent.isHit && cdpCurrent.pfSource === L2PfSource.CDP.U
    val cdpFull = Mux(vPipeREQ.io.cdpGrantData,
      tshr_buffer_wen_last || (!cdpRxData && !tshr_buffer_halfModified && (tshr_buffer_wen_DS || cdpBufferValid)),
      tshr_buffer_wen_last || tshr_buffer_wen_DS ||
        ((cdpCurrent.isHit || cdpPrefetchScan || cdpMergedStart) && cdpBufferValid && !cdpRxData))
    // Include a same-edge RBE acceptance in suppression. Buffered data can
    // still satisfy the later hit execution even though its scan is a refill.
    // A deferred prefetch may become idle on the deallocation edge itself.
    // Its complete buffer/context are still valid before that edge; capture
    // the final event then, without extending the TSHR lifetime.
    val cdpRetiringScan = cdpPrefetchScan && cdpBufferValid && cdpPending
    io.cdpData.valid := cdpHasContext && cdpFull && (!tshr_dealloc || cdpRetiringScan) &&
      !(cdpPrefetchScan && (mergeWait || mergeEnter || vPipeREQ.io.bopPerf.activePrefetch))
    io.cdpData.bits.paddr := cdpCurrent.paddr
    io.cdpData.bits.pfSource := cdpCurrent.pfSource
    io.cdpData.bits.pfDepth := cdpCurrent.pfDepth
    io.cdpData.bits.isHit := cdpCurrent.isHit
    io.cdpData.bits.eventType := cdpCurrent.eventType
    // The buffer registers change AFTER this edge. Match their write priority
    // (downstream over upstream over DS) when forwarding the completing beat.
    val cdpLow = Mux(tshr_buffer_wen_DnRXDAT_0, io.DnRXDAT.bits.Data.get,
      Mux(tshr_buffer_wen_UpRXDAT_0, io.UpRXDAT.bits.Data,
        Mux(tshr_buffer_wen_DS, io.fromDS.DATA(255, 0), tshr_buffer_0)))
    val cdpHigh = Mux(tshr_buffer_wen_DnRXDAT_2, io.DnRXDAT.bits.Data.get,
      Mux(tshr_buffer_wen_UpRXDAT_2, io.UpRXDAT.bits.Data,
        Mux(tshr_buffer_wen_DS, io.fromDS.DATA(511, 256), tshr_buffer_2)))
    io.cdpData.bits.data := Cat(cdpHigh, cdpLow)
    when(vPipeREQ.io.UpRXREQ.valid || tshr_dealloc) { cdpPending := false.B }
    when(cdpStart.valid) {
      cdpContext := cdpStart.bits
      cdpPending := true.B
    }
    when(io.cdpData.valid) { cdpPending := false.B }
  } else {
    io.cdpData.valid := false.B
    io.cdpData.bits := 0.U.asTypeOf(io.cdpData.bits)
  }

  // Count late once at allocator acceptance into an existing TSHR, with the
  // internal StashShared REQ vPipe still active. Waiting before allocator
  // acceptance is outside this metric. Only RS/RU/MU are BOP demand consumers.
  val bopDemandEnter = io.UpRXREQ.SrcID =/= io.consts.pfSrcID &&
    (io.UpRXREQ.Opcode === ReadShared.U || io.UpRXREQ.Opcode === ReadUnique.U ||
      io.UpRXREQ.Opcode === MakeUnique.U)
  val bopLate = tshr_enter_REQ && io.fromAlloc.reuse.REQ && bopDemandEnter &&
    vPipeREQ.io.bopPerf.activePrefetch
  // C3's symmetric qualifier is captured beside the ONE-entry, non-flow,
  // non-pipe REQ RBE. It belongs to that queued request until REQ execution;
  // subsequent entries always overwrite it, including ordinary allocations.
  // A prefetch arriving after the demand TSHR was freed is resident instead.
  val bopQueuedAfterDemand = RegInit(false.B)
  when (tshr_enter_REQ) {
    bopQueuedAfterDemand := io.fromAlloc.reuse.REQ &&
      io.UpRXREQ.SrcID === io.consts.pfSrcID && io.UpRXREQ.Opcode === StashShared.U &&
      vPipeREQ.io.bopPerf.activeDemand
  }
  io.bopPerf(L2BOPPerf.Useful) := vPipeREQ.io.bopPerf.useful
  io.bopPerf(L2BOPPerf.Late) := bopLate
  io.bopPerf(L2BOPPerf.Redundant) := vPipeREQ.io.bopPerf.redundant
  io.bopPerf(L2BOPPerf.RedundantAfterDemand) := vPipeREQ.io.bopPerf.redundant && bopQueuedAfterDemand
  io.bopPerf(L2BOPPerf.RedundantResident) := vPipeREQ.io.bopPerf.redundant && !bopQueuedAfterDemand
  // Keep the original issuer counters. This subset attributes a redundant
  // hit on a previously used prefetch to the resident line's producer.
  val redundantOnAccessed = vPipeREQ.io.bopPerf.redundant && dirResult_flowable.accessed &&
    dirResult_flowable.pfSource =/= L2PfSource.NoWhere.U
  io.bopPerf(L2BOPPerf.RedundantOnAccessedPrefetch) := redundantOnAccessed
  io.bopPerf(L2BOPPerf.IssuedDownstream) := vPipeREQ.io.bopPerf.issuedDownstream
  io.bopPerf(L2BOPPerf.UselessEvict) := vPipeREQ.io.bopPerf.uselessEvict
  // Attribute invalidation to the old line seen by the snoop, including prefill.
  val bopUselessSnoop = meta_write_SNP_mask.state && meta_write_SNP_meta.state === MetaState.I &&
    prefillDirResult.hit && prefillDirResult.state =/= MetaState.I &&
    prefillDirResult.pfMarked && !prefillDirResult.accessed &&
    prefillDirResult.pfSource =/= L2PfSource.NoWhere.U
  io.bopPerf(L2BOPPerf.UselessSnoop) := bopUselessSnoop

  // Each pulse carries one source; inactive metrics use NoWhere so the
  // observation layer can accumulate per-source counters without guessing.
  io.bopPerfSource.foreach(_ := L2PfSource.NoWhere.U)
  io.bopPerfSource(L2BOPPerf.Useful) := Mux(vPipeREQ.io.bopPerf.useful,
    vPipeREQ.io.bopPerf.source, L2PfSource.NoWhere.U)
  io.bopPerfSource(L2BOPPerf.Late) := Mux(bopLate,
    vPipeREQ.io.bopPerf.activePrefetchSource, L2PfSource.NoWhere.U)
  io.bopPerfSource(L2BOPPerf.Redundant) := Mux(vPipeREQ.io.bopPerf.redundant,
    vPipeREQ.io.bopPerf.source, L2PfSource.NoWhere.U)
  io.bopPerfSource(L2BOPPerf.RedundantAfterDemand) := Mux(vPipeREQ.io.bopPerf.redundant && bopQueuedAfterDemand,
    vPipeREQ.io.bopPerf.source, L2PfSource.NoWhere.U)
  io.bopPerfSource(L2BOPPerf.RedundantResident) := Mux(vPipeREQ.io.bopPerf.redundant && !bopQueuedAfterDemand,
    vPipeREQ.io.bopPerf.source, L2PfSource.NoWhere.U)
  io.bopPerfSource(L2BOPPerf.RedundantOnAccessedPrefetch) := Mux(redundantOnAccessed,
    dirResult_flowable.pfSource, L2PfSource.NoWhere.U)
  io.bopPerfSource(L2BOPPerf.IssuedDownstream) := Mux(vPipeREQ.io.bopPerf.issuedDownstream,
    vPipeREQ.io.bopPerf.source, L2PfSource.NoWhere.U)
  io.bopPerfSource(L2BOPPerf.UselessEvict) := Mux(vPipeREQ.io.bopPerf.uselessEvict,
    vPipeREQ.io.bopPerf.source, L2PfSource.NoWhere.U)
  io.bopPerfSource(L2BOPPerf.UselessSnoop) := Mux(bopUselessSnoop,
    prefillDirResult.pfSource, L2PfSource.NoWhere.U)

  vPipeREQ.io.DnRXRSP := io.DnRXRSP
  vPipeREQ.io.DnRXDAT := io.DnRXDAT

  vPipeREQ.io.UpRXRSP := io.UpRXRSP
  vPipeREQ.io.UpRXDAT := io.UpRXDAT

  // connections between TSHR local and Snoop Agent
  meta_write_SA_mask := snoopAgent.io.tshr_meta_write_en
  meta_write_SA_meta := snoopAgent.io.tshr_meta_write_meta

  // connections between TSHR local and EVT vPipe
  vPipeEVT.io.tshr_paddr := tshr_paddr
  vPipeEVT.io.tshr_dirResult := prefillDirResult
  vPipeEVT.io.dir_read_done := meta_valid
  vPipeEVT.io.tshr_meta := evtCommitMeta
  vPipeEVT.io.prefill_meta_valid := vPipeREQ.io.prefill_meta_valid
  vPipeEVT.io.peer_meta_write_state := vPipeREQ.io.tshr_meta_write_en.state ||
                                       vPipeSNP.io.tshr_meta_write_en.state

  meta_write_EVT_mask := vPipeEVT.io.tshr_meta_write_en
  meta_write_EVT_meta := vPipeEVT.io.tshr_meta_write_meta

  io.toClientTableEVT := 0.U // connect this when supports multiple coherent upstreams

  // connections between TSHR local and SNP vPipe
  vPipeSNP.io.tshr_paddr := tshr_paddr
  vPipeSNP.io.tshr_dirResult := prefillDirResult
  vPipeSNP.io.prefill_meta_valid := vPipeREQ.io.prefill_meta_valid
  vPipeSNP.io.tbuf_modified := tshr_buffer_modified
  vPipeSNP.io.tbuf_half0_ready := tshr_buffer_halfWritten_0_q || tshr_buffer_fullModified_q || vPipeSNP.io.ds_read_done
  vPipeSNP.io.tbuf_half2_ready := tshr_buffer_halfWritten_2_q || tshr_buffer_fullModified_q || vPipeSNP.io.ds_read_done

  meta_write_SNP_mask := vPipeSNP.io.tshr_meta_write_en
  meta_write_SNP_meta := vPipeSNP.io.tshr_meta_write_meta

  vPipeSNP.io.EVT_active := vPipeEVT.io.EVT_active
  vPipeSNP.io.REQ_evict := vPipeREQ.io.L2EVT_opcode

  // connections between TSHR local and REQ vPipe
  vPipeREQ.io.tshr_paddr := tshr_paddr
  vPipeREQ.io.tshr_dirResult_flowable := dirResult_flowable
  // WayValid EVT can clear the mark and client before the first full read.
  // Mirror unmaskAndWrite for the prefetch decisions only. Leave the
  // protocol client vector, S4 response and early-read control unchanged.
  vPipeREQ.io.pfClient := Mux(meta_modified.clients(0), meta.clients(0), dirResult_flowable.clients(0))
  if (paramL2.hitFastPathDirRespFlow) {
    when (meta_modified.pfMarked) { vPipeREQ.io.tshr_dirResult_flowable.pfMarked := meta.pfMarked }
  }
  vPipeREQ.io.tshr_dirResult := dirResult
  vPipeREQ.io.snp_meta_write_en := vPipeSNP.io.tshr_meta_write_en
  vPipeREQ.io.snp_meta_write_meta := vPipeSNP.io.tshr_meta_write_meta
  vPipeREQ.io.evt_meta_write_en := vPipeEVT.io.tshr_meta_write_en
  vPipeREQ.io.evt_meta_write_meta := vPipeEVT.io.tshr_meta_write_meta
  vPipeREQ.io.sa_meta_write_en := snoopAgent.io.tshr_meta_write_en
  vPipeREQ.io.sa_meta_write_meta := snoopAgent.io.tshr_meta_write_meta
  vPipeREQ.io.tshr_dealloc := tshr_dealloc
  vPipeREQ.io.tshr_meta_modified := meta_modified.asUInt.orR
  vPipeREQ.io.tshr_tag_modified := tag_modified
  vPipeREQ.io.tbuf_modified := tshr_buffer_modified
  vPipeREQ.io.tbuf_data0_valid := tshr_buffer_halfWritten_0_q || tshr_buffer_fullModified_q || vPipeREQ.io.ds_rd_done
  vPipeREQ.io.tbuf_data2_valid := tshr_buffer_halfWritten_2_q || tshr_buffer_fullModified_q || vPipeREQ.io.ds_rd_done

  meta_write_REQ_mask := vPipeREQ.io.tshr_meta_write_en
  meta_write_REQ_meta := vPipeREQ.io.tshr_meta_write_meta
  tag_write_REQ_mask := vPipeREQ.io.tshr_tag_write_en

  meta_drop := vPipeREQ.io.dir_wb_cancel
  tshr_buffer_drop := vPipeREQ.io.ds_wb_cancel || vPipeSNP.io.ds_wb_cancel

  io.toPCreditPool := vPipeREQ.io.toPCreditPool
  vPipeREQ.io.fromPCreditPool := io.fromPCreditPool

  io.toClientTableREQ := vPipeREQ.io.toClientTable
  vPipeREQ.io.fromClientTable := io.fromClientTableREQ

  io.peer_unlock_dir := vPipeREQ.io.peer_unlock_dir
  io.peer_unlock_ds := vPipeREQ.io.peer_unlock_ds

  vPipeREQ.io.self_unlock_dir := io.self_unlock_dir
  vPipeREQ.io.self_unlock_dir_tshrId := io.self_unlock_dir_tshrId
  vPipeREQ.io.self_unlock_ds := io.self_unlock_ds

  io.peer_unlock_ack := vPipeREQ.io.peer_unlock_ack
  io.peer_unlock_ack_tshrId := vPipeREQ.io.peer_unlock_ack_tshrId
  vPipeREQ.io.self_unlock_dir_ack := io.self_unlock_dir_ack

  vPipeREQ.io.L1EVT_active := vPipeEVT.io.EVT_active
  vPipeREQ.io.L1EVT_data_pending := vPipeEVT.io.EVT_data_pending

  // connections between TX channels and TSHR local modules
  io.DnTXREQ <> vPipeREQ.io.DnTXREQ

  io.UpTXSNP <> snoopAgent.io.txSnp

  // Same FastArbiter and ordering as fastArb. Expose the local choice so
  // release eligibility can be prepared before slice-wide response ready.
  val UpTXRSP_arb = Module(new FastArbiter(chiselTypeOf(io.UpTXRSP.bits), 2))
  UpTXRSP_arb.io.in(0) <> vPipeEVT.io.UpTXRSP
  UpTXRSP_arb.io.in(1) <> vPipeREQ.io.UpTXRSP
  io.UpTXRSP <> UpTXRSP_arb.io.out

  io.UpTXDAT_prepare.foreach(_ := vPipeREQ.io.UpTXDAT_prepare && !txdat_protect)
  io.UpTXDAT_launch.foreach(_ := false.B)
  io.UpTXDAT_pair.foreach(_ := vPipeREQ.io.UpTXDAT_pair)
  io.UpTXDAT_direct.foreach(_ := false.B)
  io.UpTXDAT <> vPipeREQ.io.UpTXDAT
  io.UpTXDAT_lower.foreach(_ := tshr_buffer_0)
  io.UpTXDAT_upper.foreach(_ := tshr_buffer_2)
  io.UpTXDAT.bits.Data := Mux(io.UpTXDAT.bits.DataID === 0.U, tshr_buffer_0, tshr_buffer_2)

  fastArb(Seq(vPipeSNP.io.DnTXRSP, vPipeREQ.io.DnTXRSP), io.DnTXRSP, Some("DnTXRSP"))

  fastArb(Seq(vPipeSNP.io.DnTXDAT, vPipeREQ.io.DnTXDAT), io.DnTXDAT, Some("DnTXDAT"))
  val dataBeat = Mux(io.DnTXDAT.bits.DataID.get === 0.U, tshr_buffer_0, tshr_buffer_2)
  io.DnTXDAT.bits.Data.get := VecInit(
    (0 until paramCHI.datBEWidth).map { byteIndex =>
      Mux(
        io.DnTXDAT.bits.BE.get(byteIndex),
        dataBeat(byteIndex * 8 + 7, byteIndex * 8),
        0.U(8.W))
    }
  ).asUInt

  io.UpTXEVB <> vPipeREQ.io.UpTXEVB

  // ----------------------------------------------------------------

  // Directory Proxy
  val proxyDir = Module(new L2TSHRDirectoryProxy(tshrId))

  proxyDir.io.tshrId := io.consts.tshrId

  io.toDir := proxyDir.io.toDir
  proxyDir.io.fromDir := io.fromDir

  proxyDir.io.tshr_valid := tshr_valid
  proxyDir.io.tshr_paddr := tshr_paddr

  proxyDir.io.tshr_alloc := tshr_alloc
  proxyDir.io.tshr_reuse := tshr_reuse
  proxyDir.io.tshr_inactive := tshr_inactive
  proxyDir.io.tshr_inactivate := tshr_inactivate
  proxyDir.io.tshr_dealloc := tshr_dealloc

  // A read accepted at allocation goes straight to PostArb. All other
  // entries retain the normal PreArb path, including reuse after an EVT.
  proxyDir.io.read_arbed := io.earlyDirReadAccepted.getOrElse(false.B)
  proxyDir.io.read_en := tshr_enter_dirRead

  proxyDir.io.meta := meta
  proxyDir.io.meta_way := meta.way
  proxyDir.io.meta_modify := meta_modify
  // Split early write intent by whether the write depends on UpTXRSP grant.
  // REQ intent and fixed EVT/SNP writes block release without waiting for the
  // response arbiter; only EVT's grant-dependent intent uses the chosen port
  // and response readiness. A new transaction must use the matching intent
  // class, or lock release can precede its metadata update.
  val fixed_change = !meta_drop && ((local_peer_writes &&
    (vPipeEVT.io.repl_lock_meta_write_fixed || meta_write_SNP_mask.asUInt.orR)) || vPipeREQ.io.release_meta_when_quiet)
  val response_change = !meta_drop && local_peer_writes &&
    vPipeEVT.io.repl_lock_meta_write_on_grant && UpTXRSP_arb.io.chosenOH(0)
  proxyDir.io.release_meta_fixed := fixed_change
  proxyDir.io.release_meta_on_ready := response_change
  proxyDir.io.response_ready := io.UpTXRSP.ready
  when (!snoopAgent.io.snoop_active) {
    assert(!meta_write_SA_mask.asUInt.orR)
    assert(vPipeREQ.io.release_meta_when_quiet === req_meta_modify)
  }
  assert((snoopAgent.io.snoop_active || meta_modify) ===
    (snoopAgent.io.snoop_active || fixed_change || (response_change && io.UpTXRSP.ready)))
  proxyDir.io.meta_modified := meta_modified
  proxyDir.io.tag_modify := tag_modify
  proxyDir.io.tag_modified := tag_modified

  rbeEVT.io.directoryReadDone := proxyDir.io.rd_done
  rbeSNP.io.directoryReadDone := proxyDir.io.rd_done
  rbeEVB.io.directoryReadDone := proxyDir.io.rd_done
  rbeREQ.io.directoryReadDone := (if (paramL2.hitFastPathDirRespFlow) proxyDir.io.rd_done_flow
                                  else                               proxyDir.io.rd_done)
  vPipeREQ.io.dir_rd_done := proxyDir.io.rd_done
  assert(rbeEVB.io.out.valid === (rbeEVB.io.outBeforeDirectory && proxyDir.io.rd_done),
    "EVB preparation must differ from admission only by Directory completion")

  proxyDir.io.repl_lock_candidate := vPipeREQ.io.repl_lock_candidate
  proxyDir.io.repl_lock_req := vPipeREQ.io.repl_lock_req
  proxyDir.io.repl_lock_way := vPipeREQ.io.repl_lock_way
  proxyDir.io.repl_lock_held_oh := vPipeREQ.io.repl_lock_held_oh
  // Capture the same flowable way as the REQ decision. This unqualified
  // copy feeds only the victim mask; release still uses the held way.
  proxyDir.io.repl_lock_s4_oh := RegNext(UIntToOH(dirResult_flowable.way, paramL2.ways))
  vPipeREQ.io.repl_lock_conflict := proxyDir.io.repl_lock_conflict
  proxyDir.io.repl_lock_release := vPipeREQ.io.repl_lock_release

  proxyDir.io.wb_aux := vPipeREQ.io.dir_wb_aux

  meta_commit_valid := proxyDir.io.wb_accept

  meta_valid := proxyDir.io.rd_done
  // A single DirRd response per TSHR life. Capture the hit even if the
  // normal arbiter or this tracker is occupied. Retire only after admission.
  val repl_hit_update = io.replacement.repl_hit_update
  val repl_hit_update_pending = RegInit(false.B)
  val repl_hit_update_payload = Reg(chiselTypeOf(repl_hit_update.bits))
  val repl_hit_update_en = io.fromDir.DirRdResp && io.fromDir.TSHRID === io.consts.tshrId &&
    io.fromDir.META.hit && rrip_update
  when (repl_hit_update_en) {
    assert(!repl_hit_update_pending)
    repl_hit_update_pending := true.B
    repl_hit_update_payload := 0.U.asTypeOf(repl_hit_update_payload)
    repl_hit_update_payload.DirRd := true.B
    repl_hit_update_payload.set := tshr_paddr(offsetBits + setBits - 1, offsetBits)
    repl_hit_update_payload.wayOH := UIntToOH(io.fromDir.META.way, paramL2.ways)
  }
  repl_hit_update.valid := repl_hit_update_pending
  repl_hit_update.bits := repl_hit_update_payload
  when (repl_hit_update.fire) { repl_hit_update_pending := false.B }

  // Capture the pre-edge local view while the ordinary EVT mask clears
  // prefetch. The masked DirWb is independent of policy admission or drops.
  val evtRelease = vPipeEVT.io.release
  when (evtRelease.valid) {
    assert(meta_write_EVT_mask.prefetch && !meta_write_EVT_meta.prefetch)
    // WayValid Evict may never read the Directory. Do not use a previous
    // lifetime's way for its partial write, or mark all metadata valid.
    when (!meta_valid && local_peer_writes) { meta.way := evtRelease.bits }
  }
  val repl_release_update = io.replacement.repl_release_update
  val repl_release_update_payload = Reg(chiselTypeOf(repl_release_update.bits))
  val repl_release_update_pending = RegInit(false.B)
  val repl_release_update_wait = RegInit(false.B)
  val repl_release_update_idle = !repl_release_update_pending && !repl_release_update_wait
  when (evtRelease.valid && paramL2.enableDRRIPReleaseUpdate.B) {
    assert(repl_release_update_idle, "EVT release overwritten before completion")
    repl_release_update_pending := true.B
    repl_release_update_payload := 0.U.asTypeOf(repl_release_update_payload)
    repl_release_update_payload.DirRel := true.B
    repl_release_update_payload.set := tshr_paddr(offsetBits + setBits - 1, offsetBits)
    repl_release_update_payload.wayOH := UIntToOH(evtRelease.bits, paramL2.ways)
    repl_release_update_payload.localValid := meta_valid || meta_modified.prefetch
    repl_release_update_payload.prefetch := meta.prefetch
    repl_release_update_payload.wOnly := true.B
  }
  repl_release_update.valid := repl_release_update_pending
  repl_release_update.bits := repl_release_update_payload
  when (repl_release_update.fire) {
    repl_release_update_pending := false.B
    // In direct mode the selected handshake disposes of the hint. There
    // is no later completion, even if the tracker accepted the update.
    repl_release_update_wait := !paramL2.enableReplUpdateDirectFire.B
  }
  when (io.replacement.repl_release_update_done) {
    assert(repl_release_update_wait && !paramL2.enableReplUpdateDirectFire.B, "Unexpected release completion")
    repl_release_update_wait := false.B
  }
  assert(!(repl_release_update_pending && repl_release_update_wait))
  // The proxy may still report Done while a deferred prefetch metadata update is pending.
  tshr_wb_done_dir := proxyDir.io.wb_done && repl_release_update_idle &&
    !repl_hit_update_pending && !meta_modified.prefetchMeta
  rbeEVT.io.blockFromTSHR := !repl_release_update_idle
  XSPerfAccumulate(s"L2TSHR_${tshrId}_release_pending", repl_release_update_pending)
  XSPerfAccumulate(s"L2TSHR_${tshrId}_release_wait", repl_release_update_wait)
  XSPerfAccumulate(s"L2TSHR_${tshrId}_hit_pending", repl_hit_update_pending)
  when (tshr_dealloc) {
    assert(!repl_hit_update_en && !evtRelease.valid && !io.replacement.req.rd.valid && !victim.valid)
  }

  // Data Storage Proxy
  val proxyDS = Module(new L2TSHRDataStorageProxy(tshrId))

  proxyDS.io.tshrId := io.consts.tshrId

  proxyDS.io.fromDir := io.fromDir

  io.toDS := proxyDS.io.toDS
  proxyDS.io.fromDS := io.fromDS

  proxyDS.io.tshr_valid := tshr_valid
  proxyDS.io.tshr_paddr := tshr_paddr

  proxyDS.io.meta_valid := meta_valid
  proxyDS.io.meta_way := meta.way
  proxyDS.io.meta_state := meta.state

  proxyDS.io.tbuf_wen_last := tshr_buffer_wen_last
  proxyDS.io.tbuf_modified := tshr_buffer_modified
  proxyDS.io.tbuf_data_0 := tshr_buffer_0
  proxyDS.io.tbuf_data_2 := tshr_buffer_2

  proxyDS.io.tshr_inactive := tshr_inactive
  proxyDS.io.tshr_inactivate := tshr_inactivate
  proxyDS.io.tshr_dealloc := tshr_dealloc

  // REQ submits its own snoop intent even on a no-client hit. Exclude
  // prior activity and simultaneous external snoops, but still wait for SnpNone.
  val snoop_active_ds_q = RegNext(snoopAgent.io.snoop_active, false.B)

  // Classify once at allocation for both early DS admission and hinting.
  // Any merge or reuse before the REQ issues disqualifies this lifetime.
  val fresh_read_shared = RegInit(false.B)
  val fresh_read_unique = RegInit(false.B)
  when (tshr_enter) {
    val fresh_req = io.fromAlloc.alloc.REQ && !tshr_enter_EVT && !tshr_enter_SNP && !tshr_enter_EVB
    fresh_read_shared := fresh_req && io.UpRXREQ.Opcode === ReadShared.U
    fresh_read_unique := fresh_req && io.UpRXREQ.Opcode === ReadUnique.U && io.UpRXREQ.ExpCompData
  }
  val local_read = rbeREQ.io.out.fire && !tshr_enter && proxyDS.io.rd_idle &&
    !tshr_buffer_modified && !proxyDS.io.RXDAT_fire && !snoop_active_ds_q &&
    !snoopAgent.io.uopFromSNP.valid && !vPipeEVT.io.EVT_active

  io.earlyDSReadEligible.foreach { eligible =>
    eligible := (fresh_read_shared || fresh_read_unique) && io.fromDir.DirRdResp && local_read
    io.earlyDSReadNeedsUnique.get := fresh_read_unique && io.fromDir.DirRdResp
    early_ds_read_accepted := eligible && io.earlyDSReadReady.get
    proxyDS.io.earlyReadAccepted.get := early_ds_read_accepted
    when (early_ds_read_accepted) {
      assert(vPipeREQ.io.ds_rd_en && !vPipeREQ.io.ds_rd_cancel)
      assert(io.fromDir.META.hit && !io.fromDir.META.clients.asUInt.orR)
      assert(!tshr_dealloc)
      assert(rbeREQ.io.out.bits.req.Opcode === ReadShared.U ||
        (rbeREQ.io.out.bits.req.Opcode === ReadUnique.U && rbeREQ.io.out.bits.req.ExpCompData &&
         MetaState.atLeastU(io.fromDir.META.state)))
    }
  }

  if (paramL2.enableL1Hint) {
    // A client-free hit must already have the required permission. A busy
    // DS may defer the grant, but the line still qualifies for a precise hint.
    val txdat_satisfied = (fresh_read_shared && MetaState.atLeastS(dirResult_flowable.state)) ||
                          (fresh_read_unique && MetaState.atLeastU(dirResult_flowable.state))
    val txdat_start = local_read && txdat_satisfied && dirResult_flowable.hit &&
      !dirResult_flowable.clients.asUInt.orR && vPipeREQ.io.ds_rd_en
    val txdat_direct = RegInit(false.B)
    val txdat_granted = RegInit(false.B)
    val txdat_no_snoop = RegInit(false.B)
    val txdat_grant = io.fromDS.DSBufRdArbComp || early_ds_read_accepted
    val txdat_done = io.UpTXDAT.fire && io.UpTXDAT.bits.DataID === 1.U
    when (txdat_start) {
      txdat_direct := true.B
      txdat_granted := txdat_grant
      txdat_no_snoop := false.B
    }.elsewhen (txdat_done) {
      txdat_direct := false.B
      txdat_granted := false.B
      txdat_no_snoop := false.B
    }.elsewhen (txdat_direct) {
      when (txdat_grant) { txdat_granted := true.B }
      when (snoopAgent.io.fromSAForREQ.SnpNone) { txdat_no_snoop := true.B }
    }
    txdat_protect := txdat_direct
    val txdat_confirmed = txdat_no_snoop || snoopAgent.io.fromSAForREQ.SnpNone
    val txdat_ready = if (paramL2.hitFastPathDsRespFlow && paramL2.hitFastPathDsRespIssue) {
      txdat_granted && txdat_confirmed
    } else vPipeREQ.io.UpTXDAT_pair
    io.UpTXDAT_direct.get := txdat_direct && txdat_ready
    io.UpTXDAT_launch.get := RegNext(txdat_grant, false.B)
    when (txdat_direct) {
      assert(!tshr_dealloc && !vPipeREQ.io.ds_rd_cancel)
      assert(!tshr_buffer_wen_RXDAT_0 && !tshr_buffer_wen_RXDAT_2)
      when (io.fromDS.DSBufRdResp) { assert(tshr_buffer_wen_DS) }
      when (vPipeREQ.io.UpTXDAT_pair) { assert(txdat_confirmed && txdat_granted) }
    }
  }

  proxyDS.io.ds_read_ahead_en := false.B // TODO: S0 Data Storage Ahead Read from TSHRCtrl
  proxyDS.io.ds_read_ahead_way := 0.U // TODO: S0 Data Storage Ahead Read from TSHRCtrl
  proxyDS.io.ds_read_ahead_arbed := false.B // TODO: S0 Data Storage Ahead Read from TSHRCtrl

  proxyDS.io.ds_read_rbeEVT_en := false.B // TODO: Decode and decide with DirResult in L2TSHR/L2RBEDSRead
  proxyDS.io.ds_read_rbeSNP_en := false.B // TODO: Decode and decide with DirResult in L2TSHR/L2RBEDSRead
  proxyDS.io.ds_read_rbeREQ_en := false.B // TODO: Decode and decide with DirResult in L2TSHR/L2RBEDSRead

  proxyDS.io.ds_read_vPipeEVT_en := false.B // EVT vPipe never reads DS
  proxyDS.io.ds_read_vPipeSNP_en := vPipeSNP.io.ds_read_en
  proxyDS.io.ds_read_vPipeREQ_en := vPipeREQ.io.ds_rd_en
  proxyDS.io.ds_read_aux_en := false.B

  proxyDS.io.ds_read_EVT_cancel := false.B
  proxyDS.io.ds_read_SNP_cancel := false.B
  proxyDS.io.ds_read_REQ_cancel := vPipeREQ.io.ds_rd_cancel

  vPipeSNP.io.ds_read_done := proxyDS.io.rd_done
  // (hitFastPathDsRespFlow): the REQ vPipe ends its DS wait on the
  // combinational DSBufRdResp pulse instead of the registered Done state.
  vPipeREQ.io.ds_rd_done := (if (paramL2.hitFastPathDsRespFlow) proxyDS.io.rd_done_flow
                             else                               proxyDS.io.rd_done)

  tshr_buffer_commit := proxyDS.io.wb_accept

  tshr_wb_done_ds := proxyDS.io.wb_done

  proxyDS.io.RXDAT_fire := (io.UpRXDAT.fire && !drop_clean_snp_data) || io.DnRXDAT.fire


  // 'wb_locked' refuses Directory Write & Data Storage Write on write-ready state
  // 'wb_cancel' drops non-arbiterated Directory Write & Data Storage write
  proxyDir.io.wb_locked := vPipeREQ.io.dir_wb_locked
  proxyDir.io.snoop_active := snoopAgent.io.snoop_active

  // FUNCFIX-DS-PENDING-WB-P2-STABILITY: terminate live data-owner cones
  // at DS-local registers before they can affect WB arbitration.
  val evt_data_pending_ds_q = RegNext(vPipeEVT.io.EVT_data_pending_flow, false.B)

  proxyDS.io.wb_locked := vPipeREQ.io.ds_wb_locked || evt_data_pending_ds_q || snoop_active_ds_q

  assert(!(vPipeEVT.io.EVT_data_pending && proxyDS.io.toDS.DSBufWb),
    "DS write arbitration enabled while EVT write data is pending")
  assert(!(evt_data_pending_ds_q && proxyDS.io.toDS.DSBufWb),
    "DS write arbitration enabled while registered EVT write data is pending")
  assert(!(snoop_active_ds_q && proxyDS.io.toDS.DSBufWb),
    "DS write arbitration enabled while registered snoop activity is pending")

  vPipeREQ.io.dir_wb_accept := proxyDir.io.wb_accept
  vPipeREQ.io.dir_repl_lock_release := proxyDir.io.toDir.REPL_LOCK_RELEASE
  vPipeREQ.io.dir_wb_done := proxyDir.io.wb_done

  proxyDir.io.wb_cancel := vPipeREQ.io.dir_wb_cancel
  proxyDS.io.wb_cancel := vPipeREQ.io.ds_wb_cancel || vPipeSNP.io.ds_wb_cancel
  
  proxyDS.io.wb_aux := vPipeREQ.io.ds_wb_aux
}
