package oceanus.l2

import chisel3._
import chisel3.util._
import oceanus.l2.tshr._
import oceanus.chi._
import oceanus.chi.bundle._
import oceanus.compactchi._
import org.chipsalliance.cde.config.Parameters

class L2EVBAdmission(val config: L2TSHRAllocConfig)(implicit val p: Parameters) extends Module with HasL2Params {
  private val depth = paramL2.evbAdmissionDepth
  private val n = paramL2.mshrSize

  class OtherChannels(implicit val p: Parameters) extends Bundle with HasL2Params {
    val RXEVT = Flipped(Decoupled(new FlitEVT))
    val RXSNP = Flipped(Decoupled(new CHIBundleSNP))
    val RXREQ = Flipped(Decoupled(new FlitREQ))
  }

  val io = IO(new Bundle {
    val in = Vec(n, Flipped(Decoupled(new L2VPipeREQ.FlitEVB)))
    val fromTSHR = Flipped(Vec(n, Valid(new L2TSHRAlloc.PathFromTSHR)))
    val fromTSHRCtrl = new OtherChannels
    val toTSHR = Output(Vec(n, new L2TSHRAlloc.PathToTSHR))
    val evbCommit = Output(Vec(n, Bool()))
    val evbEject = Output(Vec(n, Bool()))
    val EVB = Output(new L2VPipeREQ.FlitEVB)

    val arbiterReady = Output(Bool())
    val arbiterChosenOH = Output(UInt(n.W))
    val arbiterFire = Output(Bool())
    val allocValid = Output(Bool())
    val allocReady = Output(Bool())
    val allocFire = Output(Bool())
    val allocAddr = Output(UInt(paramL2.physicalAddrWidth.W))
    val allocTshrId = Output(UInt(mshrIndexWidth.W))
    val toTSHRAllocEVB = Output(Vec(n, Bool()))
    val toTSHRReuseEVB = Output(Vec(n, Bool()))
    val entryValidsOut = Output(Vec(depth, Bool()))
  })

  private val tshrAlloc = Module(new L2TSHRAlloc(config))
  tshrAlloc.io.fromTSHR <> io.fromTSHR
  tshrAlloc.io.fromTSHRCtrl.RXEVT <> io.fromTSHRCtrl.RXEVT
  tshrAlloc.io.fromTSHRCtrl.RXSNP <> io.fromTSHRCtrl.RXSNP
  tshrAlloc.io.fromTSHRCtrl.RXREQ <> io.fromTSHRCtrl.RXREQ

  private val upstream = Module(new HierarchicalFastArbiter(new L2VPipeREQ.FlitEVB, n,
    groupSize = 8, rotateOnBlock = false))
  upstream.io.in <> io.in

  private val entries = Reg(Vec(depth, new L2VPipeREQ.FlitEVB))
  private val entryValids = RegInit(VecInit(Seq.fill(depth)(false.B)))
  private val ejectIndex = RegInit(0.U(log2Ceil(depth).W))

  upstream.io.out.ready := !entryValids.asUInt.andR
  private val freeIndex = PriorityEncoder((~entryValids.asUInt).asBools)
  when(upstream.io.out.fire) {
    entries(freeIndex) := upstream.io.out.bits
    entryValids(freeIndex) := true.B
  }

  private val service = Module(new HierarchicalFastArbiter(UInt(1.W), depth,
    groupSize = math.min(8, depth), rotateOnBlock = false))

  for (i <- 0 until depth) {
    tshrAlloc.io.fromTSHRCtrl.evbQueryValid(i) := entryValids(i)
    tshrAlloc.io.fromTSHRCtrl.evbQueryPaddr(i) := entries(i).Addr
    service.io.in(i).valid := entryValids(i) && tshrAlloc.io.fromTSHRCtrl.evbQueryReady(i)
    service.io.in(i).bits := 0.U
  }
  service.io.out.ready := true.B

  io.EVB := Mux1H(service.io.chosenOH, entries)
  tshrAlloc.io.fromTSHRCtrl.RXEVB.valid := service.io.out.valid
  tshrAlloc.io.fromTSHRCtrl.RXEVB.bits := io.EVB

  private val eject = entryValids.asUInt.andR && !service.io.out.valid
  when(eject) {
    entryValids(ejectIndex) := false.B
    ejectIndex := ejectIndex + 1.U
  }
  entryValids.zipWithIndex.foreach { case (_, slot) =>
    when(service.io.out.fire && service.io.chosenOH(slot)) {
      entryValids(slot) := false.B
    }
  }

  for (i <- 0 until n) {
    io.toTSHR(i) := tshrAlloc.io.toTSHR(i)
    io.evbCommit(i) := tshrAlloc.io.fromTSHRCtrl.RXEVB.fire &&
      (tshrAlloc.io.fromTSHRCtrl.RXEVB.bits.TshrId === i.U)
    io.evbEject(i) := eject && (entries(ejectIndex).TshrId === i.U)
    io.toTSHRAllocEVB(i) := tshrAlloc.io.toTSHR(i).alloc.EVB
    io.toTSHRReuseEVB(i) := tshrAlloc.io.toTSHR(i).reuse.EVB
  }

  io.arbiterReady := upstream.io.out.ready
  io.arbiterChosenOH := upstream.io.chosenOH
  io.arbiterFire := upstream.io.out.fire
  io.allocValid := tshrAlloc.io.fromTSHRCtrl.RXEVB.valid
  io.allocReady := tshrAlloc.io.fromTSHRCtrl.RXEVB.ready
  io.allocFire := tshrAlloc.io.fromTSHRCtrl.RXEVB.fire
  io.allocAddr := tshrAlloc.io.fromTSHRCtrl.RXEVB.bits.Addr
  io.allocTshrId := tshrAlloc.io.fromTSHRCtrl.RXEVB.bits.TshrId
  io.entryValidsOut := entryValids

  when(service.io.out.valid) {
    assert(tshrAlloc.io.fromTSHRCtrl.RXEVB.ready,
      "EVB admission selected an ineligible entry")
  }
}
