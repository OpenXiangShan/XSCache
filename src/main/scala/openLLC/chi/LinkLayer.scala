/** *************************************************************************************
  * Copyright (c) 2020-2021 Institute of Computing Technology, Chinese Academy of Sciences
  * Copyright (c) 2020-2021 Peng Cheng Laboratory
  *
  * XiangShan is licensed under Mulan PSL v2.
  * You can use this software according to the terms and conditions of the Mulan PSL v2.
  * You may obtain a copy of Mulan PSL v2 at:
  * http://license.coscl.org.cn/MulanPSL2
  *
  * THIS SOFTWARE IS PROVIDED ON AN "AS IS" BASIS, WITHOUT WARRANTIES OF ANY KIND,
  * EITHER EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO NON-INFRINGEMENT,
  * MERCHANTABILITY OR FIT FOR A PARTICULAR PURPOSE.
  *
  * See the Mulan PSL v2 for more details.
  * *************************************************************************************
  */

package xscache.openLLC

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import xscache.chi._
import xscache.prism.{PrismChiFlit, PrismLinkRecord}

class DownwardsNoSnpLinkIO(implicit p: Parameters) extends Bundle with HasLinkSwitch {
  val req = ChannelIO(new CHIREQ)
  val dat = ChannelIO(new CHIDAT)
}

class UpwardsNoSnpLinkIO(implicit p: Parameters) extends Bundle with HasLinkSwitch {
  val rsp = ChannelIO(new CHIRSP)
  val dat = ChannelIO(new CHIDAT)
}

class NoSnpPortIO(implicit p: Parameters) extends Bundle with HasPortSwitch {
  val tx = new DownwardsNoSnpLinkIO
  val rx = Flipped(new UpwardsNoSnpLinkIO)

  def connect(e: PortIO): Unit = {
    e.tx.req <> this.tx.req
    e.tx.dat <> this.tx.dat
    e.tx.rsp <> DontCare
    e.tx.linkactivereq <> this.tx.linkactivereq
    e.rx.snp <> DontCare
    e.rx.linkactiveack <> this.rx.linkactiveack
    e.txsactive <> this.txsactive
    e.syscoreq <> DontCare
    e.syscoack <> DontCare

    this.tx.linkactiveack <> e.tx.linkactiveack
    this.rx.rsp <> e.rx.rsp
    this.rx.dat <> e.rx.dat
    this.rx.linkactivereq <> e.rx.linkactivereq
    this.rxsactive <> e.rxsactive
  }
}

class RNLinkMonitor(implicit p: Parameters) extends LLCModule {
  private val maxLCreditNum = 15

  val io = IO(new Bundle() {
    val in = new DecoupledPortIO()
    val out = Flipped(new PortIO)
    val entranceID = Input(UInt(NODEID_WIDTH.W))
    val nodeID = Input(UInt(NODEID_WIDTH.W))
    val prismIn = cacheParams.prism.map(_ => Flipped(Valid(new PrismLinkRecord)))
    val prismOut = cacheParams.prism.map(_ => Output(new PrismLinkRecord))
  })

  val txOut = io.out.rx
  val rxOut = io.out.tx
  val txIn = io.in.rx
  val rxIn = io.in.tx
  val txsactive = io.out.rxsactive

  val txState = RegInit(LinkStates.STOP)
  val rxState = RegInit(LinkStates.STOP)

  // Record the upstream request node's ID
  val requestFlit = if (cacheParams.prism.nonEmpty) PrismChiFlit.unpack(rxOut.req.flit, new CHIREQ)
    else rxOut.req.flit.asTypeOf(new CHIREQ)
  val rnID = RegEnable(requestFlit.srcID,
    0.U(NODEID_WIDTH.W), rxOut.req.flitv)

  Seq(txState, rxState).zip(MixedVecInit(Seq(txOut, rxOut))).foreach { case (state, link) =>
    state := MuxLookup(Cat(link.linkactivereq, link.linkactiveack), LinkStates.STOP)(Seq(
      Cat(true.B, false.B) -> LinkStates.ACTIVATE,
      Cat(true.B, true.B) -> LinkStates.RUN,
      Cat(false.B, true.B) -> LinkStates.DEACTIVATE,
      Cat(false.B, false.B) -> LinkStates.STOP
    ))
  }

  /* IO assignment */
  val rxreqDeact, rxrspDeact, rxdatDeact = Wire(Bool())
  val rxDeact = rxreqDeact && rxrspDeact && rxdatDeact
  Decoupled2LCredit(setSrcID(txIn.snp, io.nodeID), txOut.snp, LinkState(txState), Some("txsnp"))
  Decoupled2LCredit(setTgtID(setSrcID(txIn.rsp, io.nodeID), rnID.asUInt), txOut.rsp, LinkState(txState), Some("txrsp"))
  Decoupled2LCredit(setTgtID(setSrcID(txIn.dat, io.nodeID), rnID.asUInt), txOut.dat, LinkState(txState), Some("txdat"))
  if (cacheParams.prism.nonEmpty) {
    val request = Module(new LCredit2Decoupled(new CHIREQ, maxLCreditNum,
      sidebandBits = (new PrismLinkRecord).getWidth))
    request.io.in <> rxOut.req
    rxIn.req <> request.io.out
    request.io.state := LinkState(rxState)
    rxreqDeact := request.io.reclaimLCredit
    request.io.sidebandIn.get := io.prismIn.get.bits.asUInt
    io.prismOut.get := request.io.sidebandOut.get.asTypeOf(new PrismLinkRecord)
    when(rxOut.req.flitv && requestFlit.opcode =/= 0.U) {
      assert(io.prismIn.get.valid)
      val flit = requestFlit
      assert(io.prismIn.get.bits.address === flit.addr)
      assert(io.prismIn.get.bits.transaction === flit.txnID)
      assert(io.prismIn.get.bits.source === flit.srcID)
    }
  } else {
    LCredit2Decoupled(setSrcID(setTgtID(rxOut.req, new CHIREQ(), rxOut.req.flit.asTypeOf(new CHIREQ()).srcID),
        new CHIREQ(), io.entranceID), rxIn.req, LinkState(rxState), rxreqDeact, Some("rxreq"), maxLCreditNum)
  }
  LCredit2Decoupled(setSrcID(rxOut.rsp, new CHIRSP(), io.entranceID), rxIn.rsp,
    LinkState(rxState), rxrspDeact, Some("rxrsp"), maxLCreditNum)
  LCredit2Decoupled(setSrcID(rxOut.dat, new CHIRSP(), io.entranceID), rxIn.dat,
    LinkState(rxState), rxdatDeact, Some("rxdat"), maxLCreditNum)

  txsactive := true.B
  txOut.linkactivereq := !reset.asBool
  rxOut.linkactiveack := RegNext(rxOut.linkactivereq) || !rxDeact

  io.out.syscoack := RegNext(io.out.syscoreq)

  dontTouch(io.out)

  def setSrcID[T <: Bundle](in: DecoupledIO[T], srcID: UInt): DecoupledIO[T] = {
    val out = Wire(in.cloneType)
    out <> in
    out.bits.elements.filter(_._1 == "srcID").head._2 := srcID
    out
  }

  def setSrcID[T <: Bundle](in: ChannelIO[T], gen: T, srcID: UInt): ChannelIO[T] = {
    val out = Wire(in.cloneType)
    out <> in
    // FIXME: this line has no effect
    // out.flit.asTypeOf(gen).elements.filter(_._1 == "srcID").head._2 := srcID
    out
  }

  def setTgtID[T <: Bundle](in: DecoupledIO[T], tgtID: UInt): DecoupledIO[T] = {
    val out = Wire(in.cloneType)
    out <> in
    out.bits.elements.filter(_._1 == "tgtID").head._2 := tgtID
    out
  }

  def setTgtID[T <: Bundle](in: ChannelIO[T], gen: T, tgtID: UInt): ChannelIO[T] = {
    val out = Wire(in.cloneType)
    out <> in
    // FIXME: this line has no effect
    // out.flit.asTypeOf(gen).elements.filter(_._1 == "tgtID").head._2 := tgtID
    out
  }
}

class SNLinkMonitor(implicit p: Parameters) extends LLCModule with HasCHIOpcodes {
  private val maxLCreditNum = 15

  val io = IO(new Bundle() {
    val in = Flipped(new DecoupledNoSnpPortIO())
    val out = new NoSnpPortIO()
    val nodeID = Input(UInt(NODEID_WIDTH.W))
  })

  def reqFromMMIO(req: CHIREQ): Bool = req.txnID(TXNID_WIDTH - 1)
  def datFromMMIO(dat: CHIDAT): Bool = dat.opcode === NonCopyBackWrData

  val txState = RegInit(LinkStates.STOP)
  val rxState = RegInit(LinkStates.STOP)

  Seq(txState, rxState).zip(MixedVecInit(Seq(io.out.tx, io.out.rx))).foreach { case (state, link) =>
    state := MuxLookup(Cat(link.linkactivereq, link.linkactiveack), LinkStates.STOP)(Seq(
      Cat(true.B, false.B) -> LinkStates.ACTIVATE,
      Cat(true.B, true.B) -> LinkStates.RUN,
      Cat(false.B, true.B) -> LinkStates.DEACTIVATE,
      Cat(false.B, false.B) -> LinkStates.STOP
    ))
  }

  /* IO assignment */
  val rxrspDeact, rxdatDeact = Wire(Bool())
  val rxDeact = rxrspDeact && rxdatDeact
  Decoupled2LCredit(setSrcID(io.in.tx.req, Mux(reqFromMMIO(io.in.tx.req.bits), io.in.tx.req.bits.srcID, io.nodeID)),
    io.out.tx.req, LinkState(txState), Some("txreq"))
  Decoupled2LCredit(setSrcID(io.in.tx.dat, Mux(datFromMMIO(io.in.tx.dat.bits), io.in.tx.dat.bits.srcID, io.nodeID)),
    io.out.tx.dat, LinkState(txState), Some("txdat"))
  LCredit2Decoupled(io.out.rx.rsp, io.in.rx.rsp, LinkState(rxState), rxrspDeact, Some("rxrsp"), maxLCreditNum)
  LCredit2Decoupled(io.out.rx.dat, io.in.rx.dat, LinkState(rxState), rxdatDeact, Some("rxdat"), maxLCreditNum)

  io.out.txsactive := true.B
  io.out.tx.linkactivereq := !reset.asBool
  io.out.rx.linkactiveack := RegNext(io.out.rx.linkactivereq) || !rxDeact

  dontTouch(io.out)

  def setSrcID[T <: Bundle](in: DecoupledIO[T], srcID: UInt = 0.U): DecoupledIO[T] = {
    val out = Wire(in.cloneType)
    out <> in
    out.bits.elements.filter(_._1 == "srcID").head._2 := srcID
    out
  }
}

class TransmitterLinkMonitor(sidebandBits: Int = 0)(implicit p: Parameters) extends LLCModule with HasCHIMsgParameters {
  private val maxLCreditNum = 15
  val io = IO(new Bundle() {
    val in = Flipped(new DecoupledPortIO())
    val out = new PortIO
    val sidebandIn = Option.when(sidebandBits > 0)(Input(UInt(sidebandBits.W)))
    val sidebandOut = Option.when(sidebandBits > 0)(Output(UInt(sidebandBits.W)))
  })

  val txState = RegInit(LinkStates.STOP)
  val rxState = RegInit(LinkStates.STOP)

  Seq(txState, rxState).zip(MixedVecInit(Seq(io.out.tx, io.out.rx))).foreach { case (state, link) =>
    state := MuxLookup(Cat(link.linkactivereq, link.linkactiveack), LinkStates.STOP)(Seq(
      Cat(true.B, false.B) -> LinkStates.ACTIVATE,
      Cat(true.B, true.B) -> LinkStates.RUN,
      Cat(false.B, true.B) -> LinkStates.DEACTIVATE,
      Cat(false.B, false.B) -> LinkStates.STOP
    ))
  }

  /* IO assignment */
  val rxsnpDeact, rxrspDeact, rxdatDeact = Wire(Bool())
  val rxDeact = rxsnpDeact && rxrspDeact && rxdatDeact
  if (sidebandBits > 0) {
    val request = Module(new Decoupled2LCredit(new CHIREQ, sidebandBits = sidebandBits))
    request.io.in <> io.in.tx.req
    io.out.tx.req <> request.io.out
    request.io.state := LinkState(txState)
    request.io.sidebandIn.get := io.sidebandIn.get
    io.sidebandOut.get := request.io.sidebandOut.get
  } else {
    Decoupled2LCredit(io.in.tx.req, io.out.tx.req, LinkState(txState), Some("txreq"))
  }
  Decoupled2LCredit(io.in.tx.rsp, io.out.tx.rsp, LinkState(txState), Some("txrsp"))
  Decoupled2LCredit(io.in.tx.dat, io.out.tx.dat, LinkState(txState), Some("txdat"))
  LCredit2Decoupled(io.out.rx.snp, io.in.rx.snp, LinkState(rxState), rxsnpDeact, Some("rxsnp"), maxLCreditNum)
  LCredit2Decoupled(io.out.rx.rsp, io.in.rx.rsp, LinkState(rxState), rxrspDeact, Some("rxrsp"), maxLCreditNum)
  LCredit2Decoupled(io.out.rx.dat, io.in.rx.dat, LinkState(rxState), rxdatDeact, Some("rxdat"), maxLCreditNum)

  io.out.txsactive := true.B
  io.out.tx.linkactivereq := !reset.asBool
  io.out.rx.linkactiveack := RegNext(io.out.rx.linkactivereq) || !rxDeact

  io.out.syscoreq := true.B
  dontTouch(io.out)
}
