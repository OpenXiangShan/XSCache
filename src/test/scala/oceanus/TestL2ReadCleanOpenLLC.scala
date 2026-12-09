package oceanus

import chisel3._
import chisel3.util._
import chisel3.util.experimental.BoringUtils
import chisel3.simulator.{ChiselSim, HasSimulator}
import org.chipsalliance.cde.config.{Config, Parameters}
import oceanus.l2._
import oceanus.compactchi.CCHIOpcode
import utility._
import scala.collection.mutable

/** Two real endpoints. The host normally provides a lossless, field-preserving CHI transport
  * between L2's credit link and Slice's Decoupled interface. It also models
  * memory and external RNs. No state is forced and no response data is invented
  * on the LLC -> L2 leg. The opt-in split test decomposes genuine CompData
  * into DataSepResp and RespSepData in this host only. Production RTL is unchanged. */
class L2ReadCleanOpenLLCTop(cfg: L2Configuration)(implicit p: Parameters) extends PrefetchBufferTop(cfg) {
  val llc = Module(new ReadCleanSliceHarness)
  val hn = IO(llc.io.cloneType)
  hn <> llc.io
  val stores = IO(Output(Valid(new L2PrefetchBuffer.Line)))
  stores.valid := (BoringUtils.bore(slice.prefetchBuffer.get.io.fill.valid) && BoringUtils.bore(slice.prefetchBuffer.get.io.fill.ready))
  stores.bits := BoringUtils.bore(slice.prefetchBuffer.get.io.fill.bits)
  val storedValid = IO(Output(Vec(2, Bool())))
  val storedLines = IO(Output(Vec(2, new L2PrefetchBuffer.Line)))
  storedValid := BoringUtils.bore(slice.prefetchBuffer.get.valid)
  storedLines := BoringUtils.bore(slice.prefetchBuffer.get.lines)
  // Read-only lifetime/reqID probes for the previously untested tail window.
  val pfAcceptedSnoop = IO(Output(Valid(new oceanus.chi.bundle.CHIBundleSNP)))
  pfAcceptedSnoop := BoringUtils.bore(slice.prefetchBuffer.get.io.rxsnp)
  val pfResultUnique = IO(Output(Vec(nMSHR, Bool())))
  val reqExecute = IO(Output(Vec(nMSHR, Bool())))
  val reqOpcode = IO(Output(Vec(nMSHR, UInt(8.W))))
  val reqDirHit = IO(Output(Vec(nMSHR, Bool())))
  slice.tshrs.zipWithIndex.foreach { case(t,i) =>
    pfResultUnique(i) := BoringUtils.bore(t.io.pfResult.get.line.unique)
    reqExecute(i) := BoringUtils.bore(t.vPipeREQ.io.UpRXREQ.valid)
    reqOpcode(i) := BoringUtils.bore(t.vPipeREQ.io.UpRXREQ.bits.Opcode)
    reqDirHit(i) := BoringUtils.bore(t.vPipeREQ.io.tshr_dirResult.hit)
  }
  val hnResponses = IO(Output(chiselTypeOf(llc.slice.responseUnit.buffer)))
  hnResponses := BoringUtils.bore(llc.slice.responseUnit.buffer)
  val hnRefills = IO(Output(chiselTypeOf(llc.slice.refillUnit.buffer)))
  hnRefills := BoringUtils.bore(llc.slice.refillUnit.buffer)
  val hnNextID = IO(Output(chiselTypeOf(llc.slice.rxreqUp.id_pool)))
  hnNextID := BoringUtils.bore(llc.slice.rxreqUp.id_pool)
  val hnBusTask = IO(Output(Valid(new xscache.openLLC.Task)))
  hnBusTask.valid := BoringUtils.bore(llc.slice.reqArb.io.busTask_s1.valid)
  hnBusTask.bits := BoringUtils.bore(llc.slice.reqArb.io.busTask_s1.bits)
  val hnBusReady = IO(Output(Bool()))
  hnBusReady := BoringUtils.bore(llc.slice.reqArb.io.busTask_s1.ready)
  val hnRefillTask = IO(Output(Valid(new xscache.openLLC.Task)))
  hnRefillTask.valid := BoringUtils.bore(llc.slice.refillUnit.io.task.valid)
  hnRefillTask.bits := BoringUtils.bore(llc.slice.refillUnit.io.task.bits)
  val hnMemory = IO(Output(chiselTypeOf(llc.slice.memUnit.buffer)))
  hnMemory := BoringUtils.bore(llc.slice.memUnit.buffer)
  val hnBypass = IO(Output(Vec(2, Bool())))
  hnBypass := VecInit(BoringUtils.bore(llc.slice.memUnit.io.bypassData).map(_.valid))
  val hnUrgent = IO(Output(Valid(new xscache.openLLC.Task)))
  hnUrgent.valid := BoringUtils.bore(llc.slice.memUnit.io.urgentRead.valid)
  hnUrgent.bits := BoringUtils.bore(llc.slice.memUnit.io.urgentRead.bits)
  val rxData = IO(Output(Vec(nMSHR, Valid(new oceanus.chi.bundle.CHIBundleDAT))))
  val last = IO(Output(Vec(nMSHR, Bool())))
  val readWait = IO(Output(Vec(nMSHR, Vec(3, Bool()))))
  val tshrValid = IO(Output(Vec(nMSHR, Bool())))
  slice.tshrs.zipWithIndex.foreach { case(t,i) =>
    rxData(i) := BoringUtils.bore(t.io.DnRXDAT)
    last(i) := BoringUtils.bore(t.tshr_buffer_wen_last)
    readWait(i) := VecInit(BoringUtils.bore(t.vPipeREQ.w_rd_dn_data0),
      BoringUtils.bore(t.vPipeREQ.w_rd_dn_data2), BoringUtils.bore(t.vPipeREQ.w_rd_dn_comp))
    tshrValid(i) := BoringUtils.bore(t.io.valid)
  }
  val deferredCDP = Option.when(cfg.cdpObserveEnable)(IO(Output(Vec(nMSHR, new DeferredCDPProbe))))
  deferredCDP.foreach { probes =>
    slice.tshrs.zip(probes).foreach { case(t, out) => DeferredCDPProbe.connect(out, t) }
  }
  val deferredCaptured = Option.when(cfg.cdpStubEnable)(
    IO(Output(chiselTypeOf(module.cdp.get.io.capturedHalf.get))))
  deferredCaptured.foreach(_ := BoringUtils.bore(module.cdp.get.io.capturedHalf.get))
}

object TestL2ReadCleanOpenLLC extends App with ChiselSim {
  Constantin.init(false)
  val rns = args.find(_.startsWith("--rns=")).map(_.drop(6).toInt).getOrElse(1)
  val reverseTransport = args.contains("--reverse-transport")
  // Opt-in host stimulus only; default directed tests retain their exact timing.
  val stressSeed = args.find(_.startsWith("--stress-seed=")).map(_.drop(14).toLong)
  val stressRandom = new scala.util.Random(stressSeed.getOrElse(0L))
  def stressRange(base: Int, low: Int, high: Int): Int =
    if(stressSeed.isEmpty)base else low+stressRandom.nextInt(high-low+1)
  val stressReuseCycles = stressRange(64,128,256)
  val stressVictimSpacing = stressRange(40,80,120)
  val stressSnoopGap = stressRange(160,240,320)
  val stressAckDelay = stressRange(210,240,320)
  val stressReadyPhase = stressRange(0,0,8)
  val stressDataMask = if(stressSeed.isEmpty)BigInt(0) else BigInt(256,stressRandom)
  println(s"READCLEAN_STRESS_CONFIG seed=$stressSeed reuseCycles=$stressReuseCycles victimPeerSpacing=$stressVictimSpacing snoopGap=$stressSnoopGap ackDelay=$stressAckDelay readyPhase=$stressReadyPhase dataMask=0x${stressDataMask.toString(16)}")
  val remaining = args.find(_.startsWith("--remaining=")).map(_.drop(12))
  val deferredCDP = remaining.contains("cdp-deferred")
  val cdpTiming = args.find(_.startsWith("--cdp-timing=")).map(_.drop(13)).getOrElse("between")
  require(Set("between", "fill", "resident-edge", "complete", "resident", "control")(cdpTiming))
  if (deferredCDP) sys.props("oceanus.phase1a.ports") = "true"
  val splitOrder = args.find(_.startsWith("--split-order=")).map(_.drop(14)).getOrElse("rsp-first")
  require(Set("rsp-first","rsp-middle","rsp-last")(splitOrder))
  val cfg = new L2Configuration(0, true, Seq(0), pfRecvEnable = true,
    pfTlbEnable = deferredCDP, pfTrainEnable = deferredCDP, cdpStubEnable = deferredCDP)
  val params = new Config((_,_,_) => {
    case L2ParamsKey => L2Params(mshrSize=8, ways=4, sets=32, replacement="plru", prefetchBufferEntries=2)
    case xscache.openLLC.OpenLLCParamKey => ReadCleanTestConfig(rns)(xscache.openLLC.OpenLLCParamKey).copy(
      ways=if(remaining.contains("remote-dirty-lifecycle"))16 else 4,
      clientCaches=Seq.fill(rns)(xscache.coupledL2.L2Param(ways=4,sets=32)))
  }) ++ PrefetchBufferTestParams(2) ++ ReadCleanTestConfig(rns)
  implicit val simulator: HasSimulator = ReadCleanTestConfig.bounded
  simulate(new L2ReadCleanOpenLLCTop(cfg)(params)) { dut =>
    def b(x: Bool) = x.peek().litToBoolean
    def n(x: UInt) = x.peek().litValue
    val spec = CaseSpec("l2-readclean-openllc", UpConfig(Seq(MasterId.t1p0),
      ExplicitRequestStream(Seq.empty,Seq.empty),SnoopPolicy.SnpRespI),
      DnConfig(FixedLatency(25),FixedOutstanding(64),ImmediateCreditPolicy()),
      20000,(0,20000),Seq.empty)
    val up = new L2TopUpstreamModel(dut,spec)
    val dn = new L2TopDownstreamModel(dut,spec)
    dn.useExternalCHIOrdering()
    case class Req(op:Int,addr:BigInt,txn:BigInt,src:Int,ack:Boolean,mem:Int=13,snp:Boolean=true)
    case class Dat(op:Int,txn:BigInt,resp:Int,data:BigInt,id:Int,src:Int=0,tgt:Int=0,db:BigInt=0,home:Int=0)
    case class Rsp(op:Int,txn:BigInt,src:Int=0,resp:Int=0,tgt:Int=0,db:BigInt=0)
    case class Snp(op:Int,addr:BigInt,txn:BigInt,src:Int,dng:Boolean,ret:Boolean)
    case class Query(op:Int,addr:BigInt,self:Boolean,dirty:Boolean,clients:Boolean,mask:Seq[Boolean],retained:Boolean,
      selfWrite:Boolean,validAfter:Boolean,dirtyAfter:Boolean,sfWrite:Boolean,sfMask:Seq[Boolean],refill:Boolean)
    val reqQ=mutable.Queue.empty[Req];val datQ=mutable.Queue.empty[Dat];val rspQ=mutable.Queue.empty[Rsp]
    val memQ=mutable.Queue.empty[Dat];val l2DatQ=mutable.Queue.empty[Dat];val l2RspQ=mutable.Queue.empty[Rsp]
    case class MemRsp(op:Int,txn:BigInt,db:BigInt,due:Int)
    case class WriteCapture(txn:BigInt,pa:BigInt,db:BigInt,beats:mutable.Map[Int,BigInt])
    val memRspQ=mutable.Queue.empty[MemRsp]
    val writeCaptures=mutable.ArrayBuffer.empty[WriteCapture]
    val expectedWriteData=mutable.Map.empty[BigInt,Seq[BigInt]]
    val memDatDue=mutable.Map.empty[(BigInt,Int),Int]
    val readDelivered=mutable.Map.empty[BigInt,Set[Int]].withDefaultValue(Set.empty)
    var memoryWritesEnabled=false;var memoryLatency=0;var holdWriteDBID=false;var releaseWriteComp=false
    var bypassBeats=0;var blockedWriteCycles=0
    var writeRequestPause=0;var writeRequestStalls=0;var urgentCycles=0
    val l2SnpQ=mutable.Queue.empty[Snp];val ackQ=mutable.Queue.empty[(Int,Rsp)]
    val setupResponseResp=mutable.Map.empty[BigInt,Int]
    val setupDat=mutable.ArrayBuffer.empty[Dat];val setupRsp=mutable.ArrayBuffer.empty[(BigInt,Int,BigInt)]
    val queries=mutable.ArrayBuffer.empty[Query];val outputs=mutable.ArrayBuffer.empty[Dat]
    val stores=mutable.ArrayBuffer.empty[(BigInt,BigInt,Boolean)]
    val replacementSnoopReplies=mutable.ArrayBuffer.empty[Rsp]
    val memory=mutable.Map.empty[BigInt,Seq[BigInt]]
    val peer=mutable.Map.empty[(BigInt,Int),(Int,Seq[BigInt],Boolean)]
    val snoopEvents=mutable.ArrayBuffer.empty[(Int,Int,BigInt,Seq[Boolean])]
    val requestAddr=mutable.Map.empty[BigInt,BigInt]
    val tshrBeats=mutable.Map.empty[Int,Set[Int]].withDefaultValue(Set.empty)
    var cycle=0;var setupTxn=128;var memReads=0;var memWrites=0;var snps=0;var l2Reqs=0;var compAcks=0
    var stallUntil=0;var ackDelay=30;var holdSecondUntil=0;var l2Accepted=0;var lastCount=0
    var upAck:Option[BigInt]=None
    var expectedL2Opcode=2
    val l2OpcodeByTxn=mutable.Map.empty[BigInt,Int]
    val demandData=mutable.ArrayBuffer.empty[(BigInt,Int,BigInt,BigInt,BigInt)]
    var captureDemand=false
    val demandComps=mutable.ArrayBuffer.empty[(BigInt,BigInt,BigInt)]
    var pfDirect:Option[(BigInt,BigInt,Boolean)]=None
    var pfDirectHits=0
    var pfDirectRefills=0
    var snoopReleaseCycle=0
    var sameCyclePA:Option[BigInt]=None
    var sameCycleAccepted= -1
    var sameCycleConsumed= -1
    var currentCase="init"
    var held:Option[Dat]=None
    var reversePending:Option[Dat]=None
    val interleavePending=mutable.ArrayBuffer.empty[Dat]
    val interleaveDelivered=mutable.ArrayBuffer.empty[(BigInt,Int)]
    val splitPending=mutable.ArrayBuffer.empty[Dat]
    val splitEvents=mutable.Queue.empty[Either[Dat,Rsp]]
    val splitDelivered=mutable.ArrayBuffer.empty[(String,Int)]
    var splitDue=0
    var splitTxn:Option[BigInt]=None
    var splitTemplate:Option[Dat]=None
    var splitAckCycle= -1
    var splitWaitCycles=0
    var peerOrderReverse=false
    var peerSpacing=0
    var currentExpected=Seq.empty[BigInt]
    var currentPA=BigInt(0)
    var currentExpectedResp=0
    val expectedByPA=mutable.Map.empty[BigInt,(Seq[BigInt],Int)]
    var extraBeatGap=stressRange(13,20,40)
    var postStoreCheck:Option[()=>Unit]=None
    var firstBeatStalls=0;var secondBeatStalls=0
    val datDue=mutable.Map.empty[(Int,BigInt,Int),Int]
    var concurrentAtFirst:Option[() => Unit]=None
    var concurrentStarted=false
    var concurrentSnoops=0
    var withheldTail:Option[Dat]=None
    val withheldNew=mutable.ArrayBuffer.empty[Dat]
    var replacementID=BigInt(-1)
    var replacementProtectedCycles=0
    var r1OldID=BigInt(-1)
    var r1ReuseActive=false
    var r1BlockedCycles=0
    val lifetimes=mutable.ArrayBuffer.empty[String]
    var seenFirst= -1;var seenSecond= -1;var seenSnoop= -1;var forwardedAck= -1
    var autoAckTxn:Option[BigInt]=None
    var ackProtectedCycles=0
    val scheduledReq=mutable.Queue.empty[(Int,Req)]
    // Only this fixture admits capacity writes, using the actual refill victim.
    // Data expectations come from the RN writebacks, never from RTL write data.
    case class SelfLine(pa:BigInt,valid:Boolean,dirty:Boolean,retained:Boolean)
    case class CapacityVictim(reqID:BigInt,pa:BigInt,set:BigInt,way:BigInt,refillPA:BigInt)
    val singleRNSelf=mutable.Map.empty[(BigInt,BigInt),SelfLine]
    val singleRNDirtyData=mutable.Map.empty[BigInt,Seq[BigInt]]
    val singleRNSnoops=mutable.Map.empty[BigInt,BigInt]
    val singleRNSnoopBeats=mutable.Map.empty[BigInt,Set[Int]].withDefaultValue(Set.empty)
    val singleRNEvictions=mutable.ArrayBuffer.empty[CapacityVictim]
    val singleRNPending=mutable.Map.empty[(BigInt,BigInt),CapacityVictim]
    var singleRNCapacityCheck=false
    var singleRNProtected:Option[(BigInt,BigInt,BigInt)]=None
    // Observe cancellation before/on the deferred scan opportunity separately
    // from late invalidation of halves that have already entered the queue.
    val cdpFullCycles=mutable.ArrayBuffer.empty[Int]
    val cdpSnoopCycles=mutable.ArrayBuffer.empty[Int]
    val cdpResidentAtSnoop=mutable.ArrayBuffer.empty[Boolean]
    val cdpScans=mutable.ArrayBuffer.empty[(Int,BigInt,BigInt,BigInt,BigInt)]
    val cdpCaptured=mutable.ArrayBuffer.empty[(Int,BigInt,BigInt,BigInt)]
    val cdpLastState=mutable.Map.empty[Int,String]
    var cdpDeferredCycles=0
    def tick():Unit={
      assert(cycle<250000,s"watchdog case=$currentCase")
      up.clearResponses();dn.clearResponses()
      upAck.foreach(x=>up.driveUpCompAck(UpDBID(x)));upAck=None
      // L2-generated flits enter the transport unchanged in semantic fields.
      if(b(dut.io.chi.txreq.flitv)) {
        val f=dut.io.chi.txreq.flit
        val q=Req(n(f.Opcode.get).toInt,n(f.Addr.get),n(f.TxnID.get),n(f.SrcID.get).toInt,
          n(f.ExpCompAck.get)!=0,n(f.MemAttr.get).toInt,n(f.SnpAttr_DoDWT.get)!=0)
        assert(q.op==expectedL2Opcode,s"real L2 request opcode=${q.op} expected=$expectedL2Opcode case=$currentCase")
        l2OpcodeByTxn(q.txn)=q.op
        assert(q.src==0 && q.ack && q.snp)
        reqQ.enqueue(q);requestAddr(q.txn)=q.addr;l2Reqs+=1
        println(s"L2_REQ cycle=$cycle case=$currentCase opcode=${q.op} pa=0x${q.addr.toString(16)} txn=${q.txn} mem=${q.mem}")
      }
      if(b(dut.io.chi.txrsp.flitv)) {
        val f=dut.io.chi.txrsp.flit
        val r=Rsp(n(f.Opcode.get).toInt,n(f.TxnID.get),n(f.SrcID.get).toInt,n(f.Resp.get).toInt,n(f.TgtID.get).toInt)
        if(remaining.contains("pfbuf-replace") && r.op==1)replacementSnoopReplies+=r
        if(r.op==2 && splitTxn.nonEmpty){
          val d=splitTemplate.get
          assert(r.txn==d.db && r.tgt==d.home && r.src==d.tgt,"split CompAck identity mismatch")
          assert(splitDelivered.exists(_._1=="R"),"split CompAck preceded RespSepData")
          splitAckCycle=cycle
          println(s"SPLIT_COMPACK cycle=$cycle txn=${d.txn} db=${r.txn} home=${r.tgt} dataBeats=${splitDelivered.count(_._1.startsWith("D"))}")
        }
        if(r.op==2){compAcks+=1;ackQ.enqueue((cycle+ackDelay,r));println(s"L2_COMPACK cycle=$cycle dbid=${r.txn} forwardDue=${cycle+ackDelay}")}
        else {rspQ.enqueue(r);println(s"L2_SNOOP_RSP cycle=$cycle opcode=${r.op} txn=${r.txn} resp=${r.resp}")}
      }
      if(b(dut.io.chi.txdat.flitv)) {
        val f=dut.io.chi.txdat.flit
        datQ.enqueue(Dat(n(f.Opcode.get).toInt,n(f.TxnID.get),n(f.Resp.get).toInt,n(f.Data.get),n(f.DataID.get).toInt,n(f.SrcID.get).toInt))
      }
      while(ackQ.headOption.exists(_._1<=cycle)){
        val r=ackQ.dequeue()._2;rspQ.enqueue(r)
        if(r.src==0)forwardedAck=cycle
        println(s"FORWARD_COMPACK cycle=$cycle src=${r.src} dbid=${r.txn}")
      }
      if(remaining.nonEmpty)for((_,r)<-ackQ if r.src==0){
        assert(dut.hnResponses.exists(e=>b(e.valid)&&n(e.task.reqID)==r.txn&& !b(e.state.w_compack)),
          s"response entry released before actual CompAck delivery reqID=${r.txn}")
        ackProtectedCycles+=1
      }
      while(scheduledReq.headOption.exists(_._1<=cycle))reqQ.enqueue(scheduledReq.dequeue()._2)
      // Serialize split events on actual credit-qualified sends, with a long gap
      // so each receive and its wait-bit transition are observable separately.
      if(splitEvents.nonEmpty && cycle>=splitDue && l2DatQ.isEmpty && l2RspQ.isEmpty){
        splitEvents.front match {
          case Left(d) if dn.canDriveRxDat => l2DatQ.enqueue(d);splitEvents.dequeue()
          case Right(r) if dn.canDriveRxRsp => l2RspQ.enqueue(r);splitEvents.dequeue()
          case _ =>
        }
      }
      // Honour L2 credits; split payload and identity come from actual LLC data.
      if(l2DatQ.nonEmpty && dn.canDriveRxDat) {
        val d=l2DatQ.dequeue();val f=dut.io.chi.rxdat.flit
        f.poke(0.U.asTypeOf(f));dut.io.chi.rxdat.flitv.poke(true.B);dut.io.chi.rxdat.flitpend.poke(true.B)
        f.Opcode.get.poke(d.op.U);f.TxnID.get.poke(d.txn.U);f.Resp.get.poke(d.resp.U)
        f.Data.get.poke(d.data.U);f.DataID.get.poke(d.id.U);f.SrcID.get.poke(d.src.U);f.TgtID.get.poke(d.tgt.U)
        f.HomeNID.get.poke(d.home.U);f.DBID.get.poke(d.db.U);f.BE.get.poke(((BigInt(1)<<32)-1).U)
        if(d.op==11){
          splitDelivered+=((s"D${d.id}",cycle));splitDue=cycle+25
          println(s"SPLIT_LINK_DAT cycle=$cycle txn=${d.txn} id=${d.id} resp=${d.resp} db=${d.db} home=${d.home}")
        }
        if(remaining.contains("parallel-interleave"))interleaveDelivered+=((d.txn,d.id))
        l2Accepted+=1;if(d.id==0)seenFirst=cycle else seenSecond=cycle;println(s"L2_LINK_DAT cycle=$cycle case=$currentCase txn=${d.txn} id=${d.id} resp=${d.resp} data=0x${d.data.toString(16)}")
      }
      if(l2RspQ.nonEmpty && dn.canDriveRxRsp) {
        val d=l2RspQ.dequeue();val f=dut.io.chi.rxrsp.flit
        f.poke(0.U.asTypeOf(f));dut.io.chi.rxrsp.flitv.poke(true.B);dut.io.chi.rxrsp.flitpend.poke(true.B)
        f.Opcode.get.poke(d.op.U);f.TxnID.get.poke(d.txn.U);f.Resp.get.poke(d.resp.U)
        f.SrcID.get.poke(d.src.U);f.TgtID.get.poke(d.tgt.U)
        f.DBID_PGroupID_StashGroupID_TagGroupID.get.poke(d.db.U)
        if(d.op==11){
          splitDelivered+=(("R",cycle));splitDue=cycle+25
          println(s"SPLIT_LINK_RSP cycle=$cycle txn=${d.txn} resp=${d.resp} db=${d.db} home=${d.src}")
        }
      }
      val releaseCDPSnoop = !deferredCDP || cdpTiming == "between" ||
        (cdpTiming == "fill" && seenFirst >= 0 && cycle >= seenFirst + extraBeatGap + 1) ||
        (cdpTiming == "resident-edge" && seenFirst >= 0 && cycle >= seenFirst + extraBeatGap + 2) ||
        (cdpTiming == "complete" && lastCount > 0) || (cdpTiming == "resident" && stores.nonEmpty)
      if(l2SnpQ.nonEmpty && cycle>=snoopReleaseCycle && dn.canDriveRxSnp && releaseCDPSnoop) {
        val s=l2SnpQ.dequeue();val f=dut.io.chi.rxsnp.flit
        if(sameCyclePA.nonEmpty)println(s"PF_SAMECYCLE_LINK_SNP cycle=$cycle op=${s.op} pa=0x${(s.addr<<3).toString(16)}")
        f.poke(0.U.asTypeOf(f));dut.io.chi.rxsnp.flitv.poke(true.B);dut.io.chi.rxsnp.flitpend.poke(true.B)
        f.Opcode.get.poke(s.op.U);f.TxnID.get.poke(s.txn.U);f.SrcID.get.poke(s.src.U);f.Addr.get.poke(s.addr.U)
        f.DoNotGoToSD_DoNotDataPull.get.poke((if(s.dng)3 else 0).U);f.RetToSrc.get.poke((if(s.ret)1 else 0).U)
      }
      dut.hn.rn.tx.req.valid.poke(reqQ.nonEmpty.B)
      reqQ.headOption.foreach {q=>val f=dut.hn.rn.tx.req.bits
        f.poke(0.U.asTypeOf(f));f.opcode.poke(q.op.U);f.addr.poke(q.addr.U);f.txnID.poke(q.txn.U)
        f.srcID.poke(q.src.U);f.tgtID.poke(rns.U);f.size.poke(6.U);f.expCompAck.poke(q.ack.B)
        f.memAttr.allocate.poke(((q.mem&8)!=0).B);f.memAttr.cacheable.poke(((q.mem&4)!=0).B)
        f.memAttr.device.poke(((q.mem&2)!=0).B);f.memAttr.ewa.poke(((q.mem&1)!=0).B);f.snpAttr.poke(q.snp.B)
      }
      val datAvailable=datQ.headOption.exists(d=>datDue.getOrElse((d.src,d.txn,d.id),0)<=cycle)
      dut.hn.rn.tx.dat.valid.poke(datAvailable.B)
      datQ.headOption.foreach {d=>val f=dut.hn.rn.tx.dat.bits
        f.poke(0.U.asTypeOf(f));f.opcode.poke(d.op.U);f.txnID.poke(d.txn.U);f.resp.poke(d.resp.U)
        f.data.poke(d.data.U);f.dataID.poke(d.id.U);f.srcID.poke(d.src.U);f.be.poke(((BigInt(1)<<32)-1).U)
      }
      dut.hn.rn.tx.rsp.valid.poke(rspQ.nonEmpty.B)
      rspQ.headOption.foreach {d=>val f=dut.hn.rn.tx.rsp.bits
        f.poke(0.U.asTypeOf(f));f.opcode.poke(d.op.U);f.txnID.poke(d.txn.U);f.resp.poke(d.resp.U);f.srcID.poke(d.src.U)
      }
      val memAvailable=memQ.headOption.exists(d=>memDatDue.getOrElse((d.txn,d.id),0)<=cycle)
      dut.hn.sn.rx.dat.valid.poke(memAvailable.B)
      memQ.headOption.foreach {d=>val f=dut.hn.sn.rx.dat.bits
        f.poke(0.U.asTypeOf(f));f.opcode.poke(d.op.U);f.txnID.poke(d.txn.U);f.resp.poke(d.resp.U)
        f.data.poke(d.data.U);f.dataID.poke(d.id.U)
      }
      val memRspAvailable=memRspQ.headOption.exists(r=>r.due<=cycle &&
        (r.op!=6 || !holdWriteDBID) && (r.op!=4 || releaseWriteComp))
      dut.hn.sn.rx.rsp.valid.poke(memRspAvailable.B)
      memRspQ.headOption.foreach{r=>val f=dut.hn.sn.rx.rsp.bits
        f.poke(0.U.asTypeOf(f));f.opcode.poke(r.op.U);f.txnID.poke(r.txn.U);f.dbID.poke(r.db.U)
      }
      if(memoryWritesEnabled)dut.hn.sn.tx.dat.ready.poke((cycle%9>=4).B)
      if(b(dut.hnUrgent.valid)){urgentCycles+=1;println(s"URGENT_READ cycle=$cycle reqID=${n(dut.hnUrgent.bits.reqID)}")}
      if(memoryWritesEnabled){
        val pause=writeRequestPause>0&&b(dut.hn.sn.tx.req.valid)&&n(dut.hn.sn.tx.req.bits.opcode)==0x1d
        dut.hn.sn.tx.req.ready.poke((!pause).B)
        if(pause){writeRequestPause-=1;writeRequestStalls+=1}
      }
      val reqFire=b(dut.hn.rn.tx.req.valid)&&b(dut.hn.rn.tx.req.ready)
      val datFire=b(dut.hn.rn.tx.dat.valid)&&b(dut.hn.rn.tx.dat.ready)
      val rspFire=b(dut.hn.rn.tx.rsp.valid)&&b(dut.hn.rn.tx.rsp.ready)
      val memFire=b(dut.hn.sn.rx.dat.valid)&&b(dut.hn.sn.rx.dat.ready)
      val memRspFire=b(dut.hn.sn.rx.rsp.valid)&&b(dut.hn.sn.rx.rsp.ready)
      dut.hn.rn.rx.dat.ready.poke((cycle>=stallUntil && cycle>=holdSecondUntil && (cycle+stressReadyPhase)%9>=4).B)
      if(b(dut.hn.query.valid)) {
        val q=dut.hn.query.bits;val d=dut.hn.directory;val w=dut.hn.writes
        val addr=(n(q.tag)<<10)|(n(q.set)<<6)
        queries+=Query(n(q.chiOpcode).toInt,addr,b(d.self.hit),b(d.self.meta.dirty),b(d.clients.hit),
          d.clients.meta.map(x=>b(x.valid)).toSeq,b(d.self.meta.readCleanShared),b(w.selfMetaWReq.valid),
          b(w.selfMetaWReq.bits.wmeta.valid),b(w.selfMetaWReq.bits.wmeta.dirty),b(w.clientMetaWReq.valid),
          w.clientMetaWReq.bits.wmeta.map(x=>b(x.valid)).toSeq,b(q.refillTask))
        println(s"LLC_QUERY cycle=$cycle case=$currentCase q=${queries.last}")
        if(remaining.contains("sf-single-rn")){
          if(singleRNCapacityCheck && b(q.refillTask) && !b(d.self.hit) && b(d.self.meta.valid) && b(d.self.meta.dirty)){
            val id=n(q.reqID);val pa=(n(d.self.tag)<<10)|(n(d.self.set)<<6)
            assert(n(q.chiOpcode)==2 && b(q.replSnp) && n(q.resp)==0,
              "capacity write must originate from a clean SF replacement refill")
            assert(singleRNSnoops.get(id).contains(addr) && singleRNSnoopBeats(id)==Set(0,2),
              "capacity refill did not follow the actual completed SF victim snoop")
            val old=singleRNSelf((n(d.self.set),n(d.self.way)))
            assert(old.pa==pa && old.valid && old.dirty && singleRNDirtyData.contains(pa))
            assert(singleRNProtected.exists{case(target,_,_)=>pa!=target},"ReadClean target must retain dirty in LLC")
            val ev=CapacityVictim(id,pa,n(d.self.set),n(d.self.way),addr)
            assert(!singleRNPending.contains((id,pa)))
            singleRNEvictions+=ev;singleRNPending((id,pa))=ev
            expectedWriteData(pa)=singleRNDirtyData(pa)
            println(s"SINGLE_RN_CAPACITY_VICTIM cycle=$cycle reqID=$id refillPA=0x${addr.toString(16)} victimPA=0x${pa.toString(16)} set=${ev.set} way=${ev.way} valid=true dirty=true")
          }
          if(b(w.selfTagWReq.valid)){
            val t=w.selfTagWReq.bits;val key=(n(t.set),n(t.way))
            val old=singleRNSelf.getOrElse(key,SelfLine(0,false,false,false))
            singleRNSelf(key)=old.copy(pa=(n(t.wtag)<<10)|(n(t.set)<<6))
          }
          if(b(w.selfMetaWReq.valid)){
            val m=w.selfMetaWReq.bits
            for(way<-0 until 4 if n(m.wayOH).testBit(way)){
              val key=(n(m.set),BigInt(way));val old=singleRNSelf(key)
              singleRNSelf(key)=old.copy(valid=b(m.wmeta.valid),dirty=b(m.wmeta.dirty),retained=b(m.wmeta.readCleanShared))
            }
          }
          singleRNProtected.foreach{case(pa,set,way)=>
            val line=singleRNSelf((set,way))
            assert(line.pa==pa && line.valid && line.dirty,"ReadClean target lost retained LLC dirty state")
          }
        }
      }
      if(b(dut.hn.sn.tx.req.valid)&&b(dut.hn.sn.tx.req.ready)) {
        val f=dut.hn.sn.tx.req.bits;val op=n(f.opcode).toInt;val pa=n(f.addr)
        if(op==4){
          memReads+=1;val data=memory(pa);val tid=n(f.txnID)
          memQ.enqueue(Dat(4,tid,2,data(0),0),Dat(4,tid,2,data(1),2))
          memDatDue((tid,0))=cycle+memoryLatency;memDatDue((tid,2))=cycle+memoryLatency+1
          println(s"MEM_READ_REQ cycle=$cycle pa=0x${pa.toString(16)} txn=$tid delay=$memoryLatency")
        } else {
          memWrites+=1
          if(!memoryWritesEnabled){println(s"UNEXPECTED_MEM_WRITE cycle=$cycle op=$op pa=0x${pa.toString(16)}");sys.error("unexpected memory write; stop, preserve RTL")}
          assert(op==0x1d&&expectedWriteData.contains(pa),s"unexpected capacity write op=$op pa=$pa")
          val tid=n(f.txnID);val db=BigInt(0x800+writeCaptures.size)
          if(singleRNCapacityCheck){
            val ev=singleRNPending.remove((tid,pa)).getOrElse(sys.error("write has no actual dirty capacity victim"))
            val e=dut.hnMemory.find(e=>b(e.valid)&&n(e.task.reqID)==tid&&n(e.task.chiOpcode)==0x1d&&
              n(e.task.tag)==(pa>>10)&&n(e.task.set)==ev.set).get
            assert(b(e.task.refillTask)&&b(e.task.replSnp)&&e.beatValids.forall(b))
            assert(e.data.data.map(x=>n(x.data)).toSeq==singleRNDirtyData(pa),"capacity buffer does not contain victim latest data")
          }
          if(readDelivered.contains(tid))assert(readDelivered(tid)==Set(0,2),"same reqID write preceded full read response")
          writeCaptures+=WriteCapture(tid,pa,db,mutable.Map.empty)
          memRspQ.enqueue(MemRsp(6,tid,db,cycle+5))
          println(s"CAPACITY_WRITE_REQ cycle=$cycle pa=0x${pa.toString(16)} txn=$tid db=$db sameIDReadBeats=${readDelivered(tid)}")
        }
      }
      if(memoryWritesEnabled && b(dut.hn.sn.tx.dat.valid)&&b(dut.hn.sn.tx.dat.ready)){
        val f=dut.hn.sn.tx.dat.bits;val w=writeCaptures.find(_.db==n(f.txnID)).get
        val id=n(f.dataID).toInt
        assert(n(f.opcode)==3&&Set(0,2)(id)&& !w.beats.contains(id))
        assert(n(f.data)==expectedWriteData(w.pa)(id/2),"capacity writeback payload mismatch")
        w.beats(id)=n(f.data)
        println(s"CAPACITY_WRITE_DAT cycle=$cycle pa=0x${w.pa.toString(16)} id=$id data=0x${n(f.data).toString(16)}")
        if(w.beats.size==2)memRspQ.enqueue(MemRsp(4,w.txn,w.db,cycle+10))
      }
      if(memoryWritesEnabled){
        bypassBeats+=dut.hnBypass.count(b)
        if(memQ.nonEmpty && !memAvailable && dut.hnMemory.exists(e=>b(e.valid)&&n(e.task.chiOpcode)==0x1d&&
          n(e.task.reqID)==memQ.head.txn&& !b(e.state.s_issueReq)))blockedWriteCycles+=1
      }
      if(b(dut.hn.rn.rx.snp.valid)&&b(dut.hn.rn.rx.snp.ready)) {
        val f=dut.hn.rn.rx.snp.bits;val mask=dut.hn.snpMask.map(b).toSeq
        snps+=1;val pa=n(f.addr)<<3
        if(singleRNCapacityCheck){
          assert(n(f.opcode)==7 && mask==Seq(true) && !singleRNSnoops.contains(n(f.txnID)))
          singleRNSnoops(n(f.txnID))=pa
        }
        snoopEvents+=((cycle,n(f.opcode).toInt,pa,mask))
        if(currentCase=="R1-original"||currentCase=="R1-replacement-original")r1OldID=n(f.txnID)
        if(currentCase=="sf-dirty-peers-target")replacementID=n(f.txnID)
        println(s"LLC_SNOOP cycle=$cycle op=${n(f.opcode)} pa=0x${pa.toString(16)} mask=$mask")
        if(mask.head && currentCase.startsWith("returning-snoop")){
          concurrentSnoops+=1;seenSnoop=cycle
          println(s"RETURN_SNOOP_TIMING first=$seenFirst second=$seenSecond snoop=$cycle forwardedAck=$forwardedAck")
        }
        val order=if(peerOrderReverse)(0 until rns).reverse else 0 until rns
        var responseOrder=0
        for(i<-order if mask(i)) {
          if(i==0)l2SnpQ.enqueue(Snp(n(f.opcode).toInt,n(f.addr),n(f.txnID),n(f.srcID).toInt,b(f.doNotGoToSD),b(f.retToSrc)))
          else {
            val (resp,data,noData)=peer((pa,i))
            if(noData)rspQ.enqueue(Rsp(1,n(f.txnID),i,resp))
            else {
              val d0=Dat(1,n(f.txnID),resp,data(0),0,i);val d2=Dat(1,n(f.txnID),resp,data(1),2,i)
              if((currentCase=="R1-original"||currentCase=="R1-replacement-original") && i==2){
                datQ.enqueue(d0);withheldTail=Some(d2)
                println(s"R1_HOLD_OLD_TAIL cycle=$cycle src=$i reqID=${d2.txn} id=${d2.id}")
              } else if(r1ReuseActive && pa==BigInt(0x7240))withheldNew++=Seq(d0,d2)
              else datQ.enqueue(d0,d2)
              datDue((i,d0.txn,0))=cycle+responseOrder*peerSpacing
              datDue((i,d2.txn,2))=cycle+responseOrder*peerSpacing+(if(responseOrder>0)peerSpacing else 0)
              responseOrder+=1
            }
          }
        }
      }
      if(b(dut.hn.rn.rx.dat.valid)) {
        val f=dut.hn.rn.rx.dat.bits
        val d=Dat(n(f.opcode).toInt,n(f.txnID),n(f.resp).toInt,n(f.data),n(f.dataID).toInt,n(f.srcID).toInt,
          n(f.tgtID).toInt,n(f.dbID),n(f.homeNID).toInt)
        held.foreach(x=>assert(x==d,"LLC DAT changed under backpressure"))
        if(b(dut.hn.rn.rx.dat.ready)) {
          held=None;outputs+=d
          if(d.txn>=128){
            setupDat+=d
            println(s"EXTERNAL_RN_DAT cycle=$cycle txn=${d.txn} tgt=${d.tgt} id=${d.id} resp=${d.resp} data=0x${d.data.toString(16)}")
            if(autoAckTxn.contains(d.txn)&&d.id==2){ackQ.enqueue((cycle+5,Rsp(2,d.db,d.tgt)));autoAckTxn=None}
          }
          else {
            val (expectedData,expectedResp)=expectedByPA.getOrElse(requestAddr(d.txn),(currentExpected,currentExpectedResp))
            assert(d.data==expectedData(d.id/2),s"LLC data mismatch case=$currentCase DataID=${d.id}")
            assert(d.resp==expectedResp,s"LLC response mismatch case=$currentCase actual=${d.resp} expected=$expectedResp")
            if(l2OpcodeByTxn(d.txn)==2)assert(d.resp==1||d.resp==2,s"illegal ReadClean Resp/PD=${d.resp}")
            if(remaining.contains("split-dynamic")){
              assert(d.op==4 && Set(0,2)(d.id),"split source must be genuine CompData")
              splitPending+=d
              if(splitPending.size==2){
                val a=splitPending.head;val z=splitPending.last
                assert(a.id==0 && z.id==2 && a.copy(id=z.id,data=z.data)==z,"split source identity differs between beats")
                splitTxn=Some(a.txn);splitTemplate=Some(a)
                val ds=(if(reverseTransport)splitPending.reverse else splitPending).map(x=>Left(x.copy(op=11)):Either[Dat,Rsp]).toSeq
                val rs=Right(Rsp(11,a.txn,a.home,a.resp,a.tgt,a.db))
                val events=splitOrder match {
                  case "rsp-first" => Seq(rs)++ds
                  case "rsp-middle" => Seq(ds.head,rs,ds.last)
                  case "rsp-last" => ds++Seq(rs)
                }
                splitEvents++=events
                println(s"SPLIT_CONSTRUCT case=$currentCase order=$splitOrder reverse=$reverseTransport originalTxn=${a.txn} db=${a.db} home=${a.home} resp=${a.resp} payloadFromRealLLC=true")
              }
            }
            else if(remaining.contains("parallel-interleave")){
              interleavePending+=d
              if(interleavePending.size==4){
                val txns=interleavePending.map(_.txn).distinct.toSeq
                assert(txns.size==2)
                val order=Seq((txns(0),0),(txns(1),0),(txns(1),2),(txns(0),2))
                order.foreach{case(t,id)=>l2DatQ.enqueue(interleavePending.find(x=>x.txn==t&&x.id==id).get)}
                println(s"PARALLEL_INTERLEAVE_TRANSPORT order=$order unchangedGenuineLLCFields=true")
              }
            }
            else if(reverseTransport && d.id==0)reversePending=Some(d)
            else if(reverseTransport){l2DatQ.enqueue(d,reversePending.get);reversePending=None}
            else l2DatQ.enqueue(d)
          }
          if(d.id==0){
            holdSecondUntil=cycle+extraBeatGap
            if(d.txn<128)concurrentAtFirst.foreach{run=>concurrentAtFirst=None;concurrentStarted=true;run()}
          }
        } else {held=Some(d);if(d.txn<128){if(d.id==0)firstBeatStalls+=1 else secondBeatStalls+=1}}
      } else assert(held.isEmpty,"LLC DAT withdrawn under backpressure")
      if(b(dut.hn.rn.rx.rsp.valid)&&b(dut.hn.rn.rx.rsp.ready)) {
        val f=dut.hn.rn.rx.rsp.bits
        if(n(f.txnID)>=128){
          setupRsp+=((n(f.txnID),n(f.opcode).toInt,n(f.dbID)))
          setupResponseResp(n(f.txnID))=n(f.resp).toInt
          println(s"EXTERNAL_RN_RSP cycle=$cycle txn=${n(f.txnID)} op=${n(f.opcode)} resp=${n(f.resp)} db=${n(f.dbID)}")
        }
        else l2RspQ.enqueue(Rsp(n(f.opcode).toInt,n(f.txnID),n(f.srcID).toInt,n(f.resp).toInt,n(f.tgtID).toInt,n(f.dbID)))
      }
      dut.rxData.zipWithIndex.foreach {case(v,i)=>if(b(v.valid)) {
        val f=v.bits;val id=n(f.DataID.get).toInt;val before=tshrBeats(i)
        assert(!before(id),s"duplicate TSHR beat=$id")
        val expectLast=before.nonEmpty
        assert(b(dut.last(i))==expectLast,s"TSHR last before=$before id=$id")
        if(expectLast){lastCount+=1;tshrBeats(i)=Set.empty}else tshrBeats(i)=before+id
        println(s"L2_TSHR_DAT cycle=$cycle tshr=$i id=$id last=$expectLast resp=${n(f.Resp.get)} data=0x${n(f.Data.get).toString(16)}")
      }}
      if(splitTxn.nonEmpty && splitDelivered.nonEmpty && cycle>splitDelivered.last._2+5 && splitDelivered.size<3){
        val i=splitTxn.get.toInt
        val got=dut.readWait(i).map(b).toSeq
        val expected=Seq(!splitDelivered.exists(_._1=="D0"),!splitDelivered.exists(_._1=="D2"),!splitDelivered.exists(_._1=="R"))
        assert(b(dut.tshrValid(i)) && got==expected,s"split wait/lifetime mismatch got=$got expected=$expected")
        splitWaitCycles+=1
      }
      if(b(dut.stores.valid)) {
        if(remaining.contains("pfbuf-replace"))assert(!b(dut.drop),"eligible PF return dropped")
        val x=dut.stores.bits;stores+=((n(x.blockPA)<<6,n(x.data),b(x.unique)))
        println(s"L2_PF_STORE cycle=$cycle case=$currentCase pa=0x${stores.last._1.toString(16)} unique=${stores.last._3} data=0x${stores.last._2.toString(16)}")
        if(deferredCDP)println(s"CDP_DEFERRED_FILL cycle=$cycle snoopedInvalidation=${b(x.snoopedInvalidation)} dropped=${b(dut.drop)}")
      }
      if(deferredCDP) {
        val resident=dut.storedValid.zip(dut.storedLines).exists{case(v,l)=>b(v)&&n(l.blockPA)==(currentPA>>6)}
        val snp=dut.pfAcceptedSnoop
        if(b(snp.valid) && (n(snp.bits.Addr.get)>>3)==(currentPA>>6)) {
          assert(n(snp.bits.Opcode.get)==7,"deferred fixture expects genuine SnpUnique")
          cdpSnoopCycles+=cycle;cdpResidentAtSnoop+=resident
          println(s"CDP_DEFERRED_INVALIDATE cycle=$cycle pa=0x${currentPA.toString(16)} op=7 residentBeforeEdge=$resident")
        }
        dut.deferredCDP.get.zipWithIndex.foreach {case(p,i)=>
          val scan=dut.scans(i)
          val state=s"activePrefetch=${b(p.activePrefetch)} cdpBufferValid=${b(p.cdpBufferValid)} cdpPending=${b(p.cdpPending)} cdpRetiringScan=${b(p.cdpRetiringScan)} cdpFull=${b(p.cdpFull)} cdpHasContext=${b(p.cdpHasContext)} cdpPrefetchScan=${b(p.cdpPrefetchScan)} cdpDataValid=${b(scan.valid)} dealloc=${b(p.dealloc)} resident=$resident"
          if(b(dut.tshrValid(i)) && cdpLastState.get(i)!=Some(state)) {
            println(s"CDP_DEFERRED_STATE cycle=$cycle tshr=$i $state contextPA=0x${n(p.context.paddr).toString(16)} source=${n(p.context.pfSource)} depth=${n(p.context.pfDepth)}")
            cdpLastState(i)=state
          }
          if(b(dut.last(i))) {
            cdpFullCycles+=cycle
            assert(b(p.activePrefetch) && !b(scan.valid),
              "complete prefetch data must arrive while its CDP scan is deferred")
          }
          if(Set("between","fill","resident-edge")(cdpTiming) &&
              cdpSnoopCycles.lastOption.contains(cycle-1) && n(p.context.paddr)==currentPA) {
            assert(!b(p.cdpPending) && !b(p.cdpBufferValid) && !b(p.cdpRetiringScan) && !b(scan.valid),
              "PF invalidation must clear the deferred buffer/context before the next cycle")
          }
          if(b(snp.valid) && (n(snp.bits.Addr.get)>>3)==(currentPA>>6) &&
              n(p.context.paddr)==currentPA && b(p.cdpPending)) {
            assert(!b(scan.valid), "accepted PF invalidation must cancel the same-cycle deferred scan")
            if(cdpTiming=="fill")assert(b(p.cdpBufferValid) && b(p.activePrefetch),
              "fill invalidation must overlap the complete deferred buffer")
            if(cdpTiming=="resident-edge")assert(b(p.cdpBufferValid) && !b(p.activePrefetch),
              "resident-edge invalidation must overlap the first idle deferred-scan opportunity")
          }
          if(b(p.cdpBufferValid)&&b(p.cdpPending)&&b(p.activePrefetch)) {
            assert(!b(scan.valid),"activePrefetch must defer its CDP prefetch scan")
            cdpDeferredCycles+=1
          }
          if(b(scan.valid)) {
            val s=scan.bits
            cdpScans+=((cycle,n(s.paddr),n(s.data),n(s.pfSource),n(s.pfDepth)))
            assert(n(s.paddr)==currentPA && n(s.data)==(currentExpected(0)|(currentExpected(1)<<256)))
            assert(n(s.pfSource)==L2PfSource.CDP && n(s.pfDepth)==0 && !b(s.isHit) && n(s.eventType)==L2CDPEvent.Refill)
            println(s"CDP_DEFERRED_SCAN cycle=$cycle tshr=$i $state pa=0x${n(s.paddr).toString(16)} source=${n(s.pfSource)} depth=${n(s.pfDepth)} isHit=${b(s.isHit)} eventType=${n(s.eventType)} data=0x${n(s.data).toString(16)}")
          }
        }
        val cap=dut.deferredCaptured.get
        if(b(cap.valid)) {
          val s=cap.bits
          cdpCaptured+=((cycle,n(s.data),n(s.pfSource),n(s.pfDepth)))
          assert(n(s.pfSource)==L2PfSource.CDP && n(s.pfDepth)==0 && !b(s.isHit))
          println(s"CDP_DEFERRED_CAPTURED_HALF cycle=$cycle source=${n(s.pfSource)} depth=${n(s.pfDepth)} isHit=${b(s.isHit)} slice=${n(s.slice)} data=0x${n(s.data).toString(16)}")
        }
      }
      sameCyclePA.foreach { pa =>
        val snp=dut.pfAcceptedSnoop
        if(b(snp.valid) && (n(snp.bits.Addr.get)>>3)==(pa>>6)) {
          assert(n(snp.bits.Opcode.get)==2,"same-cycle fixture must accept actual SnpClean")
          sameCycleAccepted=cycle
          println(s"PF_SAMECYCLE_ACCEPT cycle=$cycle pa=0x${pa.toString(16)} op=2")
        }
      }
      pfDirect.foreach { case(pa,op,exclusive) =>
        for(i<-0 until dut.refill.size) {
          if(b(dut.reqExecute(i)) && n(dut.reqOpcode(i))==op && n(dut.requestPA(i))==pa) {
            assert(b(dut.queryHit(i)) && b(dut.consume(i)),"direct PF test did not consume a live matching entry")
            assert(!b(dut.reqDirHit(i)),"direct PF test accidentally used a Directory hit")
            assert(b(dut.refill(i)) == !exclusive,"PF refill on RU/MU execution edge or lost RS refill")
            sameCyclePA.foreach { target =>
              assert(target==pa)
              sameCycleConsumed=cycle
              println(s"PF_SAMECYCLE_CONSUME cycle=$cycle accepted=$sameCycleAccepted resultUnique=${b(dut.pfResultUnique(i))}")
              assert(sameCycleAccepted==cycle,"fixture did not overlap accepted SnpClean and ReadShared consumption")
              assert(!b(dut.pfResultUnique(i)),"same-cycle SnpClean must downgrade the consumed snapshot")
            }
            pfDirectHits+=1
            println(s"PF_DIRECT_EXEC cycle=$cycle pa=0x${pa.toString(16)} op=$op dirHit=false pfHit=true consume=true pfRefill=${b(dut.refill(i))}")
          }
          if(b(dut.refill(i))) {
            assert(!exclusive,"RU/MU used PF data")
            pfDirectRefills+=1
          }
        }
      }
      if(captureDemand){
        val rsp=dut.io.t1p.head.DnRSP
        if(b(rsp.valid)&&b(rsp.ready)) {
          assert(n(rsp.bits.Opcode)==CCHIOpcode.Comp.opcode)
          demandComps+=((n(rsp.bits.TxnID),n(rsp.bits.Resp),n(rsp.bits.DBID)))
          upAck=Some(n(rsp.bits.DBID))
          println(s"PF_DIRECT_COMP cycle=$cycle txn=${n(rsp.bits.TxnID)} resp=${n(rsp.bits.Resp)}")
        }
        val port=dut.io.t1p.head.DnDAT
        if(b(port.valid)&&b(port.ready)){
          val f=port.bits
          demandData+=((n(f.TxnID),n(f.DataID).toInt,n(f.Data),n(f.Resp),n(f.DBID)))
          println(s"SC_DEMAND_DAT cycle=$cycle txn=${n(f.TxnID)} id=${n(f.DataID)} resp=${n(f.Resp)} dbid=${n(f.DBID)} data=0x${n(f.Data).toString(16)}")
          if(n(f.DataID)==1)upAck=Some(n(f.DBID))
        }
      }
      for(port<-dut.io.t1p)if(b(port.DnSNP.valid)&&b(port.DnSNP.ready)) {
        // ReadOnce never installs an upstream coherent copy.
        up.driveUpSnpResp(SnpTxnID(n(port.DnSNP.bits.TxnID)),n(port.DnSNP.bits.SrcID))
      }
      if(replacementID>=0 && currentCase=="sf-dirty-peers-target"){
        val pendingTail=datQ.exists(d=>d.txn==replacementID&&d.id==2)
        // The snoop and refill allocation are emitted in the same MainPipe
        // cycle; inspect the registered entry starting on the following cycle.
        if(pendingTail && cycle>snoopEvents.last._1){
          assert(dut.hnRefills.exists(e=>b(e.valid)&&n(e.task.reqID)==replacementID&& !b(e.state.w_snpRsp)),
            "R1: multi-peer dirty victim released or completed snoops before peer tail")
          assert(!b(dut.hnRefillTask.valid)||n(dut.hnRefillTask.bits.reqID)!=replacementID,
            "R1: multi-peer dirty victim refilled before peer tail")
          replacementProtectedCycles+=1
        }
      }
      dn.stepWithCredits(cycle);cycle+=1
      if(reqFire)reqQ.dequeue();if(datFire){
        val d=datQ.dequeue();datDue.remove((d.src,d.txn,d.id))
        if(d.op==1){
          if(singleRNCapacityCheck){
            val pa=singleRNSnoops(d.txn)
            assert(d.src==0 && d.resp==0 && Set(0,2)(d.id) && !singleRNSnoopBeats(d.txn)(d.id))
            assert(d.data==singleRNDirtyData.getOrElse(pa,memory(pa))(d.id/2),"SF victim snoop data mismatch")
            singleRNSnoopBeats(d.txn)=singleRNSnoopBeats(d.txn)+d.id
          }
          println(s"PEER_DAT cycle=${cycle-1} src=${d.src} txn=${d.txn} id=${d.id} resp=${d.resp}")
        }
      };if(rspFire)rspQ.dequeue()
      if(memFire){val d=memQ.dequeue();memDatDue.remove((d.txn,d.id));readDelivered(d.txn)=readDelivered(d.txn)+d.id;println(s"MEM_READ_DAT cycle=${cycle-1} txn=${d.txn} id=${d.id}")}
      if(memRspFire){val r=memRspQ.dequeue();if(r.op==4){val w=writeCaptures.find(_.txn==r.txn).get;memory(w.pa)=Seq(w.beats(0),w.beats(2))};println(s"MEM_WRITE_RSP cycle=${cycle-1} opcode=${r.op} txn=${r.txn}")}
    }
    def waitFor(cond: =>Boolean):Unit={var c=0;while(!cond&&c<1000){tick();c+=1};assert(cond,s"timeout case=$currentCase cycle=$cycle LLCbusy=${b(dut.hn.busy)} l2valid=${dut.observation.dirProbeBySlice.head.map(x=>b(x.valid))} queues=${Seq(reqQ.size,datQ.size,rspQ.size,memQ.size,l2DatQ.size,ackQ.size)}")}
    def quiet:Boolean= autoAckTxn.isEmpty && scheduledReq.isEmpty && !b(dut.hn.busy)&&dut.observation.dirProbeBySlice.head.forall(x=> !b(x.valid))&&
      Seq(reqQ,datQ,rspQ,memQ,l2DatQ,l2RspQ,l2SnpQ,ackQ,memRspQ,splitEvents).forall(_.isEmpty)
    def drain():Unit={for(_<-0 until 15)tick();waitFor(quiet);for(_<-0 until 8)tick()}
    def request(op:Int,pa:BigInt,src:Int):BigInt={
      require(pa>=0&&pa<(BigInt(1)<<dut.hn.sn.tx.req.bits.addr.getWidth),"test address exceeds configured HN address width")
      setupTxn+=1;reqQ.enqueue(Req(op,pa,setupTxn,src,op==2||op==0x26||op==7||op==0x0c||op==0x42));BigInt(setupTxn)}
    def setupRead(pa:BigInt,src:Int,expected:Seq[BigInt],resp:Int=2,op:Int=0x26):Unit={
      val count=setupDat.size;val id=request(op,pa,src);waitFor(setupDat.size==count+2)
      val out=setupDat.drop(count).toSeq;assert(out.map(_.txn).forall(_==id)&&out.map(_.resp).forall(_==resp))
      assert(out.map(_.data)==expected&&out.map(_.id)==Seq(0,2))
      rspQ.enqueue(Rsp(2,out.head.db,src));drain()
    }
    def wb(pa:BigInt,src:Int,data:Seq[BigInt],resp:Int):Unit={
      val before=setupRsp.size;val id=request(0x1b,pa,src);waitFor(setupRsp.size==before+1)
      val (tid,op,db)=setupRsp.last;assert(tid==id&&op==5)
      datQ.enqueue(Dat(2,db,resp,data(0),0,src),Dat(2,db,resp,data(1),2,src));drain()
    }
    def evict(pa:BigInt,src:Int):Unit={val before=setupRsp.size;val id=request(0x0d,pa,src)
      waitFor(setupRsp.size==before+1);assert(setupRsp.last._1==id&&setupRsp.last._2==4);drain()}
    var upTxn=0
    def readBack(pa:BigInt,data:Seq[BigInt]):Unit={
      for(pass<-0 until 2){
        upTxn+=1;val req=UpRequestSpec(MasterId.t4p0,upTxn,cfg.upstream.type4.head.nid,0,CCHIOpcode.ReadOnce.opcode,pa,expCompData=true)
        up.driveRead(req);waitFor(b(dut.io.t4p.head.UpREQ.ready));tick();up.clearUpReq()
        val out=mutable.ArrayBuffer.empty[(Int,BigInt)]
        var c=0
        while(out.size<2&&c<300){
          val port=dut.io.t4p.head.DnDAT
          if(b(port.valid)&&b(port.ready)){assert(n(port.bits.TxnID)==upTxn);out+=((n(port.bits.DataID).toInt,n(port.bits.Data)))}
          tick();c+=1
        }
        assert(out.toSeq==Seq((0,data(0)),(1,data(1))),s"ReadOnce PF/DS readback pass=$pass pa=$pa got=$out")
        drain()
      }
    }
    def prefetch(name:String,pa:BigInt,data:Seq[BigInt],resp:Int,expectedReads:Int,expectedSnps:Int,doReadBack:Boolean=true)(check:Query=>Unit):Unit={
      require(pa>=0&&pa<(BigInt(1)<<dut.hn.sn.tx.req.bits.addr.getWidth),"test address exceeds configured HN address width")
      currentCase=name;println(s"CASE_BEGIN name=$name rns=$rns cycle=$cycle")
      val r0=l2Reqs;val m0=memReads;val w0=memWrites;val s0=snps;val st0=stores.size;val a0=compAcks;val last0=lastCount;val d0=outputs.size;val q0=queries.size
      val ev0=singleRNEvictions.size
      currentPA=pa;currentExpected=data;currentExpectedResp=resp
      expectedByPA(pa)=(data,resp)
      val fb0=firstBeatStalls;val sb0=secondBeatStalls
      // R1 now waits for the slow peer's tail before producing CompData.
      // Keep first-beat backpressure active through that longer wait.
      stallUntil=cycle+(if(stressSeed.nonEmpty)300 else if(name.startsWith("two-shared-peers"))100 else 40)
      val recv=dut.io.pfRecv.get;recv.addr_valid.poke(true.B);recv.pf_en.poke(true.B);recv.addr.poke(pa.U)
      recv.pf_source.poke(MemReqSource.Prefetch2L2BOP.id.U);tick();recv.addr_valid.poke(false.B)
      waitFor(stores.size==st0+1);drain()
      val line=data(0)|(data(1)<<256)
      val expectedPFUnique = resp==2 && name!="returning-snoop-early-ack-long-gap"
      assert(stores.last==(pa,line,expectedPFUnique),s"PF actual data/permission mismatch ${stores.last}")
      val capacityWrites=if(singleRNCapacityCheck)singleRNEvictions.size-ev0 else 0
      assert(l2Reqs==r0+1&&memReads==m0+expectedReads&&memWrites==w0+capacityWrites&&snps==s0+expectedSnps&&compAcks==a0+1&&lastCount==last0+1,s"case=$name counters actual=${Seq(l2Reqs-r0,memReads-m0,memWrites-w0,snps-s0,compAcks-a0,lastCount-last0)} expected=1,$expectedReads,$capacityWrites,$expectedSnps,1,1")
      val out=outputs.drop(d0).filter(_.txn<128).toSeq;assert(out.map(_.resp).forall(_==resp)&&out.map(_.data)==data&&out.map(_.id)==Seq(0,2))
      val q=queries.drop(q0).find(q=>q.op==2&&q.addr==pa&& !q.refill).get;check(q)
      assert(dut.storedValid.zip(dut.storedLines).exists{case(v,l)=>b(v)&&n(l.blockPA)==(pa>>6)&&n(l.data)==line},"PF SRAM/register installation absent")
      if(name.startsWith("returning-snoop")&&args.contains("--check-shared-permission")) {
        val local=dut.storedValid.zip(dut.storedLines).find{case(v,l)=>b(v)&&n(l.blockPA)==(pa>>6)}.get._2
        val peerOut=setupDat.filter(d=>d.tgt==1).takeRight(2)
        assert(peerOut.size==2&&peerOut.forall(_.resp==1),"peer SC completion must actually arrive first")
        println(s"PF_PERMISSION_AFTER_SNPCLEAN case=$name pa=0x${pa.toString(16)} localUnique=${b(local.unique)} remoteResp=${peerOut.map(_.resp).toSeq} first=$seenFirst second=$seenSecond snoop=$seenSnoop compAck=$forwardedAck dataCorrect=true")
        assert(!b(local.unique),"KNOWN_PF_K3: SnpClean completed and remote RN received SC, but resident PF still grants unique")
      }
      postStoreCheck.foreach(_());postStoreCheck=None
      if(doReadBack) {
        val before=l2Reqs;readBack(pa,data);assert(l2Reqs==before,"PF/DS readback generated extra downstream request")
      }
      assert(firstBeatStalls>fb0&&secondBeatStalls>sb0,"both DAT beats must see actual backpressure")
      println(s"L2_LLC_CASE_PASS name=$name rns=$rns resp=$resp PD=0 bytes=64 memReads=${memReads-m0} memWrites=${memWrites-w0} snoops=${snps-s0} last=${lastCount-last0} compAck=${compAcks-a0} PF_AND_DS_READBACK=$doReadBack drained=true")
    }
    ReadCleanTestConfig.zero(dut.hn);up.initInputs();dn.initInputs()
    dut.holdIssue.foreach(_.poke(false.B))
    dut.io.pfRecv.get.poke(0.U.asTypeOf(dut.io.pfRecv.get));dut.log.dump.poke(false.B);dut.log.clean.poke(false.B)
    dut.hn.rn.rx.rsp.ready.poke(true.B);dut.hn.rn.rx.snp.ready.poke(true.B)
    dut.hn.sn.tx.req.ready.poke(true.B);dut.hn.sn.tx.dat.ready.poke(true.B)
    dut.reset.poke(true.B);dut.clock.step(8);dut.reset.poke(false.B);dn.activateRxLink()
    for(_<-0 until 160)tick()
    def clean(pa:BigInt)=Seq(BigInt("0123456789abcdef"*4,16)^pa^stressDataMask,BigInt("fedcba9876543210"*4,16)^pa^stressDataMask)
    def dirty(pa:BigInt)=clean(pa).map(_^BigInt("aa55aa55aa55aa55"*4,16))
    if(remaining.nonEmpty) {
      require(rns==3 || (remaining.contains("split-dynamic")&&rns==1) || (remaining.contains("parallel-interleave")&&rns==2) || (remaining.contains("sf-single-rn")&&rns==1),"incorrect RN configuration for remaining case")
      remaining.get match {
        case "pfbuf-replace" =>
          require(rns==3)
          def resident(pa:BigInt)=dut.storedValid.zip(dut.storedLines).exists{case(v,l)=>b(v)&&n(l.blockPA)==(pa>>6)}
          def residents= dut.storedValid.zip(dut.storedLines).collect{case(v,l) if b(v)=>n(l.blockPA)<<6}.toSet
          def replaced(before:Set[BigInt],incoming:BigInt):Set[BigInt]={
            val after=residents
            assert(before.size==2&&after.size==2&&after(incoming)&& !before(incoming))
            assert((before--after).size==1&&(after--before)==Set(incoming),
              "full replacement must evict exactly one resident and preserve the other")
            after
          }
          val a=BigInt(0x4800);val keep=a+64;val c=a+128;val d=a+192;val e=a+256
          for(pa<-Seq(a,keep,c,d,e))memory(pa)=clean(pa)
          for(pa<-Seq(a,keep,c)) {
            prefetch(s"replace-clean-UC-$pa",pa,clean(pa),2,1,0,doReadBack=false)(q=>assert(!q.self&& !q.clients))
          }
          val ucAfter=replaced(Set(a,keep),c)
          val ucVictim=(Set(a,keep)--ucAfter).head
          assert(!resident(ucVictim)&&resident(c)&&n(dut.occupancy)==2)
          // HN's SF can still list the RN after a silent clean eviction.
          // A real peer ReadClean must tolerate the real L2's no-data I reply
          // and recover the clean line from memory without any writeback.
          currentCase="replace-UC-stale-SF-snoop"
          val m0=memReads;val w0=memWrites;val s0=snps;val r0=l2Reqs
          val replies0=replacementSnoopReplies.size
          setupRead(ucVictim,1,clean(ucVictim),resp=1,op=2)
          val replies=replacementSnoopReplies.drop(replies0).toSeq
          assert(replies.size==1&&replies.head.resp==0,"evicted clean UC must reply SnpResp I")
          assert(memReads==m0+1&&memWrites==w0&&snps==s0+1&&l2Reqs==r0)
          assert(!resident(ucVictim)&&residents==ucAfter&&n(dut.occupancy)==2)
          println("PFBUF_REPLACE_UC_COHERENCE_PASS silentEviction=true staleSFSnoop=I memoryFallback=1 writebacks=0 unrelatedPreserved=true")

          currentCase="replace-SC-prepare-HN-dirty"
          setupRead(d,1,clean(d));wb(d,1,dirty(d),6)
          prefetch("replace-SC-HN-owns-dirty",d,dirty(d),1,0,0,doReadBack=false)(q=>
            assert(q.self&&q.dirty&&q.validAfter&&q.dirtyAfter))
          replaced(ucAfter,d)
          val dirtyWrites=memWrites
          var attempts=0
          while(resident(d)&&attempts<64){
            val incoming=e+64*attempts;memory(incoming)=clean(incoming)
            val before=residents
            prefetch(s"replace-SC-discard-clean-copy-$attempts",incoming,clean(incoming),2,1,0,doReadBack=false)(q=>assert(!q.self&& !q.clients))
            replaced(before,incoming)
            attempts+=1
          }
          assert(!resident(d)&&memWrites==dirtyWrites,"SC copy must be evicted before HN recovery")
          val beforeRecovery=residents
          // Re-fetch through the real L2/HN pair, while memory is still stale.
          // No data/dirty responsibility may have been lost with the PF copy.
          prefetch("replace-SC-recover-from-HN",d,dirty(d),1,0,0,doReadBack=false)(q=>
            assert(q.self&&q.dirty&&q.validAfter&&q.dirtyAfter&&q.retained))
          replaced(beforeRecovery,d)
          assert(resident(d)&&n(dut.occupancy)==2)
          assert(memory(d)==clean(d)&&memWrites==dirtyWrites)
          println("PFBUF_REPLACE_SC_COHERENCE_PASS HNDirtyRetained=true memoryStillStale=true latestDataRecovered=true recoveryMemoryReads=0 writebacks=0")
        case "cdp-deferred" =>
          val a=BigInt(0xc180);val data=clean(a);memory(a)=data
          currentCase=s"cdp-deferred-$cdpTiming"
          currentPA=a;currentExpected=data;currentExpectedResp=2;expectedByPA(a)=(data,2)
          ackDelay=0;extraBeatGap=160;stallUntil=cycle+40
          val out0=setupDat.size;var peerID=BigInt(-1)
          if(cdpTiming!="control")concurrentAtFirst=Some(()=>{
            setupTxn+=1;peerID=setupTxn;autoAckTxn=Some(peerID)
            reqQ.enqueue(Req(7,a,peerID,1,true))
          })
          val recv=dut.io.pfRecv.get
          recv.addr_valid.poke(true.B);recv.pf_en.poke(true.B);recv.addr.poke(a.U)
          recv.pf_source.poke(MemReqSource.Prefetch2L2CDP.id.U);tick();recv.addr_valid.poke(false.B)
          waitFor(seenSecond>=0 && (cdpTiming=="control" || setupDat.size==out0+2));drain()
          assert(l2Reqs==1 && lastCount==1 && compAcks==1 && memWrites==0)
          assert(cdpFullCycles.size==1,"fixture must complete exactly one prefetch line while activePrefetch defers scanning")
          // Between-beat invalidation clears pending before the full buffer
          // arrives. The other timings must still expose the pending buffer.
          if(cdpTiming=="between")assert(cdpDeferredCycles==0,"cancelled context must not remain pending at completion")
          else assert(cdpDeferredCycles>0,"fixture did not observe complete data deferred by activePrefetch")
          val cancelled=Set("between","fill","resident-edge")(cdpTiming)
          if(cancelled) {
            assert(cdpScans.isEmpty,"invalidated PF prefetch must not emit its old data or context")
            assert(cdpCaptured.isEmpty,"cancelled deferred scan must not reach actual capturedHalf")
          } else {
            assert(cdpScans.size==1,"expected exactly one CDP scan before late invalidation or without invalidation")
            assert(cdpCaptured.map(_._2).toSeq==data,"actual capturedHalf must consume both original halves in order")
          }
          val resident=dut.storedValid.zip(dut.storedLines).exists{case(v,l)=>b(v)&&n(l.blockPA)==(a>>6)}
          if(cdpTiming!="control") {
            val out=setupDat.drop(out0).toSeq
            assert(out.map(_.txn)==Seq(peerID,peerID) && out.map(_.id)==Seq(0,2) && out.map(_.data)==data && out.forall(_.resp==2))
            assert(cdpSnoopCycles.size==1 && !resident,"SnpUnique must remove/prevent the PF copy")
            assert(snoopEvents.size==1 && forwardedAck<snoopEvents.head._1,
              "real HN must receive CompAck before issuing its snoop")
            if(cdpTiming=="between")assert(cdpSnoopCycles.head<cdpFullCycles.head)
            if(cdpTiming=="fill")assert(cdpResidentAtSnoop==Seq(false) && cdpSnoopCycles.head==cdpFullCycles.head+1,
              "fill timing must accept invalidation on the fill edge immediately after complete data")
            if(cdpTiming=="resident-edge")assert(cdpResidentAtSnoop==Seq(true) && cdpSnoopCycles.head==cdpFullCycles.head+2,
              "resident-edge timing must invalidate the installed PF on the first idle deferred-scan opportunity")
            if(cdpTiming=="complete" || cdpTiming=="resident")assert(cdpScans.head._1<cdpSnoopCycles.head,
              "late invalidation must remain strictly after the TSHR scan")
            if(cdpTiming=="resident")assert(cdpResidentAtSnoop==Seq(true),"resident timing did not invalidate an installed PF line")
          } else assert(resident && cdpSnoopCycles.isEmpty)
          val afterInvalidation=cdpScans.exists(x=>cdpSnoopCycles.headOption.exists(_<=x._1))
          val capturedAfter=cdpCaptured.count(x=>cdpSnoopCycles.headOption.exists(_<x._1))
          println(s"CDP_DEFERRED_CANCEL_CHECK timing=$cdpTiming first=$seenFirst second=$seenSecond full=${cdpFullCycles.toSeq} compAck=$forwardedAck hnSnoop=${snoopEvents.map(_._1).toSeq} acceptedSnoop=${cdpSnoopCycles.toSeq} residentBeforeSnoop=${cdpResidentAtSnoop.toSeq} deferredCycles=$cdpDeferredCycles scanCycles=${cdpScans.map(_._1).toSeq} capturedCycles=${cdpCaptured.map(_._1).toSeq} scanAtOrAfterInvalidation=$afterInvalidation capturedAfterInvalidation=$capturedAfter cancellationExpected=$cancelled finalPFResident=$resident actualCapturedHalf=true overallValidationPassed=false")
        case "split-dynamic" =>
          for(isDirty<-Seq(false,true)){
            val a=BigInt(if(isDirty)0xb180 else 0xb100);memory(a)=clean(a)
            if(isDirty){currentCase="split-prepare-dirty";setupRead(a,0,clean(a));wb(a,0,dirty(a),6)}
            splitPending.clear();splitDelivered.clear();splitTxn=None;splitTemplate=None;splitAckCycle= -1;splitWaitCycles=0
            val data=if(isDirty)dirty(a)else clean(a)
            prefetch(s"split-dynamic-dirty=$isDirty",a,data,if(isDirty)1 else 2,if(isDirty)0 else 1,0){q=>
              if(isDirty)assert(q.self&&q.dirty&&q.validAfter&&q.dirtyAfter)
              else assert(!q.self&& !q.clients)
            }
            val ids=if(reverseTransport)Seq("D2","D0")else Seq("D0","D2")
            val expected=splitOrder match {
              case "rsp-first" => Seq("R")++ids
              case "rsp-middle" => Seq(ids.head,"R",ids.last)
              case "rsp-last" => ids++Seq("R")
            }
            assert(splitDelivered.map(_._1).toSeq==expected && splitWaitCycles>0 && splitAckCycle>splitDelivered.find(_._1=="R").get._2)
            if(splitOrder=="rsp-first")assert(splitAckCycle<splitDelivered.find(_._1.startsWith("D")).get._2,"response-first must exercise ACK before data")
            if(isDirty){
              splitTxn=None
              val q0=queries.size;setupRead(a,0,data,1,2)
              assert(queries.drop(q0).exists(q=>q.op==2&&q.self&&q.dirty&&q.retained),"split dirty responsibility not retained")
            }
            println(s"SPLIT_DYNAMIC_PASS rns=$rns dirty=$isDirty order=$splitOrder reverse=$reverseTransport delivered=$splitDelivered ack=$splitAckCycle waitCheckedCycles=$splitWaitCycles actualDataSepResp=2 actualRespSepData=1 PD0=true PF_AND_DS_READBACK=true dirtyRetained=$isDirty memWrites=0 drained=true overallValidationPassed=false")
            splitTxn=None
          }
        case "pf-samecycle" =>
          require(rns==3)
          val delay=args.find(_.startsWith("--snoop-delay=")).map(_.drop(14).toInt).getOrElse(2)
          val a=BigInt(0x3480);val other=BigInt(0x3500);val data=clean(a)
          memory(a)=data;memory(other)=clean(other)
          prefetch("pf-samecycle-unrelated",other,clean(other),2,1,0,doReadBack=false)(q=>assert(!q.self))
          prefetch("pf-samecycle-unique-resident",a,data,2,1,0,doReadBack=false)(q=>assert(!q.self))
          def resident(pa:BigInt)=dut.storedValid.zip(dut.storedLines).find{case(v,l)=>b(v)&&n(l.blockPA)==(pa>>6)}
          assert(resident(a).exists(x=>b(x._2.unique)) && resident(other).exists(x=>b(x._2.unique)))
          // Hold a genuine LLC SnpClean in the lossless host transport until
          // the selected send cycle. Only link timing changes; flits stay intact.
          currentCase="pf-samecycle-demand";snoopReleaseCycle=Int.MaxValue
          setupTxn+=1;val remote=BigInt(setupTxn);autoAckTxn=Some(remote)
          reqQ.enqueue(Req(2,a,remote,1,true))
          waitFor(l2SnpQ.nonEmpty)
          assert(l2SnpQ.size==1 && l2SnpQ.front.op==2 && l2SnpQ.front.addr==(a>>3))
          val r0=l2Reqs;val m0=memReads;val w0=memWrites;val remote0=setupDat.size
          captureDemand=true;sameCyclePA=Some(a);pfDirect=Some((a,CCHIOpcode.ReadShared.opcode,false))
          upTxn+=1
          up.driveRead(UpRequestSpec(MasterId.t1p0,upTxn,cfg.upstream.type1.head.nid,0,
            CCHIOpcode.ReadShared.opcode,a,expCompData=true))
          waitFor(b(dut.io.t1p.head.UpREQ.ready))
          snoopReleaseCycle=cycle+delay
          println(s"PF_SAMECYCLE_DEMAND_ACCEPT cycle=$cycle snoopRelease=$snoopReleaseCycle delay=$delay")
          tick();up.clearUpReq()
          waitFor(demandData.size==2 && setupDat.size==remote0+2);drain()
          captureDemand=false;pfDirect=None;sameCyclePA=None
          assert(sameCycleAccepted==sameCycleConsumed && sameCycleAccepted>=0)
          assert(pfDirectHits==1 && pfDirectRefills==1)
          assert(demandComps.isEmpty && demandData.map(_._1).forall(_==upTxn))
          assert(demandData.map(_._2).toSeq==Seq(0,1) && demandData.map(_._3).toSeq==data)
          assert(demandData.forall(_._4==1),"ReadShared must return SC/PD=0 after same-cycle downgrade")
          val remoteOut=setupDat.drop(remote0).toSeq
          assert(remoteOut.map(_.txn)==Seq(remote,remote) && remoteOut.map(_.id)==Seq(0,2))
          assert(remoteOut.map(_.data)==data && remoteOut.forall(_.resp==1),"remote requester must also receive SC/PD=0")
          assert(resident(a).isEmpty && resident(other).exists(x=>b(x._2.unique)) && n(dut.occupancy)==1)
          assert(l2Reqs==r0 && memReads==m0+1 && memWrites==w0)
          println(s"PF_SAMECYCLE_PASS accepted=$sameCycleAccepted consumed=$sameCycleConsumed localSC=true remoteSC=true PD0=true unrelatedUnique=true localDownstreamRequests=0 drained=true")
        case "pf-direct" =>
          val permission=args.find(_.startsWith("--pf-permission=")).get.drop(16)
          val kind=args.find(_.startsWith("--pf-op=")).get.drop(8)
          require(Set("sc","uc")(permission)&&Set("ru","mu","rs")(kind)&&rns==3)
          val a=BigInt(0x3480);val other=BigInt(0x3500)
          val data=if(permission=="sc")dirty(a) else clean(a)
          memory(a)=clean(a);memory(other)=clean(other)
          if(permission=="sc") {
            currentCase="pf-direct-prepare-retained-dirty"
            setupRead(a,1,clean(a));wb(a,1,data,6)
          }
          // Both helper calls leave PF resident; neither issues ReadOnce.
          prefetch("pf-direct-unrelated",other,clean(other),2,1,0,doReadBack=false)(q=>assert(!q.self))
          prefetch(s"pf-direct-$permission-resident",a,data,if(permission=="sc")1 else 2,
            if(permission=="sc")0 else 1,0,doReadBack=false)(q=>
              if(permission=="sc")assert(q.self&&q.dirty&&q.validAfter&&q.dirtyAfter) else assert(!q.self))
          def resident(pa:BigInt)=dut.storedValid.zip(dut.storedLines).exists{case(v,l)=>b(v)&&n(l.blockPA)==(pa>>6)}
          assert(resident(a)&&resident(other)&&n(dut.occupancy)==2)
          val op=kind match {
            case "ru"=>CCHIOpcode.ReadUnique.opcode
            case "mu"=>CCHIOpcode.MakeUnique.opcode
            case "rs"=>CCHIOpcode.ReadShared.opcode
          }
          val exclusive=kind!="rs"
          currentCase=s"pf-direct-$permission-$kind"
          val r0=l2Reqs;val q0=queries.size;val m0=memReads;val w0=memWrites;val d0=outputs.size
          expectedL2Opcode=if(kind=="mu")12 else 7
          expectedByPA(a)=(data,if(permission=="sc")6 else 2)
          pfDirect=Some((a,op,exclusive));captureDemand=true;upTxn+=1
          up.driveRead(UpRequestSpec(MasterId.t1p0,upTxn,cfg.upstream.type1.head.nid,0,op,a,expCompData=kind!="mu"))
          waitFor(b(dut.io.t1p.head.UpREQ.ready));tick();up.clearUpReq()
          if(kind=="mu")waitFor(demandComps.size==1) else waitFor(demandData.size==2)
          drain();captureDemand=false;pfDirect=None
          assert(pfDirectHits==1&&pfDirectRefills==(if(exclusive)0 else 1))
          assert(!resident(a)&&resident(other)&&n(dut.occupancy)==1,"PF deletion affected wrong address")
          assert(l2Reqs==r0+(if(exclusive)1 else 0),"missing original RU/MU or unexpected RS request")
          // A clean UC PF-only line has no HN self data. After discarding it,
          // RU must fetch the original line from memory; MU remains dataless.
          val demandMemoryReads=if(permission=="uc"&&kind=="ru")1 else 0
          assert(memReads==m0+demandMemoryReads&&memWrites==w0,
            s"PF fallback memory traffic reads=${memReads-m0} expected=$demandMemoryReads writes=${memWrites-w0}")
          if(exclusive) {
            val q=queries.drop(q0).filter(q=>q.addr==a&& !q.refill)
            assert(q.size==1&&q.head.op==expectedL2Opcode,"downstream request did not retain RU/MU opcode")
            if(permission=="sc")assert(q.head.self&&q.head.dirty&& !q.head.validAfter,"HN dirty self not withdrawn by legitimate exclusive request")
          }
          if(kind=="mu") {
            assert(demandComps.head._1==upTxn&&demandComps.head._2==2)
            assert(demandData.isEmpty&&outputs.size==d0,"MakeUnique unexpectedly received data")
          } else {
            assert(demandComps.isEmpty&&demandData.map(_._1).forall(_==upTxn))
            assert(demandData.map(_._2).toSeq==Seq(0,1)&&demandData.map(_._3).toSeq==data)
            assert(demandData.forall(_._4==(if(exclusive||permission=="uc")2 else 1)),"upstream response permission mismatch")
          }
          println(s"PF_DIRECT_PASS permission=$permission kind=$kind sameCycleRefill=${!exclusive} targetRemoved=true unrelatedPreserved=true downstreamOpcode=${if(exclusive)expectedL2Opcode else -1} downstreamRequests=${l2Reqs-r0} PFCompletion=${!exclusive} complete=true drained=true")
        case "sc-local-rs" | "sc-local-ru" =>
          val a=BigInt(0x3480);memory(a)=clean(a)
          currentCase="sc-demand-prepare-retained-dirty"
          setupRead(a,1,clean(a));wb(a,1,dirty(a),6)
          prefetch("sc-demand-real-L2-ReadClean",a,dirty(a),1,0,0)(q=>
            assert(q.self&&q.dirty&&q.validAfter&&q.dirtyAfter))
          val unique=remaining.contains("sc-local-ru")
          currentCase=remaining.get
          val r0=l2Reqs;val m0=memReads;val w0=memWrites;val s0=snps;val q0=queries.size
          expectedL2Opcode=if(unique)7 else 2
          expectedByPA(a)=(dirty(a),if(unique)6 else 1)
          captureDemand=true;upTxn+=1
          val op=if(unique)CCHIOpcode.ReadUnique.opcode else CCHIOpcode.ReadShared.opcode
          up.driveRead(UpRequestSpec(MasterId.t1p0,upTxn,cfg.upstream.type1.head.nid,0,op,a))
          waitFor(b(dut.io.t1p.head.UpREQ.ready));tick();up.clearUpReq()
          waitFor(demandData.size==2);drain();captureDemand=false
          assert(demandData.map(_._1).forall(_==upTxn)&&demandData.map(_._2).toSeq==Seq(0,1))
          assert(demandData.map(_._3).toSeq==dirty(a),"SC subsequent demand read stale or corrupt")
          assert(memReads==m0&&memWrites==w0&&snps==s0)
          if(unique){
            assert(l2Reqs==r0+1)
            val q=queries.drop(q0).find(q=>q.op==7&&q.addr==a&& !q.refill).get
            assert(q.self&&q.dirty&&q.mask==Seq(true,false,false)&&q.selfWrite&& !q.validAfter,
              "SC->RU did not transfer dirty responsibility and withdraw HN self")
          }else assert(l2Reqs==r0,"local SC ReadShared unexpectedly requested HN")
          println(s"SC_LOCAL_DEMAND_PASS kind=${if(unique)"RU"else"RS"} originalReadCleanSC=true originalPD0=true latestData=true newHNRequests=${l2Reqs-r0} memWrites=0 HNselfWithdrawn=$unique drained=true")
        case "sc-followup" =>
          val scenario=args.find(_.startsWith("--scenario=")).get.drop(11)
          require(Set("same-ru-wb","evict-rnsd","other-rc","other-rnsd","other-ru-wb","other-mu-wb","evict","weoe","cleaning")(scenario))
          val a=BigInt(0x3580);val original=dirty(a);val modified=original.map(_^BigInt("1122334455667788"*4,16))
          memory(a)=clean(a);currentCase=s"sc-followup-$scenario-prepare"
          setupRead(a,1,clean(a));wb(a,1,original,6)
          val realL2Initial=scenario=="other-ru-wb"||scenario=="other-mu-wb"
          if(realL2Initial)prefetch(s"$scenario-initial-real-L2-RC",a,original,1,0,0)(q=>assert(q.self&&q.dirty&&q.validAfter&&q.dirtyAfter))
          else {
            val q0=queries.size;val m0=memReads;val s0=snps;val w0=memWrites
            setupRead(a,1,original,1,2)
            val q=queries.drop(q0).find(q=>q.op==2&& !q.refill).get
            assert(q.self&&q.dirty&&q.validAfter&&q.dirtyAfter&&q.selfWrite)
            assert(memReads==m0&&snps==s0&&memWrites==w0)
            peer((a,1))=(1,original,false)
          }
          currentCase=s"sc-followup-$scenario"
          val q0=queries.size;val s0=snoopEvents.size;val m0=memReads;val w0=memWrites
          def query(op:Int)=queries.drop(q0).find(q=>q.addr==a&&q.op==op&& !q.refill).get
          def checkExclusive(op:Int,oldMask:Seq[Boolean]):Unit={
            val q=query(op)
            assert(q.self&&q.dirty&&q.mask==oldMask&&q.selfWrite&& !q.validAfter,"exclusive did not withdraw retained HN dirty self")
          }
          def noData(op:Int,ack:Boolean,resp:Int):Unit={
            val before=setupRsp.size;val id=request(op,a,1)
            waitFor(setupRsp.size==before+1)
            val (tid,r,db)=setupRsp.last
            assert(tid==id&&r==4&&setupResponseResp(id)==resp)
            if(ack){
              for(_<-0 until 40){tick();assert(dut.hnResponses.exists(e=>b(e.valid)&&n(e.task.reqID)==db&& !b(e.state.w_compack)),"dataless response released before ACK")}
              rspQ.enqueue(Rsp(2,db,1))
            }
            drain()
          }
          var finalData=original;var finalResp=1
          scenario match {
            case "same-ru-wb" | "evict-rnsd" =>
              if(scenario=="evict-rnsd"){
                evict(a,1);val q=query(0x0d);assert(q.self&&q.dirty&&q.sfWrite&& !q.sfMask(1))
              }
              val op=if(scenario=="same-ru-wb")7 else 0x26
              setupRead(a,1,original,6,op);checkExclusive(op,if(op==7)Seq(false,true,false)else Seq(false,false,false))
              assert(snoopEvents.size==s0&&memReads==m0&&memWrites==w0)
              wb(a,1,modified,6);finalData=modified
            case "other-rc" | "other-rnsd" =>
              val op=if(scenario=="other-rc")2 else 0x26
              setupRead(a,2,original,1,op);val q=query(op)
              assert(q.self&&q.dirty&&q.mask==Seq(false,true,false)&&q.validAfter&&q.dirtyAfter&&q.sfWrite&&q.sfMask==Seq(false,true,true))
              peer((a,2))=(1,original,false)
              assert(snoopEvents.size==s0&&memReads==m0&&memWrites==w0)
            case "other-ru-wb" | "other-mu-wb" =>
              val op=if(scenario=="other-ru-wb")7 else 0x0c
              if(op==7)setupRead(a,1,original,6,7) else noData(op,true,2)
              checkExclusive(op,Seq(true,false,false))
              val events=snoopEvents.drop(s0).toSeq
              assert(events.size==1&&events.head._2==(if(op==7)7 else 0x0a)&&events.head._3==a&&events.head._4==Seq(true,false,false))
              assert(memReads==m0&&memWrites==w0)
              wb(a,1,modified,6);finalData=modified
            case "evict" | "weoe" =>
              if(scenario=="evict")evict(a,1)else noData(0x42,true,0)
              val q=query(if(scenario=="evict")0x0d else 0x42)
              assert(q.self&&q.dirty&&q.retained&&q.sfWrite&& !q.sfMask(1))
              assert(snoopEvents.size==s0&&memReads==m0&&memWrites==w0)
            case "cleaning" =>
              memoryWritesEnabled=true;releaseWriteComp=true;expectedWriteData(a)=original
              noData(8,false,0);val q=query(8)
              assert(q.self&&q.dirty&&q.retained&&q.selfWrite&&q.validAfter&& !q.dirtyAfter)
              assert(memWrites==w0+1&&memory(a)==original&&snoopEvents.size==s0)
          }
          // For non-cleaning cases the dirty data remains newer than memory.
          if(scenario!="cleaning")assert(memory(a)==clean(a)&&memWrites==w0)
          prefetch(s"$scenario-final-actual-L2-RC",a,finalData,finalResp,0,0)(q=>{
            assert(q.self&&q.validAfter)
            if(scenario!="cleaning")assert(q.dirty&&q.dirtyAfter)else assert(!q.dirty&& !q.dirtyAfter)
          })
          println(s"SC_FOLLOWUP_PASS scenario=$scenario latestDataAtRealL2=true ReadCleanPD0=true writes=${memWrites-w0} finalHNdirty=${scenario!="cleaning"} drained=true")
        case "sc-capacity-rc" | "wb-urgent-bypass" =>
          val urgent=remaining.contains("wb-urgent-bypass")
          val a=BigInt(0x3680);val data=dirty(a);memory(a)=clean(a)
          currentCase=s"${remaining.get}-prepare-SC"
          setupRead(a,1,clean(a));wb(a,1,data,6);setupRead(a,1,data,1,2)
          peer((a,1))=(if(urgent)0 else 1,data,urgent)
          val snoop0=snoopEvents.size
          memoryWritesEnabled=true;holdWriteDBID=true;expectedWriteData(a)=data
          if(urgent)writeRequestPause=80
          for(k<-1 to 4){
            val f=(a^BigInt(0x400))+BigInt(k*0x800);memory(f)=clean(f)
            currentCase=s"${remaining.get}-capacity-fill-$k"
            setupRead(f,2,clean(f))
            if(k<4)wb(f,2,clean(f),2)
            else {
              val before=setupRsp.size;val id=request(0x1b,f,2);waitFor(setupRsp.size==before+1)
              assert(setupRsp.last._1==id&&setupRsp.last._2==5)
              val db=setupRsp.last._3
              datQ.enqueue(Dat(2,db,2,clean(f)(0),0,2),Dat(2,db,2,clean(f)(1),2,2))
            }
          }
          waitFor(writeCaptures.nonEmpty)
          assert(writeCaptures.size==1&&writeCaptures.head.pa==a,"capacity setup did not evict retained dirty A")
          assert(snoopEvents.size==snoop0,"self eviction unexpectedly invalidated retained SC peer")
          assert(memory(a)==clean(a)&&dut.hnMemory.exists(e=>b(e.valid)&& !b(e.state.w_dbid)))
          if(urgent)assert(writeRequestStalls==80,"write request backpressure window not reached")
          println(s"SC_RETAINED_SELF_EVICTED cycle=$cycle peerSCstillPresent=true dirtyAAtWriteBuffer=true memoryOld=true requestStalls=$writeRequestStalls")
          currentCase=remaining.get
          currentPA=a;currentExpected=data;currentExpectedResp=1;expectedByPA(a)=(data,1)
          val st0=stores.size;val q0=queries.size;val mr0=memReads;val by0=bypassBeats;val u0=urgentCycles
          stallUntil=cycle+40
          val recv=dut.io.pfRecv.get;recv.addr_valid.poke(true.B);recv.pf_en.poke(true.B);recv.addr.poke(a.U)
          recv.pf_source.poke(MemReqSource.Prefetch2L2BOP.id.U);tick();recv.addr_valid.poke(false.B)
          waitFor(stores.size==st0+1)
          assert(stores.last==(a,data(0)|(data(1)<<256),false)&&memReads==mr0&&memWrites==1)
          val q=queries.drop(q0).find(q=>q.op==2&&q.addr==a&& !q.refill).get
          assert(!q.self&&q.mask==Seq(false,true,false),"SC peer did not survive HN self eviction")
          if(urgent)assert(urgentCycles>u0&&bypassBeats==by0+2,"no genuine urgentRead write-buffer bypass")
          else assert(urgentCycles==u0&&bypassBeats==by0,"peer data path unexpectedly used urgentRead")
          val w=writeCaptures.head
          assert(w.beats.isEmpty&&memory(a)==clean(a))
          holdWriteDBID=false;waitFor(w.beats.size==2)
          for(_<-0 until 30){tick();assert(dut.hnMemory.exists(e=>b(e.valid)&&n(e.task.reqID)==w.txn&& !b(e.state.w_comp)),"write responsibility lost before Comp")}
          releaseWriteComp=true;drain();assert(memory(a)==data)
          readBack(a,data)
          println(s"SC_CAPACITY_READ_PASS urgent=$urgent realL2SC=true PD0=true latestDataAtPFAndDS=true independentCapacityWrites=1 requestStalls=$writeRequestStalls urgentCycles=${urgentCycles-u0} bypassBeats=${bypassBeats-by0} writeResponsibilityHeldUntilComp=true drained=true")
        case "sf-dirty-peers" =>
          val reverse=args.contains("--clean-first");val base=BigInt(0x3a00)
          currentCase="sf-dirty-peers-prepare"
          val lines=(0 until 4).map(k=>base+BigInt(k*0x800))
          for(a<-lines){
            memory(a)=clean(a);setupRead(a,1,clean(a))
            // RN1 legally modifies UC and retains SD when sharing with RN2.
            peer((a,1))=(3,dirty(a),false);setupRead(a,2,dirty(a),1)
            // Replacement SnpUnique invalidates both: RN1 hands dirty to HN.
            peer((a,1))=(4,dirty(a),false);peer((a,2))=(0,dirty(a),false)
          }
          peerOrderReverse=reverse;peerSpacing=stressVictimSpacing
          val target=base+BigInt(4*0x800);memory(target)=clean(target)
          val q0=queries.size;val s0=snoopEvents.size
          prefetch("sf-dirty-peers-target",target,clean(target),2,1,1)(q=>assert(!q.self&& !q.clients))
          val ev=snoopEvents.drop(s0).toSeq
          assert(ev.size==1&&ev.head._2==7&&lines.contains(ev.head._3)&&ev.head._4==Seq(false,true,true))
          val victim=ev.head._3
          val rf=queries.drop(q0).find(q=>q.refill&&q.addr==victim).get
          assert(rf.validAfter&&rf.dirtyAfter&&memWrites==0,"multi-peer dirty victim lost dirty responsibility")
          peerOrderReverse=false;peerSpacing=0
          prefetch("sf-dirty-victim-actual-L2-read",victim,dirty(victim),1,0,1)(q=>assert(q.self&&q.dirty&&q.validAfter&&q.dirtyAfter))
          assert(replacementProtectedCycles>40,"fixture did not exercise delayed multi-peer victim tail")
          println(s"R1_MULTI_PEER_DIRTY_VICTIM_PASS dirtyFirst=${!reverse} actualVictim=0x${victim.toString(16)} dirtyRetained=true latestDataAtRealL2=true PD0=true memWrites=0 protectedCycles=$replacementProtectedCycles noRefillOrReleaseBeforePeerTail=true")
        case "snpunique-early-ack" =>
          val a=BigInt(0x3780);val data=clean(a);memory(a)=data
          currentCase="returning-snoop-SnpUnique-early-ack"
          currentPA=a;currentExpected=data;currentExpectedResp=2;expectedByPA(a)=(data,2)
          ackDelay=0;extraBeatGap=stressSnoopGap;stallUntil=cycle+40
          val out0=setupDat.size;var peerID=BigInt(-1)
          concurrentAtFirst=Some(()=>{
            setupTxn+=1;peerID=setupTxn;autoAckTxn=Some(peerID)
            reqQ.enqueue(Req(7,a,peerID,1,true))
          })
          val recv=dut.io.pfRecv.get;recv.addr_valid.poke(true.B);recv.pf_en.poke(true.B);recv.addr.poke(a.U)
          recv.pf_source.poke(MemReqSource.Prefetch2L2BOP.id.U);tick();recv.addr_valid.poke(false.B)
          waitFor(seenSecond>=0&&setupDat.size==out0+2);drain()
          assert(concurrentStarted&&seenFirst>=0&&seenFirst<seenSnoop&&seenSnoop<seenSecond&&forwardedAck<seenSnoop,
            "fixture did not place genuine SnpUnique between actual L2 data beats after early ACK")
          val out=setupDat.drop(out0).toSeq
          assert(out.map(_.txn)==Seq(peerID,peerID)&&out.map(_.id)==Seq(0,2)&&out.map(_.data)==data&&out.forall(_.resp==2))
          assert(snoopEvents.size==1&&snoopEvents.head._2==7&&snoopEvents.head._3==a&&snoopEvents.head._4==Seq(true,false,false))
          assert(memWrites==0&&dut.hnResponses.forall(e=> !b(e.valid)))
          val residents=dut.storedValid.zip(dut.storedLines).filter{case(v,l)=>b(v)&&n(l.blockPA)==(a>>6)}
          println(s"SNPUNIQUE_EARLY_ACK_STATE first=$seenFirst ack=$forwardedAck snoop=$seenSnoop second=$seenSecond remoteRU_UC=true localPFresident=${residents.nonEmpty} localUnique=${residents.exists(x=>b(x._2.unique))} reqIDReuse=false multiPeer=false drained=true")
          assert(residents.isEmpty,"NEW_CORRECTNESS_SNPUNIQUE_LATE_PF_RESURRECTION: invalidating snoop completed but delayed tail installed old PF copy while remote RN holds UC")
          println("SNPUNIQUE_EARLY_ACK_CHARACTERIZED noLatePFResurrection=true remoteUC=true overallValidationPassed=false")
        case "replacement-tail-reuse" | "peer-tail-reuse" =>
          require(rns==3)
          val replacement=remaining.contains("replacement-tail-reuse")
          val targetB=BigInt(0x7240);memory(targetB)=clean(targetB)
          currentCase="R1-prepare-B";setupRead(targetB,1,clean(targetB))
          peer((targetB,1))=(1,clean(targetB),false)
          val original=if(replacement)BigInt(0x5a00)else BigInt(0x6180)
          val lines=(0 until 4).map(k=>BigInt(0x3a00)+BigInt(k*0x800))
          if(replacement){
            currentCase="R1-replacement-prepare-victims"
            for(pa<-lines){
              memory(pa)=clean(pa);setupRead(pa,1,clean(pa))
              peer((pa,1))=(3,dirty(pa),false);setupRead(pa,2,dirty(pa),1)
              peer((pa,1))=(4,dirty(pa),false);peer((pa,2))=(0,dirty(pa),false)
            }
          }else{
            currentCase="R1-prepare-A";memory(original)=clean(original)
            setupRead(original,1,clean(original));peer((original,1))=(1,clean(original),false)
            setupRead(original,2,clean(original),1);peer((original,2))=(1,clean(original),false)
            for(k<-0 until 4){
              val f=(original^BigInt(0x400))+BigInt((k+1)*0x800)
              memory(f)=clean(f);setupRead(f,1,clean(f));wb(f,1,clean(f),2)
            }
          }
          memory(original)=clean(original)
          currentCase=if(replacement)"R1-replacement-original"else"R1-original"
          currentPA=original;currentExpected=clean(original);currentExpectedResp=if(replacement)2 else 1
          expectedByPA(original)=(clean(original),currentExpectedResp)
          expectedByPA(targetB)=(clean(targetB),1)
          peerSpacing=stressRange(8,16,32);ackDelay=stressAckDelay;stallUntil=cycle+40
          val q0=queries.size;val s0=snoopEvents.size;val st0=stores.size;val ack0=compAcks;val r0=l2Reqs
          def startPrefetch(pa:BigInt):Unit={
            val recv=dut.io.pfRecv.get
            recv.addr_valid.poke(true.B);recv.pf_en.poke(true.B);recv.addr.poke(pa.U)
            recv.pf_source.poke(MemReqSource.Prefetch2L2BOP.id.U);tick();recv.addr_valid.poke(false.B)
          }
          startPrefetch(original)
          waitFor(withheldTail.nonEmpty&&datQ.isEmpty)
          val tail=withheldTail.get;val ev=snoopEvents.drop(s0).toSeq
          assert(ev.size==1&&ev.head._2==(if(replacement)7 else 2)&&ev.head._4==Seq(false,true,true))
          val victim=ev.head._3
          assert(if(replacement)lines.contains(victim)else victim==original)
          assert(tail.txn==r1OldID&&tail.src==2&&tail.id==2&&tail.resp==(if(replacement)0 else 1))
          assert(tail.data==(if(replacement)dirty(victim)(1)else clean(original)(1)))
          var tailProtected=0
          def checkPendingTail():Unit={
            assert(dut.hnRefills.exists(e=>b(e.valid)&&n(e.task.reqID)==r1OldID&& !b(e.state.w_snpRsp)),
              "R1: old refill released or peer completed before its tail")
            assert(!b(dut.hnRefillTask.valid)||n(dut.hnRefillTask.bits.reqID)!=r1OldID,
              "R1: old refill issued before peer tail")
            if(!replacement)assert(dut.hnResponses.exists(e=>b(e.valid)&&n(e.task.reqID)==r1OldID&& !b(e.state.w_snpRsp)),
              "R1: old response released or peer completed before its tail")
            tailProtected+=1
          }
          for(_<-0 until stressReuseCycles){checkPendingTail();tick()}
          val wrap=BigInt(1)<<dut.hnNextID.getWidth
          var filler=0
          // Keep the old transaction alive while the real pool naturally wraps.
          // Evicts complete independently; global drain would wait for this tail.
          while(n(dut.hnNextID)!=r1OldID){
            val count=setupRsp.size;val id=request(0x0d,BigInt(0xe000),1)
            var waited=0
            while(setupRsp.size==count&&waited<1000){checkPendingTail();tick();waited+=1}
            assert(setupRsp.size==count+1&&setupRsp.last._1==id&&setupRsp.last._2==4)
            for(_<-0 until 8){checkPendingTail();tick()}
            filler+=1;assert(BigInt(filler)<wrap,s"reqID did not naturally wrap within $wrap allocations")
          }
          println(s"R1_POOL_WRAPPED_WITH_OLD_TAIL_PENDING cycle=$cycle reqID=$r1OldID width=${dut.hnNextID.getWidth} fillers=$filler protectedCycles=$tailProtected")
          r1ReuseActive=true;startPrefetch(targetB)
          waitFor(b(dut.hnBusTask.valid)&&n(dut.hnBusTask.bits.reqID)==r1OldID)
          for(_<-0 until stressReuseCycles){
            checkPendingTail()
            assert(b(dut.hnBusTask.valid)&&n(dut.hnBusTask.bits.reqID)==r1OldID&& !b(dut.hnBusReady),
              "R1: new request entered MainPipe with old reqID still live")
            assert(withheldNew.isEmpty,"R1: new snoop issued with old reqID still live")
            r1BlockedCycles+=1;tick()
          }
          // Deliver the one legitimate old tail before allowing ID reuse. No
          // duplicate response is fabricated after the old transaction ends.
          datQ.enqueue(tail);withheldTail=None
          val tailCycle=cycle
          waitFor(withheldNew.size==2)
          val re=dut.hnResponses.find(e=>b(e.valid)&&n(e.task.reqID)==r1OldID).get
          val rf=dut.hnRefills.find(e=>b(e.valid)&&n(e.task.reqID)==r1OldID).get
          assert(re.beatValids.forall(x=> !b(x))&&rf.beatValids.forall(x=> !b(x)),
            "R1: old beats entered new transaction after reqID reuse")
          assert(re.snpBeatValids.forall(x=>n(x)==0)&&rf.snpBeatValids.forall(x=>n(x)==0))
          currentCase="R1-reuse";currentPA=targetB;currentExpected=clean(targetB);currentExpectedResp=1
          assert(withheldNew.map(_.src).toSeq==Seq(1,1)&&withheldNew.forall(_.txn==r1OldID))
          val before=outputs.count(_.txn<128)
          datQ.enqueue(withheldNew.head);waitFor(datQ.isEmpty)
          for(_<-0 until stressReuseCycles){
            assert(outputs.count(_.txn<128)==before,"R1: new transaction completed from old tail plus new first beat")
            assert(!stores.exists(_._1==targetB),"R1: old tail data installed in new PF entry")
            tick()
          }
          datQ.enqueue(withheldNew.last);withheldNew.clear()
          waitFor(stores.size==st0+2);drain()
          for((pa,unique)<-Seq((original,replacement),(targetB,false))){
            val data=clean(pa);val full=data(0)|(data(1)<<256)
            assert(stores.exists(_==(pa,full,unique)),s"R1: wrong PF data or permission for $pa")
            val beforeRead=l2Reqs;readBack(pa,data);assert(l2Reqs==beforeRead)
          }
          if(replacement)assert(queries.drop(q0).exists(q=>q.refill&&q.addr==victim&&q.validAfter&&q.dirtyAfter),
            "replacement victim lost retained dirty responsibility")
          assert(l2Reqs==r0+2&&compAcks==ack0+2&&memWrites==0&&r1BlockedCycles==stressReuseCycles)
          println(s"R1_LIFECYCLE_REUSE_PASS replacement=$replacement reqID=$r1OldID tailDelivered=$tailCycle tailProtectedCycles=$tailProtected blockedReuseCycles=$r1BlockedCycles naturalWrap=true newEntryEmpty=true newFirstBeatCannotComplete=true correctPFAndDS=true PD0=true dirtyRetained=$replacement ackProtectedCycles=$ackProtectedCycles drained=true")
        case "retained-and-order" =>
          // Dirty remote data is first collected by a legal RN2 ReadClean;
          // the actual L2 then reads retained dirty HN data with two peers.
          val a=BigInt(0x9080);memory(a)=clean(a)
          currentCase="prepare-retained-two-peers"
          setupRead(a,1,clean(a));peer((a,1))=(5,dirty(a),false)
          setupRead(a,2,dirty(a),1,2);peer((a,1))=(1,dirty(a),false);peer((a,2))=(1,dirty(a),false)
          prefetch("dirty-self-two-peers",a,dirty(a),1,0,0)(q=>
            assert(q.self&&q.dirty&&q.mask==Seq(false,true,true)&&q.validAfter&&q.dirtyAfter))
          val q0=queries.size;val w0=memWrites;val s0=snps;val m0=memReads
          setupRead(a,2,dirty(a),1,2)
          val q=queries.drop(q0).find(q=>q.op==2&&q.addr==a&& !q.refill).get
          assert(q.self&&q.dirty&&q.retained&&memWrites==w0&&snps==s0&&memReads==m0)
          println(s"RETAINED_DIRTY_LIFECYCLE_PASS pa=0x${a.toString(16)} L2receivedSC=true afterAckHNdirty=true peerReadSC=true memWrites=0")
          // Newly exercised transport order, using unchanged genuine LLC DAT.
          require(reverseTransport,"this case must use --reverse-transport")
          val c=BigInt(0x9140);memory(c)=clean(c)
          prefetch("reverse-UC",c,clean(c),2,1,0)(q=>assert(!q.self&& !q.clients))
          val d=BigInt(0x9180);memory(d)=clean(d);setupRead(d,1,clean(d));wb(d,1,dirty(d),6)
          prefetch("reverse-SC-retained-dirty",d,dirty(d),1,0,0)(q=>assert(q.self&&q.dirty&&q.validAfter&&q.dirtyAfter))
        case "parallel-l2" | "parallel-interleave" =>
          val addrs=Seq(BigInt(0xa100),BigInt(0xa140))
          currentCase="parallel-l2";val req0=l2Reqs;val st0=stores.size;val out0=outputs.size;val m0=memReads;val a0=compAcks
          stallUntil=cycle+130
          for(pa<-addrs){
            memory(pa)=clean(pa);expectedByPA(pa)=(clean(pa),2)
            val recv=dut.io.pfRecv.get;recv.addr_valid.poke(true.B);recv.pf_en.poke(true.B);recv.addr.poke(pa.U)
            recv.pf_source.poke(MemReqSource.Prefetch2L2BOP.id.U);tick();recv.addr_valid.poke(false.B)
            for(_<-0 until 3)tick()
          }
          waitFor(l2Reqs==req0+2)
          waitFor(dut.hnResponses.count(e=>b(e.valid))==2)
          println(s"PARALLEL_L2_OVERLAP cycle=$cycle liveResponses=2 txns=${requestAddr.filter(x=>addrs.contains(x._2)).keys.toSeq.sorted}")
          waitFor(stores.size==st0+2);drain()
          val out=outputs.drop(out0).filter(_.txn<128).toSeq
          assert(out.map(_.txn).distinct.size==2&&out.size==4&&memReads==m0+2&&compAcks==a0+2&&memWrites==0)
          for(pa<-addrs){
            val ds=out.filter(d=>requestAddr(d.txn)==pa);assert(ds.map(_.id)==Seq(0,2)&&ds.map(_.data)==clean(pa)&&ds.forall(_.resp==2))
            assert(stores.drop(st0).exists(x=>x==(pa,clean(pa)(0)|(clean(pa)(1)<<256),true)))
            val before=l2Reqs;readBack(pa,clean(pa));assert(l2Reqs==before)
          }
          if(remaining.contains("parallel-interleave")){
            val ts=interleavePending.map(_.txn).distinct.toSeq
            assert(interleaveDelivered.toSeq==Seq((ts(0),0),(ts(1),0),(ts(1),2),(ts(0),2)))
            println(s"PARALLEL_INTERLEAVE_PASS linkOrder=$interleaveDelivered distinctTxnIDs=2 latestDataAtPFAndDS=true PD0=true drained=true")
          }
          println(s"PARALLEL_L2_PASS distinctTxnIDs=2 distinctAddressData=true PF_AND_DS_READBACK=true memWrites=0 drained=true")
        case "early-ack-snoop" =>
          val a=BigInt(0xb180);memory(a)=clean(a)
          val out0=setupDat.size;var peerID=BigInt(-1)
          ackDelay=0;extraBeatGap=stressSnoopGap
          concurrentAtFirst=Some(()=>{setupTxn+=1;peerID=setupTxn;autoAckTxn=Some(peerID);reqQ.enqueue(Req(2,a,peerID,1,true))})
          postStoreCheck=Some(()=>{
            val peerOut=setupDat.drop(out0).toSeq
            assert(peerOut.size==2&&peerOut.forall(_.resp==1)&&peerOut.map(_.data)==clean(a))
            assert(seenFirst>=0&&seenFirst<seenSnoop&&seenSnoop<seenSecond,
              s"did not reach true between-beat snoop first=$seenFirst snoop=$seenSnoop second=$seenSecond")
            val line=dut.storedValid.zip(dut.storedLines).find{case(v,l)=>b(v)&&n(l.blockPA)==(a>>6)}.get._2
            assert(!b(line.unique),"SnpClean between DAT beats must downgrade the delayed PF fill")
            println(s"PF_INTERBEAT_SNPCLEAN_DOWNGRADE_PASS earlyAck=true first=$seenFirst snoop=$seenSnoop second=$seenSecond ack=$forwardedAck remoteSC=true PFunique=${b(line.unique)} dataCorrect=true")
          })
          prefetch("returning-snoop-early-ack-long-gap",a,clean(a),2,2,1)(q=>assert(!q.self))
        case "sf-multiple-peers" =>
          // Four SF ways, each with two legal SC sharers. HN remains clean.
          val base=BigInt(0xc200)
          currentCase="prepare-sf-two-peer-victims"
          for(k<-0 until 4){
            val a=base+BigInt(k*0x800);memory(a)=clean(a)
            setupRead(a,1,clean(a));peer((a,1))=(1,clean(a),false)
            setupRead(a,2,clean(a),1);peer((a,2))=(1,clean(a),false)
            peer((a,1))=(0,clean(a),false);peer((a,2))=(0,clean(a),false)
          }
          val target=base+BigInt(4*0x800);memory(target)=clean(target);peerSpacing=25
          prefetch("sf-two-peer-victim",target,clean(target),2,1,1)(q=>assert(!q.clients))
        case "capacity-writeback" =>
          // SF victims live in one SF set; four dirty HN lines occupy the
          // same HN set and the other SF set. All states are built by requests.
          val base=BigInt(0xd100)
          currentCase="prepare-independent-dirty-HN-victims"
          for(k<-0 until 4){
            val a=(base^BigInt(0x400))+BigInt(k*0x800);memory(a)=clean(a)
            setupRead(a,2,clean(a));wb(a,2,dirty(a),6);expectedWriteData(a)=dirty(a)
          }
          currentCase="prepare-clean-SF-victims"
          for(k<-0 until 4){
            val a=base+BigInt(k*0x800);memory(a)=clean(a)
            setupRead(a,1,clean(a));peer((a,1))=(0,clean(a),false)
          }
          val target=base+BigInt(4*0x800);memory(target)=clean(target)
          currentCase="capacity-writeback-and-forwarding"
          memoryWritesEnabled=true;memoryLatency=180;holdWriteDBID=true
          val req0=l2Reqs;val st0=stores.size;val reads0=memReads;val acks0=compAcks
          def startPF(pa:BigInt,data:Seq[BigInt],resp:Int):Unit={
            expectedByPA(pa)=(data,resp)
            val recv=dut.io.pfRecv.get;recv.addr_valid.poke(true.B);recv.pf_en.poke(true.B);recv.addr.poke(pa.U)
            recv.pf_source.poke(MemReqSource.Prefetch2L2BOP.id.U);tick();recv.addr_valid.poke(false.B)
          }
          startPF(target,clean(target),2)
          waitFor(writeCaptures.size==1&&stores.size==st0+1)
          val w=writeCaptures.head
          assert(blockedWriteCycles>0&&readDelivered(w.txn)==Set(0,2),"same reqID read/write window not reached")
          assert(memory(w.pa)==clean(w.pa)&&memRspQ.head.op==6&&holdWriteDBID)
          assert(dut.hnMemory.exists(e=>b(e.valid)&&n(e.task.reqID)==w.txn&& !b(e.state.w_dbid)))
          println(s"SAME_REQID_READ_WRITE_PASS cycle=$cycle txn=${w.txn} writePA=0x${w.pa.toString(16)} readPA=0x${target.toString(16)} blockedCycles=$blockedWriteCycles oldMemoryStillStale=true")
          val br0=bypassBeats;val mr0=memReads
          startPF(w.pa,dirty(w.pa),2)
          waitFor(stores.size==st0+2)
          assert(memReads==mr0&&bypassBeats==br0+2&&writeCaptures.head.beats.isEmpty)
          assert(stores.last._1==w.pa&&stores.last._2==(dirty(w.pa)(0)|(dirty(w.pa)(1)<<256)))
          println(s"WRITE_BUFFER_FORWARD_TO_L2_PASS cycle=$cycle pa=0x${w.pa.toString(16)} bypassBeats=${bypassBeats-br0} extraMemoryReads=0 memoryStillOld=true PFdataCorrect=true")
          holdWriteDBID=false
          waitFor(w.beats.size==2)
          for(_<-0 until 30)tick()
          assert(dut.hnMemory.exists(e=>b(e.valid)&&n(e.task.reqID)==w.txn&& !b(e.state.w_comp)),"write responsibility lost before Comp")
          assert(memory(w.pa)==clean(w.pa),"memory committed before delayed completion")
          println(s"CAPACITY_WRITE_RESPONSIBILITY_HELD cycle=$cycle txn=${w.txn} bothWriteBeats=true CompStillPending=true")
          releaseWriteComp=true;drain()
          assert(memory(w.pa)==dirty(w.pa)&&l2Reqs==req0+2&&memReads==reads0+1&&memWrites==1&&compAcks==acks0+2)
          for((pa,data)<-Seq((target,clean(target)),(w.pa,dirty(w.pa)))){
            val before=l2Reqs;readBack(pa,data);assert(l2Reqs==before)
          }
          println(s"CAPACITY_WRITEBACK_FORWARDING_PASS targetDataCorrect=true victimLatestDataAtMemory=true PF_AND_DS_READBACK=true independentCapacityWrites=1 readCleanExplicitWrites=0 drained=true")
        case "sf-single-rn" =>
          require(rns==1)
          for(isDirty<-Seq(false,true)){
            val base=BigInt(if(isDirty)0x4240 else 0x4200)
            val lines=(0 until 4).map(k=>base+BigInt(k*0x800))
            for(a<-lines){
              memory(a)=clean(a)
              if(isDirty){currentCase="prepare-single-rn-retained-dirty";setupRead(a,0,clean(a));wb(a,0,dirty(a),6);singleRNDirtyData(a)=dirty(a)}
              prefetch(s"prepare-single-rn-SF-dirty=$isDirty",a,if(isDirty)dirty(a)else clean(a),if(isDirty)1 else 2,if(isDirty)0 else 1,0)(q=>
                assert(if(isDirty)q.self&&q.dirty else !q.self&& !q.clients))
            }
            val target=base+BigInt(4*0x800);memory(target)=clean(target)
            val s0=snoopEvents.size;val q0=queries.size
            prefetch(s"single-rn-SF-replacement-dirty=$isDirty",target,clean(target),2,1,1)(q=>assert(!q.clients))
            val ev=snoopEvents.drop(s0).toSeq
            assert(ev.size==1&&ev.head._2==7&&lines.contains(ev.head._3)&&ev.head._4==Seq(true))
            val victim=ev.head._3
            val refill=queries.drop(q0).find(q=>q.refill&&q.addr==victim).get
            assert(refill.dirtyAfter==isDirty,"clean snoop return lost retained dirty state")
            println(s"SINGLE_RN_SF_VICTIM_PASS dirty=$isDirty victim=0x${victim.toString(16)} realL2SnpUnique=true HNdirtyAfter=${refill.dirtyAfter} memWrites=0")
            if(isDirty){
              val ((set,way),_)=singleRNSelf.find{case(_,l)=>l.pa==victim&&l.valid&&l.dirty}.get
              singleRNProtected=Some((victim,set,way))
              singleRNCapacityCheck=true;memoryWritesEnabled=true;releaseWriteComp=true
              prefetch("single-rn-dirty-victim-read-again",victim,dirty(victim),1,0,1)(q=>assert(q.self&&q.dirty&&q.dirtyAfter))
              assert(singleRNPending.isEmpty && writeCaptures.size==singleRNEvictions.size)
              for(w<-writeCaptures)assert(w.beats.keySet==Set(0,2)&&memory(w.pa)==singleRNDirtyData(w.pa))
              val retained=singleRNSelf((set,way))
              assert(retained.pa==victim&&retained.valid&&retained.dirty&&retained.retained&&memory(victim)==clean(victim))
              assert(quiet&&dut.hnMemory.forall(e=> !b(e.valid))&&dut.hnResponses.forall(e=> !b(e.valid)))
              println(s"SINGLE_RN_RETAINED_DIRTY_PASS cycle=$cycle pa=0x${victim.toString(16)} set=$set way=$way HNdirty=true SC=true PD=0 capacityWrites=${writeCaptures.size} latestVictimsAtMemory=true PF_AND_DS_READBACK=true CompAck=true drained=true")
              singleRNCapacityCheck=false;memoryWritesEnabled=false;singleRNProtected=None
            }
          }
        case "remote-dirty-lifecycle" =>
          val a=BigInt(0x5280);memory(a)=clean(a)
          currentCase="prepare-remote-dirty-lifecycle"
          setupRead(a,1,clean(a));peer((a,1))=(5,dirty(a),false)
          prefetch("remote-dirty-first-lifecycle-read",a,dirty(a),1,0,1)(q=>assert(!q.self&&q.mask(1)))
          peer((a,1))=(0,dirty(a),false) // next snoop is an invalidating SF replacement
          val s0=snoopEvents.size;val q0=queries.size
          for(k<-1 to 3){
            val f=a+BigInt(k*0x800);memory(f)=clean(f)
            prefetch(s"remote-lifecycle-legitimate-eviction-$k",f,clean(f),2,1,0)(q=>assert(!q.clients))
          }
          // SF's random LFSR runs every cycle. Apply legal capacity pressure
          // until it actually selects A. This case has 16 HN ways, so all
          // clean victim refills fit beside the retained dirty A.
          var k=4
          while(!snoopEvents.drop(s0).exists(_._3==a)&&k<=15){
            val f=a+BigInt(k*0x800);memory(f)=clean(f)
            prefetch(s"remote-lifecycle-legitimate-eviction-$k",f,clean(f),2,1,1)(q=>assert(!q.clients))
            k+=1
          }
          assert(snoopEvents.drop(s0).exists(_._3==a),"bounded SF pressure did not select A; fixture coverage incomplete")
          val old=snoopEvents.drop(s0).find(_._3==a).get
          assert(old._2==7&&old._4==Seq(true,true,false),"real L2 and former owner were not invalidated")
          val refill=queries.drop(q0).find(q=>q.refill&&q.addr==a).get
          assert(refill.self&&refill.dirty&&refill.dirtyAfter&&memWrites==0)
          prefetch("remote-dirty-second-actual-L2-read",a,dirty(a),1,0,1)(q=>assert(q.self&&q.dirty&&q.validAfter&&q.dirtyAfter))
          println(s"REMOTE_DIRTY_LIFECYCLE_PASS actualL2ReadCleanCountForA=2 retainedDirtyAfterLegitimateSnpUnique=true oldMemoryRemainsStale=${memory(a)==clean(a)} latestDataAtL2=true memWrites=0")
        case "compack-lifetime" =>
          val a=BigInt(0x62c0);memory(a)=clean(a);ackDelay=stressAckDelay
          val p0=ackProtectedCycles
          prefetch("compack-resource-lifetime",a,clean(a),2,1,0)(q=>assert(!q.self&& !q.clients))
          assert(ackProtectedCycles-p0>=200&&dut.hnResponses.forall(e=> !b(e.valid)))
          println(s"COMPACK_RESOURCE_LIFETIME_PASS protectedCycles=${ackProtectedCycles-p0} responseHeldUntilActualAck=true allEntriesDrained=true PF_AND_DS_READBACK=true")
        case other => sys.error(s"unknown remaining case $other")
      }
    } else {
    val a=BigInt(0x1000);memory(a)=clean(a)
    prefetch("memory-miss",a,clean(a),2,1,0)(q=>assert(!q.self&& !q.clients))
    val c=a+64;memory(c)=clean(c);setupRead(c,0,clean(c));wb(c,0,clean(c),2)
    prefetch("clean-self-no-peer",c,clean(c),2,0,0)(q=>assert(q.self&& !q.dirty&& !q.clients))
    val d=a+128;memory(d)=clean(d);setupRead(d,0,clean(d));wb(d,0,dirty(d),6)
    prefetch("dirty-self-no-peer",d,dirty(d),1,0,0)(q=>assert(q.self&&q.dirty&& !q.clients&&q.selfWrite&&q.validAfter&&q.dirtyAfter))
    // A subsequent query proves dirty retention after L2 reception and CompAck.
    if(rns>=1){
      val before=queries.size;val id=request(2,d,0);val od=setupDat.size;waitFor(setupDat.size==od+2)
      assert(setupDat.takeRight(2).map(_.data).toSeq==dirty(d)&&setupDat.takeRight(2).forall(_.resp==1))
      val q=queries.drop(before).find(q=>q.op==2&& !q.refill).get;assert(q.self&&q.dirty&&q.retained)
      rspQ.enqueue(Rsp(2,setupDat.last.db,0));drain()
    }
    if(rns>=2){
      val p=a+192;memory(p)=clean(p);setupRead(p,1,clean(p));peer((p,1))=(5,dirty(p),false)
      prefetch("remote-dirty-owner",p,dirty(p),1,0,1)(q=>assert(!q.self&&q.clients&&q.mask(1)))
      val pc=a+256;memory(pc)=clean(pc);setupRead(pc,1,clean(pc));peer((pc,1))=(1,clean(pc),false)
      prefetch("remote-clean-owner",pc,clean(pc),1,0,1)(q=>assert(!q.self&&q.clients&&q.mask(1)))
      val pn=a+320;memory(pn)=clean(pn);setupRead(pn,1,clean(pn));peer((pn,1))=(0,clean(pn),true)
      prefetch("peer-no-data-fallback",pn,clean(pn),1,1,1)(q=>assert(!q.self&&q.clients))
    }
    if(args.contains("--extended")) {
      // SF set conflicts: all victims belong to external RN1, while target
      // ReadClean comes from the actual L2. Each address has distinct payload.
      for(dirtyVictim<-Seq(false,true)) {
        currentCase=s"prepare-sf-conflict-dirty=$dirtyVictim"
        val base=BigInt(if(dirtyVictim)0x3200 else 0x3000)
        for(k<-0 until 4){
          val f=base+BigInt(k*0x800);memory(f)=clean(f);setupRead(f,1,clean(f))
          peer((f,1))=(if(dirtyVictim)4 else 0,if(dirtyVictim)dirty(f)else clean(f),false)
        }
        val target=base+BigInt(4*0x800);memory(target)=clean(target)
        prefetch(s"sf-conflict-dirty=$dirtyVictim",target,clean(target),2,1,1)(q=>assert(!q.clients))
      }

      // Shared/SD peer states are built by actual RN requests and snoop returns.
      require(rns==3,"extended uses two external RNs plus the real L2")
      for(dirtyOwner<-Seq(false,true);reversePeers<-Seq(false,true)) {
        currentCase=s"prepare-two-peers-dirty=$dirtyOwner-reverse=$reversePeers"
        val target=BigInt(if(dirtyOwner)0x8240 else 0x6180)+(if(reversePeers)64 else 0)
        val targetData=if(dirtyOwner)dirty(target)else clean(target)
        memory(target)=clean(target)
        setupRead(target,1,clean(target))
        // RNSD permits the dirty owner to retain SD (Resp=3, PD=0).
        peer((target,1))=(if(dirtyOwner)3 else 1,targetData,false)
        setupRead(target,2,targetData,1)
        peer((target,1))=(if(dirtyOwner)5 else 1,targetData,false)
        peer((target,2))=(1,targetData,false)
        // Evict only the HN clean copy: same HN set, opposite SF set (32 vs16).
        for(k<-0 until 4) {
          val f=(target^BigInt(0x400))+BigInt((k+1)*0x800)
          memory(f)=clean(f);setupRead(f,1,clean(f));wb(f,1,clean(f),2)
        }
        peerOrderReverse=reversePeers;peerSpacing=25
        prefetch(s"two-shared-peers-dirty=$dirtyOwner-reverse=$reversePeers",target,targetData,1,0,1) {q=>
          assert(!q.self&&q.clients&&q.mask==Seq(false,true,true),s"two-peer setup did not reach intended state $q")
        }
        peerOrderReverse=false;peerSpacing=0
      }
      // Real peer requests cause SnpClean at L2, first between data beats,
      // then after the second beat while the original CompAck is still held.
      for(whenAckPending<-Seq(false,true)) {
        val target=BigInt(if(whenAckPending)0x4740 else 0x4700);memory(target)=clean(target)
        val out0=setupDat.size;var concurrentID=BigInt(-1)
        ackDelay=100
        concurrentAtFirst=Some(()=>{
          setupTxn+=1;concurrentID=setupTxn;autoAckTxn=Some(concurrentID)
          scheduledReq.enqueue((cycle+(if(whenAckPending)16 else 0),Req(2,target,concurrentID,1,true)))
        })
        concurrentStarted=false;val snp0=concurrentSnoops
        prefetch(s"returning-snoop-ackPending=$whenAckPending",target,clean(target),2,2,1)(q=>assert(!q.self))
        assert(concurrentStarted&&setupDat.size==out0+2)
        assert(setupDat.takeRight(2).map(_.data).toSeq==clean(target)&&setupDat.takeRight(2).forall(_.resp==1))
        assert(concurrentSnoops==snp0+1)
        drain();ackDelay=30
        println(s"RETURNING_SNOOP_PASS ackPending=$whenAckPending peerReadClean=$concurrentID actualL2Snoops=1")
      }
    }
    }
    drain()
    if(remaining.nonEmpty)println(s"L2_OPENLLC_REMAINING_COMPLETED case=${remaining.get} knownK3=${remaining.contains("early-ack-snoop")} rns=$rns cycles=$cycle l2Requests=$l2Reqs memReads=$memReads memWrites=$memWrites snoops=$snps overallValidationPassed=false")
    else println(s"L2_OPENLLC_READCLEAN_PASS rns=$rns cycles=$cycle l2Requests=$l2Reqs memReads=$memReads memWrites=$memWrites snoops=$snps")
  }
}
