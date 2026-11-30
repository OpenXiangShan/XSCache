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

/** Two real endpoints. The host is a lossless, field-preserving CHI transport
  * between L2's credit link and Slice's Decoupled interface. It also models
  * memory and external RNs. No state is forced and no response data is invented
  * on the LLC -> L2 leg. Production RTL is unchanged. */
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
  val rxData = IO(Output(Vec(nMSHR, Valid(new oceanus.chi.bundle.CHIBundleDAT))))
  val last = IO(Output(Vec(nMSHR, Bool())))
  slice.tshrs.zipWithIndex.foreach { case(t,i) =>
    rxData(i) := BoringUtils.bore(t.io.DnRXDAT)
    last(i) := BoringUtils.bore(t.tshr_buffer_wen_last)
  }
}

object TestL2ReadCleanOpenLLC extends App with ChiselSim {
  Constantin.init(false)
  val rns = args.find(_.startsWith("--rns=")).map(_.drop(6).toInt).getOrElse(1)
  val reverseTransport = args.contains("--reverse-transport")
  val cfg = new L2Configuration(0, true, Seq(0), pfRecvEnable = true)
  val params = new Config((_,_,_) => {
    case L2ParamsKey => L2Params(mshrSize=8, ways=4, sets=32, replacement="plru", prefetchBufferEntries=2)
    case xscache.openLLC.OpenLLCParamKey => ReadCleanTestConfig(rns)(xscache.openLLC.OpenLLCParamKey).copy(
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
    case class Rsp(op:Int,txn:BigInt,src:Int=0,resp:Int=0,tgt:Int=0)
    case class Snp(op:Int,addr:BigInt,txn:BigInt,src:Int,dng:Boolean,ret:Boolean)
    case class Query(op:Int,addr:BigInt,self:Boolean,dirty:Boolean,clients:Boolean,mask:Seq[Boolean],retained:Boolean,
      selfWrite:Boolean,validAfter:Boolean,dirtyAfter:Boolean,sfWrite:Boolean,sfMask:Seq[Boolean],refill:Boolean)
    val reqQ=mutable.Queue.empty[Req];val datQ=mutable.Queue.empty[Dat];val rspQ=mutable.Queue.empty[Rsp]
    val memQ=mutable.Queue.empty[Dat];val l2DatQ=mutable.Queue.empty[Dat];val l2RspQ=mutable.Queue.empty[Rsp]
    val l2SnpQ=mutable.Queue.empty[Snp];val ackQ=mutable.Queue.empty[(Int,Rsp)]
    val setupDat=mutable.ArrayBuffer.empty[Dat];val setupRsp=mutable.ArrayBuffer.empty[(BigInt,Int,BigInt)]
    val queries=mutable.ArrayBuffer.empty[Query];val outputs=mutable.ArrayBuffer.empty[Dat]
    val stores=mutable.ArrayBuffer.empty[(BigInt,BigInt,Boolean)]
    val memory=mutable.Map.empty[BigInt,Seq[BigInt]]
    val peer=mutable.Map.empty[(BigInt,Int),(Int,Seq[BigInt],Boolean)]
    val requestAddr=mutable.Map.empty[BigInt,BigInt]
    val tshrBeats=mutable.Map.empty[Int,Set[Int]].withDefaultValue(Set.empty)
    var cycle=0;var setupTxn=128;var memReads=0;var memWrites=0;var snps=0;var l2Reqs=0;var compAcks=0
    var stallUntil=0;var ackDelay=30;var holdSecondUntil=0;var l2Accepted=0;var lastCount=0
    var upAck:Option[BigInt]=None
    var currentCase="init"
    var held:Option[Dat]=None
    var reversePending:Option[Dat]=None
    var peerOrderReverse=false
    var peerSpacing=0
    var currentExpected=Seq.empty[BigInt]
    var currentPA=BigInt(0)
    var currentExpectedResp=0
    var firstBeatStalls=0;var secondBeatStalls=0
    val datDue=mutable.Map.empty[(Int,BigInt,Int),Int]
    var concurrentAtFirst:Option[() => Unit]=None
    var concurrentStarted=false
    var concurrentSnoops=0
    var seenFirst= -1;var seenSecond= -1;var seenSnoop= -1;var forwardedAck= -1
    var autoAckTxn:Option[BigInt]=None
    val scheduledReq=mutable.Queue.empty[(Int,Req)]
    def tick():Unit={
      assert(cycle<20000,s"watchdog case=$currentCase")
      up.clearResponses();dn.clearResponses()
      upAck.foreach(x=>up.driveUpCompAck(UpDBID(x)));upAck=None
      // L2-generated flits enter the transport unchanged in semantic fields.
      if(b(dut.io.chi.txreq.flitv)) {
        val f=dut.io.chi.txreq.flit
        val q=Req(n(f.Opcode.get).toInt,n(f.Addr.get),n(f.TxnID.get),n(f.SrcID.get).toInt,
          n(f.ExpCompAck.get)!=0,n(f.MemAttr.get).toInt,n(f.SnpAttr_DoDWT.get)!=0)
        assert(q.op==2,s"real L2 PF generated opcode=${q.op} case=$currentCase")
        assert(q.src==0 && q.ack && q.snp)
        reqQ.enqueue(q);requestAddr(q.txn)=q.addr;l2Reqs+=1
        println(s"L2_REQ cycle=$cycle case=$currentCase opcode=${q.op} pa=0x${q.addr.toString(16)} txn=${q.txn} mem=${q.mem}")
      }
      if(b(dut.io.chi.txrsp.flitv)) {
        val f=dut.io.chi.txrsp.flit
        val r=Rsp(n(f.Opcode.get).toInt,n(f.TxnID.get),n(f.SrcID.get).toInt,n(f.Resp.get).toInt,n(f.TgtID.get).toInt)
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
      while(scheduledReq.headOption.exists(_._1<=cycle))reqQ.enqueue(scheduledReq.dequeue()._2)
      // Supply only genuine LLC output flits to L2; honour its link credits.
      if(l2DatQ.nonEmpty && dn.canDriveRxDat) {
        val d=l2DatQ.dequeue();val f=dut.io.chi.rxdat.flit
        f.poke(0.U.asTypeOf(f));dut.io.chi.rxdat.flitv.poke(true.B);dut.io.chi.rxdat.flitpend.poke(true.B)
        f.Opcode.get.poke(d.op.U);f.TxnID.get.poke(d.txn.U);f.Resp.get.poke(d.resp.U)
        f.Data.get.poke(d.data.U);f.DataID.get.poke(d.id.U);f.SrcID.get.poke(d.src.U);f.TgtID.get.poke(d.tgt.U)
        f.HomeNID.get.poke(d.home.U);f.DBID.get.poke(d.db.U);f.BE.get.poke(((BigInt(1)<<32)-1).U)
        l2Accepted+=1;if(d.id==0)seenFirst=cycle else seenSecond=cycle;println(s"L2_LINK_DAT cycle=$cycle case=$currentCase txn=${d.txn} id=${d.id} resp=${d.resp} data=0x${d.data.toString(16)}")
      }
      if(l2RspQ.nonEmpty && dn.canDriveRxRsp) {
        val d=l2RspQ.dequeue();val f=dut.io.chi.rxrsp.flit
        f.poke(0.U.asTypeOf(f));dut.io.chi.rxrsp.flitv.poke(true.B);dut.io.chi.rxrsp.flitpend.poke(true.B)
        f.Opcode.get.poke(d.op.U);f.TxnID.get.poke(d.txn.U);f.Resp.get.poke(d.resp.U)
        f.SrcID.get.poke(d.src.U);f.TgtID.get.poke(d.tgt.U)
      }
      if(l2SnpQ.nonEmpty && dn.canDriveRxSnp) {
        val s=l2SnpQ.dequeue();val f=dut.io.chi.rxsnp.flit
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
      dut.hn.sn.rx.dat.valid.poke(memQ.nonEmpty.B)
      memQ.headOption.foreach {d=>val f=dut.hn.sn.rx.dat.bits
        f.poke(0.U.asTypeOf(f));f.opcode.poke(d.op.U);f.txnID.poke(d.txn.U);f.resp.poke(d.resp.U)
        f.data.poke(d.data.U);f.dataID.poke(d.id.U)
      }
      val reqFire=b(dut.hn.rn.tx.req.valid)&&b(dut.hn.rn.tx.req.ready)
      val datFire=b(dut.hn.rn.tx.dat.valid)&&b(dut.hn.rn.tx.dat.ready)
      val rspFire=b(dut.hn.rn.tx.rsp.valid)&&b(dut.hn.rn.tx.rsp.ready)
      val memFire=b(dut.hn.sn.rx.dat.valid)&&b(dut.hn.sn.rx.dat.ready)
      dut.hn.rn.rx.dat.ready.poke((cycle>=stallUntil && cycle>=holdSecondUntil && cycle%9>=4).B)
      if(b(dut.hn.query.valid)) {
        val q=dut.hn.query.bits;val d=dut.hn.directory;val w=dut.hn.writes
        val addr=(n(q.tag)<<10)|(n(q.set)<<6)
        queries+=Query(n(q.chiOpcode).toInt,addr,b(d.self.hit),b(d.self.meta.dirty),b(d.clients.hit),
          d.clients.meta.map(x=>b(x.valid)).toSeq,b(d.self.meta.readCleanShared),b(w.selfMetaWReq.valid),
          b(w.selfMetaWReq.bits.wmeta.valid),b(w.selfMetaWReq.bits.wmeta.dirty),b(w.clientMetaWReq.valid),
          w.clientMetaWReq.bits.wmeta.map(x=>b(x.valid)).toSeq,b(q.refillTask))
        println(s"LLC_QUERY cycle=$cycle case=$currentCase q=${queries.last}")
      }
      if(b(dut.hn.sn.tx.req.valid)&&b(dut.hn.sn.tx.req.ready)) {
        val f=dut.hn.sn.tx.req.bits;val op=n(f.opcode).toInt;val pa=n(f.addr)
        if(op==4){memReads+=1;val data=memory(pa);memQ.enqueue(Dat(4,n(f.txnID),2,data(0),0),Dat(4,n(f.txnID),2,data(1),2))}
        else {memWrites+=1;println(s"UNEXPECTED_MEM_WRITE cycle=$cycle op=$op pa=0x${pa.toString(16)}");sys.error("unexpected memory write; stop, preserve RTL")}
      }
      if(b(dut.hn.rn.rx.snp.valid)&&b(dut.hn.rn.rx.snp.ready)) {
        val f=dut.hn.rn.rx.snp.bits;val mask=dut.hn.snpMask.map(b).toSeq
        snps+=1;val pa=n(f.addr)<<3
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
              datQ.enqueue(d0,d2)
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
            assert(d.data==currentExpected(d.id/2),s"LLC data mismatch case=$currentCase DataID=${d.id}")
            assert(d.resp==currentExpectedResp,s"LLC response mismatch case=$currentCase actual=${d.resp} expected=$currentExpectedResp")
            assert(d.resp==1||d.resp==2,s"illegal ReadClean Resp/PD=${d.resp}")
            if(reverseTransport && d.id==0)reversePending=Some(d)
            else if(reverseTransport){l2DatQ.enqueue(d,reversePending.get);reversePending=None}
            else l2DatQ.enqueue(d)
          }
          if(d.id==0){
            holdSecondUntil=cycle+13
            if(d.txn<128)concurrentAtFirst.foreach{run=>concurrentAtFirst=None;concurrentStarted=true;run()}
          }
        } else {held=Some(d);if(d.txn<128){if(d.id==0)firstBeatStalls+=1 else secondBeatStalls+=1}}
      } else assert(held.isEmpty,"LLC DAT withdrawn under backpressure")
      if(b(dut.hn.rn.rx.rsp.valid)&&b(dut.hn.rn.rx.rsp.ready)) {
        val f=dut.hn.rn.rx.rsp.bits
        if(n(f.txnID)>=128)setupRsp+=((n(f.txnID),n(f.opcode).toInt,n(f.dbID)))
        else l2RspQ.enqueue(Rsp(n(f.opcode).toInt,n(f.txnID),n(f.srcID).toInt,n(f.resp).toInt,n(f.tgtID).toInt))
      }
      dut.rxData.zipWithIndex.foreach {case(v,i)=>if(b(v.valid)) {
        val f=v.bits;val id=n(f.DataID.get).toInt;val before=tshrBeats(i)
        assert(!before(id),s"duplicate TSHR beat=$id")
        val expectLast=before.nonEmpty
        assert(b(dut.last(i))==expectLast,s"TSHR last before=$before id=$id")
        if(expectLast){lastCount+=1;tshrBeats(i)=Set.empty}else tshrBeats(i)=before+id
        println(s"L2_TSHR_DAT cycle=$cycle tshr=$i id=$id last=$expectLast resp=${n(f.Resp.get)} data=0x${n(f.Data.get).toString(16)}")
      }}
      if(b(dut.stores.valid)) {
        val x=dut.stores.bits;stores+=((n(x.blockPA)<<6,n(x.data),b(x.unique)))
        println(s"L2_PF_STORE cycle=$cycle case=$currentCase pa=0x${stores.last._1.toString(16)} unique=${stores.last._3} data=0x${stores.last._2.toString(16)}")
      }
      for(port<-dut.io.t1p)if(b(port.DnSNP.valid)&&b(port.DnSNP.ready)) {
        // ReadOnce never installs an upstream coherent copy.
        up.driveUpSnpResp(SnpTxnID(n(port.DnSNP.bits.TxnID)),n(port.DnSNP.bits.SrcID))
      }
      dn.stepWithCredits(cycle);cycle+=1
      if(reqFire)reqQ.dequeue();if(datFire){val d=datQ.dequeue();datDue.remove((d.src,d.txn,d.id));if(d.op==1)println(s"PEER_DAT cycle=${cycle-1} src=${d.src} txn=${d.txn} id=${d.id} resp=${d.resp}")};if(rspFire)rspQ.dequeue();if(memFire)memQ.dequeue()
    }
    def waitFor(cond: =>Boolean):Unit={var c=0;while(!cond&&c<1000){tick();c+=1};assert(cond,s"timeout case=$currentCase cycle=$cycle LLCbusy=${b(dut.hn.busy)} l2valid=${dut.observation.dirProbeBySlice.head.map(x=>b(x.valid))} queues=${Seq(reqQ.size,datQ.size,rspQ.size,memQ.size,l2DatQ.size,ackQ.size)}")}
    def quiet:Boolean= autoAckTxn.isEmpty && scheduledReq.isEmpty && !b(dut.hn.busy)&&dut.observation.dirProbeBySlice.head.forall(x=> !b(x.valid))&&
      Seq(reqQ,datQ,rspQ,memQ,l2DatQ,l2RspQ,l2SnpQ,ackQ).forall(_.isEmpty)
    def drain():Unit={for(_<-0 until 15)tick();waitFor(quiet);for(_<-0 until 8)tick()}
    def request(op:Int,pa:BigInt,src:Int):BigInt={setupTxn+=1;reqQ.enqueue(Req(op,pa,setupTxn,src,op==2||op==0x26||op==7));BigInt(setupTxn)}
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
    def prefetch(name:String,pa:BigInt,data:Seq[BigInt],resp:Int,expectedReads:Int,expectedSnps:Int)(check:Query=>Unit):Unit={
      currentCase=name;println(s"CASE_BEGIN name=$name rns=$rns cycle=$cycle")
      val r0=l2Reqs;val m0=memReads;val w0=memWrites;val s0=snps;val st0=stores.size;val a0=compAcks;val last0=lastCount;val d0=outputs.size;val q0=queries.size
      currentPA=pa;currentExpected=data;currentExpectedResp=resp
      val fb0=firstBeatStalls;val sb0=secondBeatStalls
      stallUntil=cycle+40
      val recv=dut.io.pfRecv.get;recv.addr_valid.poke(true.B);recv.pf_en.poke(true.B);recv.addr.poke(pa.U)
      recv.pf_source.poke(MemReqSource.Prefetch2L2BOP.id.U);tick();recv.addr_valid.poke(false.B)
      waitFor(stores.size==st0+1);drain()
      val line=data(0)|(data(1)<<256)
      assert(stores.last==(pa,line,resp==2),s"PF actual data/permission mismatch ${stores.last}")
      assert(l2Reqs==r0+1&&memReads==m0+expectedReads&&memWrites==w0&&snps==s0+expectedSnps&&compAcks==a0+1&&lastCount==last0+1,s"case=$name counters actual=${Seq(l2Reqs-r0,memReads-m0,memWrites-w0,snps-s0,compAcks-a0,lastCount-last0)} expected=1,$expectedReads,0,$expectedSnps,1,1")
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
      val before=l2Reqs;readBack(pa,data);assert(l2Reqs==before,"PF/DS readback generated extra downstream request")
      assert(firstBeatStalls>fb0&&secondBeatStalls>sb0,"both DAT beats must see actual backpressure")
      println(s"L2_LLC_CASE_PASS name=$name rns=$rns resp=$resp PD=0 bytes=64 memReads=${memReads-m0} memWrites=${memWrites-w0} snoops=${snps-s0} last=${lastCount-last0} compAck=${compAcks-a0} PF_AND_DS_READBACK=true drained=true")
    }
    ReadCleanTestConfig.zero(dut.hn);up.initInputs();dn.initInputs()
    dut.io.pfRecv.get.poke(0.U.asTypeOf(dut.io.pfRecv.get));dut.log.dump.poke(false.B);dut.log.clean.poke(false.B)
    dut.hn.rn.rx.rsp.ready.poke(true.B);dut.hn.rn.rx.snp.ready.poke(true.B)
    dut.hn.sn.tx.req.ready.poke(true.B);dut.hn.sn.tx.dat.ready.poke(true.B)
    dut.reset.poke(true.B);dut.clock.step(8);dut.reset.poke(false.B);dn.activateRxLink()
    for(_<-0 until 160)tick()
    def clean(pa:BigInt)=Seq(BigInt("0123456789abcdef"*4,16)^pa,BigInt("fedcba9876543210"*4,16)^pa)
    def dirty(pa:BigInt)=clean(pa).map(_^BigInt("aa55aa55aa55aa55"*4,16))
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
    drain();println(s"L2_OPENLLC_READCLEAN_PASS rns=$rns cycles=$cycle l2Requests=$l2Reqs memReads=$memReads memWrites=$memWrites snoops=$snps")
  }
}
