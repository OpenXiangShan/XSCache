package oceanus

import chisel3._
import chisel3.util._
import chisel3.util.experimental.BoringUtils
import chisel3.simulator.{ChiselSim, HasSimulator}
import freechips.rocketchip.diplomacy.LazyModule
import org.chipsalliance.cde.config.{Config, Parameters}
import oceanus.l2._
import oceanus.compactchi.CCHIOpcode
import utility._
import scala.collection.mutable

/** The existing Dummy AXI memory harness and a real L2, joined by a
  * field-preserving host transport. This has no retained dirty HN cache. */
class L2ReadCleanDummyTop(cfg: L2Configuration, rns: Int = 1)(implicit p: Parameters) extends PrefetchBufferTop(cfg) {
  val dummy = Module(LazyModule(new DummyReadCleanHarness(rns)).module)
  val hn = IO(dummy.io.cloneType)
  hn <> dummy.io
  val stores = IO(Output(Valid(new L2PrefetchBuffer.Line)))
  stores.valid := BoringUtils.bore(slice.prefetchBuffer.get.io.fill.valid) &&
    BoringUtils.bore(slice.prefetchBuffer.get.io.fill.ready)
  stores.bits := BoringUtils.bore(slice.prefetchBuffer.get.io.fill.bits)
  val last = IO(Output(Vec(nMSHR, Bool())))
  slice.tshrs.zipWithIndex.foreach { case(t,i) => last(i) := BoringUtils.bore(t.tshr_buffer_wen_last) }
}

object TestL2ReadCleanDummy extends App with ChiselSim {
  utility.Constantin.init(false)
  val rns = if(args.contains("--two-rns"))2 else 1
  val cfg = new L2Configuration(0, true, Seq(0), pfRecvEnable=true)
  val params = new Config((_,_,_) => {
    case L2ParamsKey => L2Params(mshrSize=8, ways=4, sets=32, replacement="plru", prefetchBufferEntries=2)
  }) ++ PrefetchBufferTestParams(2) ++ ReadCleanTestConfig(rns)
  implicit val simulator: HasSimulator = ReadCleanTestConfig.bounded
  simulate(new L2ReadCleanDummyTop(cfg,rns)(params)) { dut =>
    def b(x: Bool)=x.peek().litToBoolean
    def n(x: UInt)=x.peek().litValue
    val spec=CaseSpec("l2-readclean-dummy", UpConfig(Seq(MasterId.t1p0),
      ExplicitRequestStream(Seq.empty,Seq.empty),SnoopPolicy.SnpRespI),
      DnConfig(FixedLatency(25),FixedOutstanding(64),ImmediateCreditPolicy()),
      20000,(0,20000),Seq.empty)
    val up=new L2TopUpstreamModel(dut,spec)
    val dn=new L2TopDownstreamModel(dut,spec);dn.useExternalCHIOrdering()
    case class Req(op:BigInt,pa:BigInt,txn:BigInt,src:BigInt,tgt:BigInt,mem:BigInt)
    case class Dat(op:BigInt,txn:BigInt,src:BigInt,tgt:BigInt,db:BigInt,home:BigInt,resp:BigInt,id:BigInt,data:BigInt)
    val reqQ=mutable.Queue.empty[Req];val ackQ=mutable.Queue.empty[(Int,BigInt,BigInt,BigInt)]
    val datQ=mutable.Queue.empty[Dat];val received=mutable.ArrayBuffer.empty[Dat]
    val data=if(rns==2)Seq(BigInt("deadbeef12345678"*4,16),BigInt("abcdef9876543210"*4,16))
      else Seq(BigInt("12345678",16),BigInt("76543210",16))
    // The external RN starts as a dirty owner; the actual requester L2 is empty.
    // Reuse the established Dummy dirty-snoop model; never synthesize its return.
    val peerQ=mutable.Queue.empty[(Int,BigInt,Int,BigInt)]
    var peerSent=0;var snoops=0;var ackForwarded=0;var heldDirtyCycles=0
    var held:Option[Dat]=None
    var cycle=0;var reqs=0;var acks=0;var fills=0;var lasts=0;var stalls=0;var holdUntil=0
    def tick():Unit={
      assert(cycle<3000,"Dummy/L2 watchdog")
      up.clearResponses();dn.clearResponses()
      if(b(dut.io.chi.txreq.flitv)){
        val f=dut.io.chi.txreq.flit
        assert(n(f.Opcode.get)==2&&n(f.SrcID.get)==0&&n(f.ExpCompAck.get)==1&&n(f.SnpAttr_DoDWT.get)==1)
        reqQ.enqueue(Req(n(f.Opcode.get),n(f.Addr.get),n(f.TxnID.get),n(f.SrcID.get),n(f.TgtID.get),n(f.MemAttr.get)))
        reqs+=1;println(s"DUMMY_REAL_L2_REQ cycle=$cycle opcode=2 txn=${n(f.TxnID.get)}")
      }
      if(b(dut.io.chi.txrsp.flitv)){
        val f=dut.io.chi.txrsp.flit;assert(n(f.Opcode.get)==2)
        assert(received.nonEmpty&&n(f.TxnID.get)==received.head.db&&n(f.TgtID.get)==received.head.home,"Dummy CompAck identity")
        ackQ.enqueue((cycle+30,n(f.TxnID.get),n(f.SrcID.get),n(f.TgtID.get)));acks+=1
      }
      assert(!b(dut.io.chi.txdat.flitv),"unexpected requester L2 data response")
      val rn=dut.hn.rn(0)
      rn.tx.req.valid.poke(reqQ.nonEmpty.B)
      reqQ.headOption.foreach{q=>val f=rn.tx.req.bits
        f.poke(0.U.asTypeOf(f));f.opcode.poke(q.op.U);f.addr.poke(q.pa.U);f.txnID.poke(q.txn.U)
        f.srcID.poke(q.src.U);f.tgtID.poke((if(rns==2)BigInt(rns)else q.tgt).U);f.size.poke(6.U);f.expCompAck.poke(true.B);f.snpAttr.poke(true.B)
        f.memAttr.allocate.poke(((q.mem&8)!=0).B);f.memAttr.cacheable.poke(((q.mem&4)!=0).B)
        f.memAttr.device.poke(((q.mem&2)!=0).B);f.memAttr.ewa.poke(((q.mem&1)!=0).B)
      }
      val ackReady=ackQ.headOption.exists(_._1<=cycle)
      rn.tx.rsp.valid.poke(ackReady.B)
      ackQ.headOption.foreach{case(_,db,src,tgt)=>val f=rn.tx.rsp.bits
        f.poke(0.U.asTypeOf(f));f.opcode.poke(2.U);f.txnID.poke(db.U);f.srcID.poke(src.U);f.tgtID.poke(tgt.U)
      }
      var peerFire=false
      if(rns==2){
        val p=dut.hn.rn(1)
        assert(!b(p.rx.dat.valid)&& !b(p.rx.rsp.valid),"unexpected external RN completion")
        if(b(p.rx.snp.valid)&&b(p.rx.snp.ready)){
          val f=p.rx.snp.bits
          assert(n(f.opcode)==2&&b(f.doNotGoToSD)&&n(f.addr)==BigInt(0x3880>>3)&&n(f.srcID)==rns)
          snoops+=1;assert(snoops==1)
          peerQ.enqueue((cycle+4,n(f.txnID),0,n(f.srcID)),(cycle+29,n(f.txnID),2,n(f.srcID)))
          println(s"DUMMY_DIRTY_PEER_SNPCLEAN cycle=$cycle txn=${n(f.txnID)} initialOwnerUD=true returnSC_PD=true")
        }
        val available=peerQ.headOption.exists(_._1<=cycle)
        p.tx.dat.valid.poke(available.B)
        peerQ.headOption.foreach{case(_,txn,id,tgt)=>val f=p.tx.dat.bits
          f.poke(0.U.asTypeOf(f));f.opcode.poke(1.U);f.txnID.poke(txn.U);f.srcID.poke(1.U);f.tgtID.poke(tgt.U)
          f.resp.poke(5.U);f.dataID.poke(id.U);f.data.poke(data(id/2).U);f.be.poke(((BigInt(1)<<32)-1).U)
        }
        peerFire=b(p.tx.dat.valid)&&b(p.tx.dat.ready)
        if(peerFire)println(s"DUMMY_DIRTY_PEER_DAT cycle=$cycle id=${peerQ.head._3} resp=5")
        if(peerSent<2)assert(!b(rn.rx.dat.valid),"Dummy requester response preceded peer tail")
      }
      rn.rx.dat.ready.poke((cycle>=holdUntil&&cycle%9>=4).B)
      assert(!b(rn.rx.snp.valid)&& !b(rn.rx.rsp.valid),"unexpected Dummy snoop or response")
      val reqFire=b(rn.tx.req.valid)&&b(rn.tx.req.ready)
      val ackFire=b(rn.tx.rsp.valid)&&b(rn.tx.rsp.ready)
      if(b(rn.rx.dat.valid)){
        val f=rn.rx.dat.bits
        val raw=Dat(n(f.opcode),n(f.txnID),n(f.srcID),n(f.tgtID),n(f.dbID),n(f.homeNID),n(f.resp),n(f.dataID),n(f.data))
        held.foreach(x=>assert(x==raw,"Dummy DAT changed under backpressure"))
        if(!b(rn.rx.dat.ready))held=Some(raw)else held=None
        if(b(rn.rx.dat.ready)){
          val f=rn.rx.dat.bits
          val d=Dat(n(f.opcode),n(f.txnID),n(f.srcID),n(f.tgtID),n(f.dbID),n(f.homeNID),n(f.resp),n(f.dataID),n(f.data))
          assert(d.op==4&&d.resp==1&&d.data==data((d.id/2).toInt))
          received+=d;datQ.enqueue(d);if(d.id==0)holdUntil=cycle+20
          println(s"DUMMY_ORIGINAL_DAT cycle=$cycle txn=${d.txn} id=${d.id} resp=${d.resp} db=${d.db} home=${d.home} data=${d.data}")
        }else stalls+=1
      }
      if(datQ.nonEmpty&&dn.canDriveRxDat){
        val d=datQ.dequeue();val f=dut.io.chi.rxdat.flit
        f.poke(0.U.asTypeOf(f));dut.io.chi.rxdat.flitv.poke(true.B);dut.io.chi.rxdat.flitpend.poke(true.B)
        f.Opcode.get.poke(d.op.U);f.TxnID.get.poke(d.txn.U);f.SrcID.get.poke(d.src.U);f.TgtID.get.poke(d.tgt.U)
        f.DBID.get.poke(d.db.U);f.HomeNID.get.poke(d.home.U);f.Resp.get.poke(d.resp.U)
        f.DataID.get.poke(d.id.U);f.Data.get.poke(d.data.U);f.BE.get.poke(((BigInt(1)<<32)-1).U)
      }
      if(b(dut.stores.valid)){
        val f=dut.stores.bits;fills+=1
        assert(n(f.blockPA)==BigInt(0x3880>>6)&&n(f.data)==(data(0)|(data(1)<<256))&& !b(f.unique))
        println(s"DUMMY_REAL_L2_PF_STORE cycle=$cycle complete512b=true unique=false")
      }
      lasts+=dut.last.count(b)
      if(rns==1)assert(n(dut.hn.awCount)==0&&n(dut.hn.wCount)==0)
      else {
        assert(n(dut.hn.awCount)<=1&&n(dut.hn.wCount)<=2)
        if(!b(dut.hn.allowB)&&ackForwarded==1&&n(dut.hn.wCount)==2){
          assert(b(dut.hn.busy),"Dummy dirty responsibility released before AXI B")
          heldDirtyCycles+=1
        }
      }
      dn.stepWithCredits(cycle);cycle+=1
      if(reqFire)reqQ.dequeue();if(ackFire){ackQ.dequeue();ackForwarded+=1}
      if(peerFire){peerQ.dequeue();peerSent+=1}
    }
    def waitFor(cond: =>Boolean):Unit={var i=0;while(!cond&&i<500){tick();i+=1};assert(cond,s"Dummy/L2 timeout cycle=$cycle")}
    def quiet:Boolean= !b(dut.hn.busy)&&reqQ.isEmpty&&ackQ.isEmpty&&datQ.isEmpty&&peerQ.isEmpty&&dut.observation.dirProbeBySlice.head.forall(x=> !b(x.valid))
    def drain():Unit={for(_<-0 until 15)tick();waitFor(quiet);for(_<-0 until 8)tick()}
    ReadCleanTestConfig.zero(dut.hn);up.initInputs();dn.initInputs()
    dut.io.pfRecv.get.poke(0.U.asTypeOf(dut.io.pfRecv.get));dut.log.dump.poke(false.B);dut.log.clean.poke(false.B)
    dut.hn.allowB.poke((rns==1).B)
    dut.hn.rn.foreach{r=>r.rx.rsp.ready.poke(true.B);r.rx.snp.ready.poke(true.B)}
    dut.reset.poke(true.B);dut.clock.step(8);dut.reset.poke(false.B);dn.activateRxLink()
    for(_<-0 until 160)tick()
    val pa=BigInt(0x3880);val recv=dut.io.pfRecv.get
    recv.addr_valid.poke(true.B);recv.pf_en.poke(true.B);recv.addr.poke(pa.U)
    recv.pf_source.poke(MemReqSource.Prefetch2L2BOP.id.U);tick();recv.addr_valid.poke(false.B)
    waitFor(fills==1)
    if(rns==2){
      waitFor(acks==1&&ackForwarded==1&&peerSent==2&&n(dut.hn.wCount)==2)
      for(_<-0 until 12)tick()
      assert(snoops==1&&n(dut.hn.awCount)==1&&n(dut.hn.wCount)==2&&dut.hn.written.map(n).toSeq==data&&heldDirtyCycles>=12)
      println(s"DUMMY_DIRTY_RESPONSIBILITY_HELD cycles=$heldDirtyCycles AXIaw=1 AXIw=2 latestWrittenData=true requesterAckComplete=true beforeB=true")
      dut.hn.allowB.poke(true.B)
    }
    drain()
    assert(reqs==1&&acks==1&&lasts==1&&stalls>0&&received.map(_.id).toSeq==Seq(BigInt(0),BigInt(2)))
    for(pass<-0 until 2){
      up.driveRead(UpRequestSpec(MasterId.t4p0,pass+1,cfg.upstream.type4.head.nid,0,CCHIOpcode.ReadOnce.opcode,pa,expCompData=true))
      waitFor(b(dut.io.t4p.head.UpREQ.ready));tick();up.clearUpReq()
      val out=mutable.ArrayBuffer.empty[(Int,BigInt)]
      while(out.size<2){val port=dut.io.t4p.head.DnDAT
        if(b(port.valid)&&b(port.ready)){assert(n(port.bits.TxnID)==pass+1);out+=((n(port.bits.DataID).toInt,n(port.bits.Data)))}
        tick()
      }
      assert(out.toSeq==Seq((0,data(0)),(1,data(1))));drain()
    }
    assert(reqs==1&&fills==1&&acks==1)
    println(s"DUMMY_REAL_L2_READCLEAN_PASS rns=$rns actualOpcode=2 responseSC=true PD0=true complete512bPF=true PF_AND_DS_READBACK=true AXIwrites=${n(dut.hn.awCount)} peerSnoops=$snoops peerBeats=$peerSent dirtyHeldCycles=$heldDirtyCycles stalledCycles=$stalls drained=true overallValidationPassed=false")
  }
}
