package oceanus

import chisel3._
import chisel3.util._
import chisel3.util.experimental.BoringUtils.bore
import chisel3.simulator.{ChiselSim, HasSimulator}
import oceanus.compactchi.CCHIOpcode
import oceanus.chi.field.CHIFieldResp
import oceanus.l2._
import org.chipsalliance.cde.config.Parameters
import utility._
import scala.collection.mutable

/** Read-only probes on the real Top, queues, allocator, Directory and DS. */
class PrefetchHistoryTop(cfg: L2Configuration)(implicit p: Parameters) extends TestTop_L2Top(cfg) {
  val slice = module.slices.head
  val occupancy = IO(Output(UInt(slice.prefetchBuffer.get.io.occupancy.getWidth.W)))
  val filtered = IO(Output(Bool()))
  val admitted = IO(Output(Bool()))
  val recvFire = IO(Output(Bool()))
  val mixedFire = IO(Output(Bool()))
  val mixedPrefetch = IO(Output(Bool()))
  val fallbackEnq = IO(Output(Bool()))
  val queueFire = IO(Output(Bool()))
  val queuePA = IO(Output(UInt(48.W)))
  val removes = IO(Output(Vec(nMSHR + 1, Valid(UInt(42.W)))))
  val confirmations = IO(Output(Vec(nMSHR, Vec(2, Valid(UInt(42.W))))))
  occupancy := bore(slice.prefetchBuffer.get.io.occupancy)
  filtered := bore(slice.io.prefetchHistoryConsumed)
  admitted := (bore(slice.admittedREQ.valid) && bore(slice.admittedREQ.ready))
  mixedFire := bore(slice.io.UpRXREQ.valid) && bore(slice.io.UpRXREQ.ready)
  mixedPrefetch := bore(slice.io.UpRXREQ.bits.SrcID) === cfg.pfSrcID.U
  recvFire := (bore(module.pfRecvReqs.head.valid) && bore(module.pfRecvReqs.head.ready))
  fallbackEnq := (module.pfObservationQueues.map { case (_, _, q) => bore(q.io.enq.valid) } ++
    module.recvFallback.map(q => bore(q.io.enq.valid))).reduce(_ || _)
  queueFire := (bore(module.pfQueues.head.valid) && bore(module.pfQueues.head.ready)) ||
    module.recvFallback.map(q => bore(q.io.deq.valid) && bore(q.io.deq.ready)).reduceOption(_ || _).getOrElse(false.B)
  queuePA := bore(module.pfQueues.head.bits.Addr)
  removes := bore(slice.io.historyClear)
  slice.tshrs.zipWithIndex.foreach { case(t,i) => confirmations(i) := bore(t.io.historyUpdate) }
}

object TestTop_L2PrefetchHistory extends App with ChiselSim {
  Constantin.init(false)
  val filtering = !args.contains("--filter-off")
  val stub = args.contains("--stub")
  val cfg = new L2Configuration(8, true, Seq(0), pfRecvEnable = true, pfCtrlEnable = true,
    pfTlbEnable = stub, pfTrainEnable = stub, vbopStubEnable = stub)
  implicit val simulator: HasSimulator = PFSimulator.bounded
  simulate(new PrefetchHistoryTop(cfg)(PrefetchBufferTestParams(filtering))) { d =>
    def b(x: Bool): Boolean = x.peek().litToBoolean
    def n(x: UInt): BigInt = x.peek().litValue
    val spec=CaseSpec("pf-address-history", UpConfig(Seq(MasterId.t1p0),
      ExplicitRequestStream(Seq.empty,Seq.empty), SnoopPolicy.SnpRespI),
      DnConfig(FixedLatency(25),FixedOutstanding(64),ImmediateCreditPolicy()),20000,(0,20000),Seq.empty)
    val up=new L2TopUpstreamModel(d,spec)
    val dn=new L2TopDownstreamModel(d,spec)
    val data=mutable.Queue.empty[PendingDnComp]
    val rsp=mutable.Queue.empty[PendingDnRsp]
    val reads=mutable.ArrayBuffer.empty[BigInt]
    val removed=mutable.ArrayBuffer.empty[BigInt]
    val installs=mutable.Set.empty[BigInt]
    val tags=mutable.Set.empty[BigInt]
    val writes=mutable.Set.empty[BigInt]
    val demandPA=mutable.Map.empty[BigInt,BigInt]
    val returned=mutable.Map.empty[BigInt,Int].withDefaultValue(0)
    var cycle=0; var txn=0; var drops=0; var admits=0; var queued=0; var lastRecv=false; var lastFallback=false
    var pause=false; var pendingSnoop:Option[(BigInt,Int)]=None
    def tick(): Unit = {
      assert(cycle<20000,"history watchdog")
      up.clearResponses();dn.clearResponses()
      if(!pause) data.dequeueFirst(x=>x.due<=cycle && dn.canDriveRxDat).foreach { x =>
        dn.driveDnData(x); dn.noteResponse(x.dnTxnID,x.beat==1,cycle)
      }
      rsp.dequeueFirst(x=>x.due<=cycle && dn.canDriveRxRsp).foreach { x=>
        dn.driveDnRsp(x);dn.noteResponse(x.dnTxnID,true,cycle)
      }
      pendingSnoop.filter(_=>dn.canDriveRxSnp).foreach { case(pa,op)=>
        val f=d.io.chi.rxsnp.flit
        d.io.chi.rxsnp.flitv.poke(true.B);d.io.chi.rxsnp.flitpend.poke(true.B)
        f.poke(0.U.asTypeOf(f));f.Opcode.get.poke(op.U);f.Addr.get.poke((pa>>3).U)
        f.SrcID.get.poke(0.U);f.TxnID.get.poke(1.U);f.DoNotGoToSD_DoNotDataPull.get.poke(3.U)
        pendingSnoop=None
      }
      lastRecv=b(d.recvFire); lastFallback=b(d.fallbackEnq)
      if(b(d.filtered))drops+=1
      if(b(d.admitted))admits+=1
      if(b(d.queueFire))queued+=1
      d.removes.foreach { r=>if(b(r.valid))removed+=n(r.bits)<<6 }
      d.confirmations.foreach { c=>if(b(c(1).valid)) {
        val pa=n(c(1).bits)<<6
        assert(tags(pa) && writes(pa),s"registered before L2 Directory/DS writes PA=$pa")
        installs+=pa
      }}
      d.observation.dirProbeBySlice.head.foreach { p=>
        if(b(p.tagWrite))tags+=n(p.tshrPaddr)
        if(b(p.dsReqWb)&&b(p.dsWbArbComp))writes+=n(p.tshrPaddr)
      }
      if(b(d.io.chi.txreq.flitv)) {
        val f=d.io.chi.txreq.flit;val op=n(f.Opcode.get);val pa=n(f.Addr.get)
        val id=DnTxnID(n(f.TxnID.get));val src=n(f.SrcID.get);dn.noteRequest(id)
        if(dn.isEvictReq(op))rsp.enqueue(PendingDnRsp(id,src,cycle+8,dn.downstreamEvictRspOpcode(op)))
        else {
          assert(op==0x26,s"prefetch/demand must use normal RNSD, got $op PA=$pa")
          reads+=pa
          data.enqueue(PendingDnComp(id,src,cycle+25,0,CHIFieldResp.CompData_SC,addr=pa),
            PendingDnComp(id,src,cycle+32,1,CHIFieldResp.CompData_SC,addr=pa))
        }
      }
      d.io.t4p.foreach { p=>if(b(p.DnDAT.valid)&&b(p.DnDAT.ready)) {
        val f=p.DnDAT.bits; val id=n(f.TxnID); val pa=demandPA(id)
        assert(n(f.Data)==dn.referenceData(pa,n(f.DataID).toInt),"demand must read installed L2 data")
        returned(id)+=1
      }}
      dn.stepWithCredits(cycle);cycle+=1
    }
    def quiet: Boolean = data.isEmpty && rsp.isEmpty && pendingSnoop.isEmpty &&
      d.observation.dirProbeBySlice.head.forall(p=> !b(p.valid))
    def drain(): Unit = {
      var q=0
      while(q<20) {tick();q=if(quiet)q+1 else 0}
    }
    def recv(pa: BigInt, source: Int=MemReqSource.Prefetch2L2SMS.id): Unit = {
      val r=d.io.pfRecv.get;r.addr.poke(pa.U);r.pf_source.poke(source.U);r.addr_valid.poke(true.B)
      tick();r.addr_valid.poke(false.B)
    }
    def startDemand(pa: BigInt): Int = {
      val id=txn;txn+=1;demandPA(BigInt(id))=pa
      up.driveRead(UpRequestSpec(MasterId.t4p0,id,cfg.upstream.type4.head.nid,0,
        CCHIOpcode.ReadOnce.opcode,pa,expCompData=true)); id
    }
    def demand(pa: BigInt): Unit = {
      val id=startDemand(pa)
      var accepted=false
      while(!accepted) {accepted=b(d.io.t4p.head.UpREQ.ready);tick()}
      up.clearUpReq();drain();assert(returned(BigInt(id))==2)
    }
    def snoop(pa: BigInt, op: Int): Unit = { pendingSnoop=Some((pa,op));drain() }
    up.initInputs();dn.initInputs()
    d.io.pfRecv.get.poke(0.U.asTypeOf(d.io.pfRecv.get));d.io.pfRecv.get.pf_en.poke(true.B)
    d.io.pfCtrl.get.poke(0.U.asTypeOf(d.io.pfCtrl.get))
    d.io.pfCtrl.get.l2_pf_master_en.poke(true.B);d.io.pfCtrl.get.l2_pf_recv_en.poke(true.B)
    d.log.dump.poke(false.B);d.log.clean.poke(false.B)
    d.reset.poke(true.B);d.clock.step(8);d.reset.poke(false.B);dn.activateRxLink()
    for(i <- -180 until 0)dn.stepWithCredits(i)
    val a=BigInt(0x10000)
    recv(a);drain()
    assert(reads.toSeq==Seq(a) && installs(a) && tags(a) && writes(a) && n(d.occupancy)==1)
    val before=admits
    recv(a,MemReqSource.Prefetch2L2Stream.id)
    assert(lastRecv && !lastFallback,"filtered Recv must handshake and never fall back")
    drain()
    assert(admits-before==(if(filtering)0 else 1) && drops==(if(filtering)1 else 0))
    val beforeDemand=admits;demand(a)
    assert(admits==beforeDemand+1 && reads.count(_==a)==1 && n(d.occupancy)==1)
    // Same real Top cycle: an external demand with a history-matching PA
    // reaches the allocator while an internal history hit independently drains.
    if(filtering) {
      val id=startDemand(a)
      val r=d.io.pfRecv.get
      r.addr.poke(a.U);r.pf_source.poke(MemReqSource.Prefetch2L2Stream.id.U)
      r.addr_valid.poke(true.B)
      assert(b(d.filtered) && b(d.recvFire) && b(d.mixedFire) && !b(d.mixedPrefetch),
        "demand admission and history consumption must happen on the same edge")
      assert(b(d.io.t4p.head.UpREQ.ready))
      tick();r.addr_valid.poke(false.B);up.clearUpReq();drain()
      assert(returned(BigInt(id))==2)
    }
    snoop(a,0x02);recv(a);drain()
    assert(reads.count(_==a)==1 && n(d.occupancy)==1,"downgrade must retain history")
    snoop(a,0x0a);assert(n(d.occupancy)==0)
    val afterInvalid=admits;recv(a);drain()
    assert(admits==afterInvalid+1 && reads.count(_==a)==2 && n(d.occupancy)==1)
    if(filtering) {
      // Saturate shared TSHRs without returning data, forcing Recv fallback.
      pause=true
      val p=BigInt(0x20000)
      for(i <- 0 until 6) {recv(p+i*64);for(_ <- 0 until 12)tick()}
      val af=admits;val df=drops
      recv(a,MemReqSource.Prefetch2L2PBOP.id)
      assert(lastRecv && !lastFallback);assert(admits==af && drops==df+1)
      // Queue a duplicate of an outstanding prefetch. Hold queue issue via
      // the existing runtime control until the first transaction registers.
      recv(p,MemReqSource.Prefetch2L2Stream.id) // first duplicate occupies the REQ RBE
      recv(p,MemReqSource.Prefetch2L2Stream.id) // second duplicate must fall back
      assert(!lastRecv && lastFallback, "busy same-PA RBE must exercise fallback queue")
      d.io.pfCtrl.get.l2_pf_recv_en.poke(false.B);pause=false;drain()
      val qBefore=queued;val fBefore=drops
      d.io.pfCtrl.get.l2_pf_recv_en.poke(true.B);drain()
      assert(queued>qBefore && drops>fBefore,s"history-hit queue must dequeue queued=$queued/$qBefore drops=$drops/$fBefore")
      // Force a queued issue so lastIssuedAddr owns this address.
      val c=BigInt(0x30000);startDemand(c+64);recv(c);up.clearUpReq();drain()
      assert(installs(c))
      snoop(c,0x0a)
      val cf=admits;startDemand(c+128);recv(c);up.clearUpReq();drain()
      assert(admits>=cf+2 && reads.count(_==c)==2,"clear must invalidate lastIssuedAddr")
      // Real replacements: clear only once the old valid line is removed,
      // using the old PA supplied by its victim-host TSHR.
      val set=BigInt(0x40000)
      for(i <- 0 until 6) {recv(set+i*2048);drain()}
      val victim=removed.find(x=>x>=set && x<set+6*2048).getOrElse(
        throw new AssertionError("no real local-removal event"))
      val vf=admits;val vr=reads.count(_==victim);recv(victim);drain()
      assert(admits==vf+1 && reads.count(_==victim)==vr+1,"locally removed PA must refetch")
    }
    if(!filtering) {
      // Filter-off must retain the original fallback path under allocator
      // backpressure; even a PA present in history cannot be falsely consumed.
      pause=true
      val p=BigInt(0x20000)
      for(i <- 0 until 6) {recv(p+i*64);for(_ <- 0 until 12)tick()}
      val af=admits;val ar=reads.count(_==a)
      recv(a,MemReqSource.Prefetch2L2Stream.id)
      assert(!lastRecv && lastFallback && admits==af && drops==0,
        "filter-off full allocator must queue Recv, including a history-matching PA")
      pause=false;drain()
      for(i <- 0 until 6) assert(reads.count(_==p+i*64)==1,"fallback miss lost or issued twice")
      assert(reads.count(_==a)==ar && drops==0,"resident fallback must enter allocator without refetch")
    }
    println(s"HISTORY_TOP_PASS filter=$filtering stub=$stub reads=${reads.size} admitted=$admits filtered=$drops queueFires=$queued normal-install demand-DS-read snoop-clear downgrade")
  }
}
