package oceanus

import chisel3._
import chisel3.util._
import chisel3.simulator.{ChiselSim, HasSimulator}
import chisel3.reflect.DataMirror
import oceanus.l2._
import oceanus.chi.field.CHIFieldResp
import oceanus.compactchi.CCHIOpcode
import org.chipsalliance.cde.config.Parameters
import utility._

class PFBufferSnoopReturnTop(implicit p: Parameters) extends Module {
  val t = Module(new L2TSHR(1, 0))
  val io = IO(t.io.cloneType)
  io <> t.io
  val seed = IO(Flipped(Decoupled(new L2PrefetchBuffer.Line)))
  val allowStore = IO(Input(Bool()))
  val lookupPA = IO(Input(UInt(42.W)))
  val stored = IO(Output(new L2PrefetchBuffer.Result))
  val occupancy = IO(Output(UInt(2.W)))
  val dropped = IO(Output(Bool()))
  val storeReady = IO(Output(Bool()))
  val b = Module(new L2PrefetchBuffer(2, 2))
  b.io.lookup(0) := t.io.pfLookup.get
  b.io.consume(0) := t.io.pfConsume.get
  t.io.pfResult.get := b.io.result(0)
  b.io.lookup(1).valid := true.B; b.io.lookup(1).bits := lookupPA
  b.io.consume(1) := false.B
  b.io.rxsnp.valid := io.fromAlloc.alloc.SNP || io.fromAlloc.reuse.SNP
  b.io.rxsnp.bits := io.DnRXSNP
  val snpEnter = IO(Output(Bool()))
  val snpCancel = IO(Output(Bool()))
  val storeWait = IO(Output(Bool()))
  val full = IO(Output(Bool()))
  snpEnter := chisel3.util.experimental.BoringUtils.bore(t.vPipeSNP.io.DnRXSNP.valid)
  snpCancel := chisel3.util.experimental.BoringUtils.bore(t.vPipeSNP.io.ds_wb_cancel)
  storeWait := chisel3.util.experimental.BoringUtils.bore(t.vPipeREQ.w_pf_store)
  full := chisel3.util.experimental.BoringUtils.bore(t.tshr_buffer_fullModified_q)
  b.io.fill.valid := seed.valid || (t.io.pfFill.get.valid && allowStore)
  b.io.fill.bits := Mux(seed.valid, seed.bits, t.io.pfFill.get.bits)
  seed.ready := b.io.fill.ready
  t.io.pfFill.get.ready := !seed.valid && allowStore && b.io.fill.ready
  storeReady := t.io.pfFill.get.ready
  stored := b.io.result(1); occupancy := b.io.occupancy; dropped := b.io.dropped
}


/** Real TSHR/REQ/SNP and PF storage; only external response timing is driven.
  * No RTL state is forced. Directory returns a miss; seeds enter through fill.
  */
object TestTop_L2PrefetchBufferSnoopReturn extends App with ChiselSim {
  Constantin.init(false)
  implicit val simulator: HasSimulator = PFSimulator.bounded
  simulate(new PFBufferSnoopReturnTop()(PrefetchBufferTestParams(2))) { dut =>
    def flag(b: Bool): Boolean = b.peek().litToBoolean
    def value(x: UInt): BigInt = x.peek().litValue
    def zeroInputs(x: Data): Unit = x match {
      case e: Element if DataMirror.directionOf(e) == ActualDirection.Input => e.poke(0.U.asTypeOf(e))
      case r: Record => r.elements.values.foreach(zeroInputs)
      case v: Vec[_] => v.foreach(zeroInputs)
      case _ =>
    }
    val pa = BigInt("1234567800",16)
    val low = BigInt("0123456789abcdef"*4,16)
    val high = BigInt("fedcba9876543210"*4,16)
    val line = low | (high << 256)
    val cases = for {
      kind <- Seq("success", "full", "duplicate")
      op <- Seq(0x09, 0x01, -1)
      reverse <- Seq(false,true)
      unique <- (if(args.contains("--clean-responses")) Seq(false,true) else Seq(false))
    } yield (kind,op,reverse,unique)
    for ((kind,op,reverse,unique) <- cases) {
      zeroInputs(dut.io)
      dut.seed.valid.poke(false.B); dut.seed.bits.poke(0.U.asTypeOf(dut.seed.bits))
      dut.allowStore.poke(false.B); dut.lookupPA.poke((pa >> 6).U)
      dut.io.consts.pfSrcID.poke(1.U)
      dut.io.DnTXREQ.ready.poke(true.B); dut.io.DnTXRSP.ready.poke(true.B)
      dut.io.UpTXSNP.ready.poke(true.B); dut.io.UpTXEVB.ready.poke(true.B)
      dut.io.UpTXRSP.ready.poke(true.B); dut.io.UpTXDAT.ready.poke(true.B)
      dut.io.DnTXDAT.ready.poke(true.B)
      dut.reset.poke(true.B); dut.clock.step(5); dut.reset.poke(false.B)
      var cycle=0; var dirDue = -1; var reads=0; var stores=0; var drops=0
      var acks=0; var snoopResponses=0; var cancelCycles=0; var snpEntries=0
      def tick(): Unit = {
        assert(cycle<220,s"watchdog kind=$kind op=$op reverse=$reverse wait=${flag(dut.storeWait)} full=${flag(dut.full)}")
        val grant=flag(dut.io.toDir.DirRd)
        dut.io.fromDir.DirRdArbComp.poke(grant.B)
        dut.io.fromDir.DirRdResp.poke((cycle==dirDue).B)
        if(grant)dirDue=cycle+2
        if(flag(dut.io.DnTXREQ.valid)) {
          assert(value(dut.io.DnTXREQ.bits.Opcode.get)==2,"PF must issue ReadClean opcode")
          assert(value(dut.io.DnTXREQ.bits.Addr.get)==pa); reads+=1
        }
        if(flag(dut.io.DnTXRSP.valid) && flag(dut.io.DnTXRSP.ready)) {
          value(dut.io.DnTXRSP.bits.Opcode.get).toInt match {
            case 2 => acks+=1
            case 1 => snoopResponses+=1
            case other => assert(false,s"unexpected response $other")
          }
        }
        if(flag(dut.snpEnter))snpEntries+=1
        if(flag(dut.snpCancel))cancelCycles+=1
        if(flag(dut.io.pfFill.get.valid) && flag(dut.storeReady))stores+=1
        if(flag(dut.dropped))drops+=1
        assert(!flag(dut.io.toDir.DirWb) && !flag(dut.io.toDir.TAG_WEN) && !flag(dut.io.toDir.ReplRd),
          "bypass prefetch allocated Directory/way")
        assert(!flag(dut.io.toDS.DSBufWb),"bypass prefetch wrote L2 data")
        dut.clock.step();cycle+=1
      }
      def seed(addr: BigInt,data: BigInt): Unit = {
        dut.seed.valid.poke(true.B);dut.seed.bits.blockPA.poke((addr>>6).U)
        dut.seed.bits.data.poke(data.U);dut.seed.bits.pfSource.poke(L2PfSource.CDP.U)
        dut.seed.bits.pfDepth.poke(2.U);dut.seed.bits.unique.poke(false.B)
        tick();dut.seed.valid.poke(false.B)
      }
      def beat(id: Int): Unit = {
        val f=dut.io.DnRXDAT.bits
        f.poke(0.U.asTypeOf(f));f.Opcode.get.poke(4.U)
        f.Resp.get.poke((if(args.contains("--dirty-response")) CHIFieldResp.CompData_UD_PD else if(unique) CHIFieldResp.CompData_UC else CHIFieldResp.CompData_SC).U);f.DataID.get.poke(id.U)
        f.Data.get.poke((if(id==0)low else high).U);f.DBID.get.poke(1.U)
        dut.io.DnRXDAT.valid.poke(true.B);tick();dut.io.DnRXDAT.valid.poke(false.B)
      }
      dut.io.fromAlloc.alloc.REQ.poke(true.B);dut.io.fromAlloc.paddr.poke(pa.U)
      dut.io.UpRXREQ.poke(0.U.asTypeOf(dut.io.UpRXREQ))
      dut.io.UpRXREQ.Addr.poke(pa.U);dut.io.UpRXREQ.Opcode.poke(CCHIOpcode.StashShared.opcode.U)
      dut.io.UpRXREQ.SrcID.poke(1.U);dut.io.UpRXREQ.TxnID.poke((L2PfSource.PBOP<<4).U)
      dut.io.UpRXREQ.Size.poke(6.U)
      tick();dut.io.fromAlloc.alloc.REQ.poke(false.B)
      while(reads==0)tick()
      if(kind=="full"){seed(pa+64,123);seed(pa+128,456)}
      if(kind=="duplicate")seed(pa,999)
      beat(if(reverse)2 else 0)
      while(acks==0)tick()
      if(op>=0) {
        dut.io.DnTXRSP.ready.poke(false.B)
        dut.io.DnRXSNP.poke(0.U.asTypeOf(dut.io.DnRXSNP))
        dut.io.DnRXSNP.Opcode.get.poke(op.U);dut.io.DnRXSNP.Addr.get.poke((pa>>3).U)
        dut.io.DnRXSNP.TxnID.get.poke(3.U)
        dut.io.DnRXSNP.DoNotGoToSD_DoNotDataPull.get.poke(3.U)
        dut.io.fromAlloc.reuse.SNP.poke(true.B);tick();dut.io.fromAlloc.reuse.SNP.poke(false.B)
        while(snpEntries==0)tick()
        if(op==0x09)dut.snpCancel.expect(true.B)
      }
      beat(if(reverse)0 else 2)
      for(_<-0 until 24)tick()
      assert(stores==0 && flag(dut.io.valid),"TSHR must own the line while PF fill is backpressured")
      // Once the complete line is owned, its fill must survive SNP cancellation
      // and remain stable until its own destination accepts it.
      dut.io.pfFill.get.valid.expect(true.B)
      dut.io.pfFill.get.bits.data.expect(line.U)
      dut.io.pfFill.get.bits.pfSource.expect(L2PfSource.PBOP.U)
      dut.io.pfFill.get.bits.pfDepth.expect(0.U)
      dut.io.pfFill.get.bits.unique.expect(unique.B)
      dut.allowStore.poke(true.B)
      while(stores==0)tick()
      dut.io.DnTXRSP.ready.poke(true.B)
      while(flag(dut.io.valid))tick()
      for(_<-0 until 8)tick()
      assert(reads==1 && stores==1 && acks==1)
      assert(snpEntries==(if(op<0)0 else 1) && snoopResponses==(if(op<0)0 else 1))
      assert((cancelCycles>0)==(op==0x09))
      val killedDuplicate=kind=="duplicate" && op==0x09
      val expectedDrop=if(kind=="full" || (kind=="duplicate" && !killedDuplicate))1 else 0
      assert(drops==expectedDrop,s"drop kind=$kind op=$op drops=$drops")
      dut.occupancy.expect((if(kind=="full")2 else 1).U)
      dut.stored.hit.expect((kind!="full").B)
      if(kind!="full")dut.stored.line.data.expect((if(kind=="duplicate" && !killedDuplicate)BigInt(999) else line).U)
      else for((addr,data)<-Seq((pa+64,123),(pa+128,456))){
        dut.lookupPA.poke((addr>>6).U);dut.stored.hit.expect(true.B);dut.stored.line.data.expect(data.U)
      }
      println(s"PF_SNP_RETURN_PASS kind=$kind opcode=$op reverse=$reverse unique=$unique reads=$reads stores=$stores drops=$drops compAck=$acks snpRsp=$snoopResponses cancelCycles=$cancelCycles released=true cycle=$cycle")
    }
  }
}
