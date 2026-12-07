/** *************************************************************************************
  * Copyright (c) 2020-2021 Institute of Computing Technology, Chinese Academy of Sciences
  * Copyright (c) 2020-2021 Peng Cheng Laboratory
  *
  * XiangShan is licensed under Mulan PSL v2.
  * You can use this software according to the terms and conditions of the Mulan PSL v2.
  * You may obtain a copy of Mulan PSL v2 at:
  *          http://license.coscl.org.cn/MulanPSL2
  *
  * THIS SOFTWARE IS PROVIDED ON AN "AS IS" BASIS, WITHOUT WARRANTIES OF ANY KIND,
  * EITHER EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO NON-INFRINGEMENT,
  * MERCHANTABILITY OR FIT FOR A PARTICULAR PURPOSE.
  *
  * See the Mulan PSL v2 for more details.
  * *************************************************************************************
  */

// See LICENSE.SiFive for license details.

package xscache.coupledL2

import chisel3._
import chisel3.util._
import utility._
import freechips.rocketchip.diplomacy._
import freechips.rocketchip.tile.MaxHartIdBits
import freechips.rocketchip.tilelink._
import freechips.rocketchip.tilelink.TLMessages._
import freechips.rocketchip.util._
import org.chipsalliance.cde.config.{Field, Parameters}

import scala.math.max
import scala.util.Try
import xscache.coupledL2.prefetch._
import xscache.coupledL2.prefetch.{TPmetaReq, TPmetaResp}
import utility.mbist.{MbistInterface, MbistPipeline}
import utility.sram.{SramBroadcastBundle, SramHelper}
import freechips.rocketchip.tilelink.TLArbiter
import xscache.coupledL2.utils._
import xscache.common.BankBitsKey
import xscache.chi._

trait HasCoupledL2Parameters {
  val p: Parameters
  def enableClockGate = p(EnableL2ClockGate)
  def cacheParams = p(L2ParamKey)
  def PrivateClintRange = cacheParams.PrivateClintRange

  def XLEN = 64
  def blocks = cacheParams.sets * cacheParams.ways
  def blockBytes = cacheParams.blockBytes
  def blockBits = blockBytes * 8
  def beatBytes = cacheParams.channelBytes.d.get
  def beatSize = blockBytes / beatBytes

  def wayBits = log2Ceil(cacheParams.ways)
  def setBits = log2Ceil(cacheParams.sets)
  def offsetBits = log2Ceil(blockBytes)
  def beatBits = offsetBits - log2Ceil(beatBytes)
  def stateBits = MetaData.stateBits
  def aliasBitsOpt = if(cacheParams.clientCaches.isEmpty) None
                  else cacheParams.clientCaches.head.aliasBitsOpt
  // vaddr without offset bits
  def vaddrBitsOpt = if(cacheParams.clientCaches.isEmpty) None
                  else cacheParams.clientCaches.head.vaddrBitsOpt
  def fullVAddrBits = vaddrBitsOpt.getOrElse(0) + offsetBits
  // from L1 load miss cache require
  def pcBitOpt = if(cacheParams.clientCaches.isEmpty) None
                  else cacheParams.clientCaches.head.pcBitOpt
  def isKeywordBitsOpt = if(cacheParams.clientCaches.isEmpty) None
                  else cacheParams.clientCaches.head.isKeywordBitsOpt

  def pageOffsetBits = log2Ceil(cacheParams.pageBytes)

  def bufBlocks = 4 // hold data that flows in MainPipe
  def bufIdxBits = log2Up(bufBlocks)

  def releaseBufWPorts = 3 // sinkC & mainPipe s5 & mainPipe s3 (nested)

  def mmioBridgeSize = cacheParams.mmioBridgeSize

  // ECC
  // tag(data)BankSplit refers to tag(data) splits before ECC encode
  // tag(data)SRAMSplit refers to tag(data) splits of tag(data)Array SRAM
  // *NOTICE*
  // tag width = 31(1 MB L2), requires padding when split
  // currently, not split tag if SRAM's split requirement cannot meet(L2 size changes)
  // encDataBank width = 137(bakSplit = 4), requires padding when extra SRAM split
  def enableECC = cacheParams.enableTagECC || cacheParams.enableDataECC
  def enableTagECC = cacheParams.enableTagECC
  def tagBankSplit = 1
  def tagSRAMSplit = 2
  def tagBankBits = tagBits / tagBankSplit
  def encTagBankBits = cacheParams.tagCode.width(tagBankBits)
  def enableTagSRAMSplit = encTagBankBits % (tagSRAMSplit / tagBankSplit) == 0
  def eccTagBankBits = encTagBankBits - tagBankBits
  def enableDataECC = cacheParams.enableDataECC
  def dataSetSplit = cacheParams.dataSetSplit
  def dataSetBankBits = log2Ceil(dataSetSplit)
  def dataBankSplit = 4
  def dataSRAMSplit = 4
  def wordBits = 64
  def bankWords = blockBits / wordBits / dataBankSplit
  def dataBankBits = wordBits * bankWords
  def encBankBits = cacheParams.dataCode.width(dataBankBits)
  def encDataPadBits = 0 // recaculate if any split changes

  // Prefetch
  def timestampBits = 16
  def prefetchers = cacheParams.prefetch
  def prefetchOpt = if(prefetchers.nonEmpty) Some(true) else None
  def hasBOP = prefetchers.exists(_.isInstanceOf[BOPParameters])
  def hasCDP = prefetchers.exists(_.isInstanceOf[CDPParameters])
  def hasReceiver = prefetchers.exists(_.isInstanceOf[PrefetchReceiverParams])
  def hasTPPrefetcher = prefetchers.exists(_.isInstanceOf[TPParameters])
  def hasNLPrefetcher = prefetchers.exists(_.isInstanceOf[NLParameters])
  def hasPrefetchBit = prefetchers.exists(_.hasPrefetchBit) // !! TODO.test this
  def hasPrefetchSrc = prefetchers.exists(_.hasPrefetchSrc)
  def cdpPfDepthMax: Option[Int] = prefetchers.collectFirst { case cdp: CDPParameters => cdp.pfDepthMax }
  def cdpPfDepthBits: Option[Int] = prefetchers.collectFirst { case cdp: CDPParameters => cdp.pfDepthBits }

  def chiOpt = Some(true)
  def topDownOpt = if(cacheParams.elaboratedTopDown) Some(true) else None
  def prefetchOrTopDownOpt = if(prefetchOpt.nonEmpty || cacheParams.elaboratedTopDown) Some(true) else None

  def enableHintGuidedGrant = true

  def hintCycleAhead = 3 // how many cycles the hint will send before grantData

  def edgeIn = p(EdgeInKey)
  def edgeOut = p(EdgeOutKey)
  def bankBits = p(BankBitsKey)

  def allProbeClients = edgeIn.client.clients
    .filter(c => c.supports.probe && c.visibility.nonEmpty)
    .sortBy(_.sourceId.start)
  def coherentClientChannelId(name: String): Option[Int] = name match {
    case "dcache" => Some(0)
    case "dcache_ch1" => Some(1)
    case _ => None
  }
  def dcacheProbeClients = allProbeClients.filter(c => coherentClientChannelId(c.name).nonEmpty)
  def selectedProbeClients = {
    val sliceIdOpt = Try(p(SliceIdKey)).toOption
    (cacheParams.sliceCoherentClientMap, sliceIdOpt) match {
      case (Some(map), Some(sliceId)) =>
        require(map.nonEmpty, "sliceCoherentClientMap must not be empty")
        require(sliceId < map.length, s"sliceId $sliceId out of range for sliceCoherentClientMap")
        val channelId = map(sliceId)
        val matchedClients = allProbeClients.filter(c => coherentClientChannelId(c.name).contains(channelId))
        require(
          matchedClients.nonEmpty,
          s"sliceCoherentClientMap($sliceId)=$channelId has no matching coherent client, candidates=${allProbeClients.map(_.name).mkString(",")}"
        )
        require(
          matchedClients.size == 1,
          s"sliceCoherentClientMap($sliceId)=$channelId matches multiple coherent clients=${matchedClients.map(_.name).mkString(",")}"
        )
        matchedClients
      case _ =>
        allProbeClients
    }
  }
  def probeClients = selectedProbeClients
  def clientBits = selectedProbeClients.size
  def sourceIdBits = edgeIn.bundle.sourceBits // ids of L1
  def msgSizeBits = edgeIn.bundle.sizeBits
  def sourceIdAll = 1 << sourceIdBits

  def hartIdLen: Int = p(MaxHartIdBits)

  def mshrsAll = cacheParams.mshrs
  def idsAll = 256// ids of L2 //TODO: Paramterize like this: max(mshrsAll * 2, sourceIdAll * 2)
  def mshrBits = log2Up(idsAll)
  // id of 0XXXX refers to mshrId
  // id of 1XXXX refers to reqs that do not enter mshr
  // require(isPow2(idsAll))

  def grantBufSize = mshrsAll
  def grantBufInflightSize = mshrsAll //TODO: lack or excessive? !! WARNING

  // width params with bank idx (used in prefetcher / ctrl unit)
  def fullAddressBits = edgeIn.bundle.addressBits
  def fullTagBits = fullAddressBits - setBits - offsetBits
  // width params without bank idx (used in slice)
  def addressBits = fullAddressBits - bankBits
  def tagBits = fullTagBits - bankBits

  def outerSinkBits = edgeOut.bundle.sinkBits

  def sam = cacheParams.sam

  // Hardware Performance Monitor
  def numPCntHc: Int = 17

  def getClientBitOH(sourceId: UInt): UInt = {
    if (clientBits == 0) {
      0.U
    } else {
      Cat(
        probeClients
          .map(c => {
            c.sourceId.contains(sourceId).asInstanceOf[Bool]
          })
          .reverse
      )
    }
  }

  def getSourceId(client: UInt): UInt = {
    if (clientBits == 0) {
      0.U
    } else {
      Mux1H(
        client,
        probeClients.map(c => c.sourceId.start.U)
      )
    }
  }

  def parseFullAddress(x: UInt): (UInt, UInt, UInt) = {
    val offset = x // TODO: check address mapping
    val set = offset >> offsetBits
    val tag = set >> setBits
    (ZeroExt(tag, fullTagBits), set(setBits - 1, 0), offset(offsetBits - 1, 0))
  }

  def parseAddress(x: UInt): (UInt, UInt, UInt) = {
    val offset = x
    val set = offset >> (offsetBits + bankBits)
    val tag = set >> setBits
    (ZeroExt(tag, tagBits), set(setBits - 1, 0), offset(offsetBits - 1, 0))
  }

  def restoreAddress(x: UInt, idx: Int) = {
    restoreAddressUInt(x, idx.U)
  }

  def restoreAddressUInt(x: UInt, idx: UInt) = {
    if(bankBits == 0){
      x
    } else {
      val high = x >> offsetBits
      val low = x(offsetBits - 1, 0)
      Cat(high, idx(bankBits - 1, 0), low)
    }
  }

  def getPPN(x: UInt): UInt = {
    x(x.getWidth - 1, pageOffsetBits)
  }

  def arb[T <: Bundle](in: Seq[DecoupledIO[T]], out: DecoupledIO[T], name: Option[String] = None) = {
    val arb = Module(new Arbiter[T](chiselTypeOf(out.bits), in.size))
    if (name.nonEmpty) { arb.suggestName(s"${name.get}_arb") }
    for ((a, req) <- arb.io.in.zip(in)) { a <> req }
    out <> arb.io.out
    arb
  }

  def fastArb[T <: Bundle](in: Seq[DecoupledIO[T]], out: DecoupledIO[T], name: Option[String] = None) = {
    val arb = Module(new FastArbiter[T](chiselTypeOf(out.bits), in.size))
    if (name.nonEmpty) { arb.suggestName(s"${name.get}_arb") }
    for ((a, req) <- arb.io.in.zip(in)) { a <> req }
    out <> arb.io.out
    arb
  }

  def twoLevelArb[T <: Bundle](in: Seq[DecoupledIO[T]], out: DecoupledIO[T], name: Option[String] = None) = {
    val arb = Module(new TwoLevelRRArbiter(chiselTypeOf(out.bits), in.size))
    if (name.nonEmpty) { arb.suggestName(s"${name.get}_arb") }
    for ((a, req) <- arb.io.in.zip(in)) { a <> req }
    out <> arb.io.out
    arb
  }

  def odOpGen(r: UInt) = {
    val grantOp = GrantData
    val opSeq = Seq(AccessAck, AccessAck, AccessAckData, AccessAckData, AccessAckData, HintAck, grantOp, Grant, 0.U, 0.U, 0.U, 0.U, CBOAck, CBOAck, CBOAck)
    val opToA = VecInit(opSeq)(r)
    opToA
  }

  def sizeBytesToStr(sizeBytes: Double): String = sizeBytes match {
    case _ if sizeBytes >= 1024 * 1024 => s"${sizeBytes / 1024 / 1024}MB"
    case _ if sizeBytes >= 1024        => s"${sizeBytes / 1024}KB"
    case _                            => "B"
  }

  def print_bundle_fields(fs: Seq[BundleFieldBase], prefix: String) = {
    if(fs.nonEmpty){
      println(fs.map{f => s"$prefix/${f.key.name}: (${f.data.getWidth}-bit)"}.mkString("\n"))
    }
  }

  def bank_eq(set: UInt, bankId: Int, bankBits: Int): Bool = {
    if(bankBits == 0) true.B else set(bankBits - 1, 0) === bankId.U
  }

  // I-POP statistic: dram addr mapping
  def get_roracobabgch(addr: UInt): (UInt, UInt, UInt, UInt, UInt, UInt) = {
    // Address mapping follows DRAMsim3 XiangShan.ini: roracobabgch
    // row/0, rank/1, column/2, bankPerGroup/3, bankgroup/4, channel/5
    val field_widths = Seq(16, 1, 7, 2, 2, 1, 6)
    val res = Wire(Vec(6, UInt(addr.getWidth.W)))
    for (i <- 0 until (field_widths.length - 1)) {
      if (field_widths(i) > 0) {
        res(i) := addr(field_widths.drop(i).sum-1, field_widths.drop(i+1).sum)
      } else {
        res(i) := 0.U
      }
    }
    (res(0), res(1), res(4), res(2), res(3), res(5))
  }
  
  def getDramChannel(addr: UInt) = {
    val (_, _, _, _, _, ch) = get_roracobabgch(addr)
    ch
  }

  def getDramBank(addr: UInt) = {
    val (_, rk, _, bp, bg, ch) = get_roracobabgch(addr)
    Cat(ch, rk, bg, bp)
  }

  def get_data_bank(set: UInt): UInt = {
    if (dataSetSplit == 1) 0.U else set(dataSetBankBits - 1, 0)
  }
}

abstract class CoupledL2Bundle(implicit val p: Parameters) extends Bundle
  with HasCoupledL2Parameters
  with HasCHIMsgParameters

abstract class CoupledL2Module(implicit val p: Parameters) extends Module
  with HasCoupledL2Parameters
  with HasCHIMsgParameters

class CoupledL2(implicit p: Parameters) extends LazyModule with HasCoupledL2Parameters {

  val xfer = TransferSizes(blockBytes, blockBytes)
  val atom = TransferSizes(1, cacheParams.channelBytes.d.get)
  val access = TransferSizes(1, blockBytes)

  val pf_recv_node: Option[BundleBridgeSink[PrefetchRecv]] =
    if(hasReceiver) Some(BundleBridgeSink(Some(() => new PrefetchRecv))) else None
  val hermes_recv_node: Option[BundleBridgeSink[DecoupledIO[HermesRequest]]] =
    if (hasReceiver) Some(BundleBridgeSink(Some(() => Decoupled(new HermesRequest)))) else None
  val l3_pf_recv_node: Option[BundleBridgeSink[PrefetchRecv]] =
    if(hasReceiver) Some(BundleBridgeSink(Some(() => new PrefetchRecv))) else None

  val addressRange = Seq(AddressSet(0x00000000L, 0xffffffffffffL)) // TODO: parameterize this
  val managerParameters = TLSlavePortParameters.v1(
    managers = Seq(TLSlaveParameters.v1(
      address = addressRange,
      regionType = RegionType.CACHED,
      supportsAcquireT = xfer,
      supportsAcquireB = xfer,
      supportsArithmetic = atom,
      supportsLogical = atom,
      supportsGet = access,
      supportsPutFull = access,
      supportsPutPartial = access,
      supportsHint = access,
      fifoId = None
    )),
    beatBytes = 32,
    minLatency = 2,
    responseFields = cacheParams.respField,
    requestKeys = cacheParams.reqKey,
    endSinkId = idsAll * (1 << bankBits)
  )
  val managerNode = TLManagerNode(Seq(managerParameters))

  val mmioBridge = LazyModule(new MMIOBridge)
  val mmioNode = mmioBridge.mmioNode

  val managerPortParams = (m: TLSlavePortParameters) => TLSlavePortParameters.v1(
    m.managers.map { m =>
      m.v2copy(
        regionType = if (m.regionType >= RegionType.UNCACHED) RegionType.CACHED else m.regionType,
        supports = TLMasterToSlaveTransferSizes(
          acquireB = xfer,
          acquireT = if (m.supportsAcquireT) xfer else TransferSizes.none,
          arithmetic = if (m.supportsAcquireT) atom else TransferSizes.none,
          logical = if (m.supportsAcquireT) atom else TransferSizes.none,
          get = access,
          putFull = if (m.supportsAcquireT) access else TransferSizes.none,
          putPartial = if (m.supportsAcquireT) access else TransferSizes.none,
          hint = access
        ),
        fifoId = None
      )
    },
    beatBytes = 32,
    minLatency = 2,
    responseFields = cacheParams.respField,
    requestKeys = cacheParams.reqKey,
    endSinkId = idsAll
  )

  val clientPortParams = (m: TLMasterPortParameters) => TLMasterPortParameters.v2(
    Seq(
      TLMasterParameters.v2(
        name = cacheParams.name,
        supports = TLSlaveToMasterTransferSizes(
          probe = xfer
        ),
        sourceId = IdRange(0, idsAll)
      )
    ),
    channelBytes = cacheParams.channelBytes,
    minLatency = 1,
    echoFields = cacheParams.echoField,
    requestFields = cacheParams.reqField,
    responseKeys = cacheParams.respKey
  )

  val node = TLAdapterNode(
    clientFn = clientPortParams,
    managerFn = managerPortParams
  )

  val tpmeta_source_node = if(hasTPPrefetcher) Some(BundleBridgeSource(() => DecoupledIO(new TPmetaReq(hartIdLen, node.in.head._2.bundle.addressBits, offsetBits)))) else None
  val tpmeta_sink_node = if(hasTPPrefetcher) Some(BundleBridgeSink(Some(() => ValidIO(new TPmetaResp(hartIdLen, node.in.head._2.bundle.addressBits, offsetBits))))) else None

  class CoupledL2Imp(wrapper: LazyModule) extends LazyModuleImp(wrapper) with HasPerfEvents with HasCHIOpcodes {
    val banks = node.in.size
    val bankBits = log2Ceil(banks)
    val l2TlbParams: Parameters = p.alterPartial {
      case EdgeInKey => node.in.head._2
      case EdgeOutKey => node.out.head._2
      case BankBitsKey => bankBits
    }
    val l2ECCParams: Parameters = p.alterPartial {
      case EdgeInKey => node.in.head._2
      // case EdgeOutKey => node.out.head._2
      // case BankBitsKey => bankBits
    } // currently only EdgeInKey is used

    require(banks == node.in.size)
    private val hintProbeClients = node.in.head._2.client.clients
      .filter(c => c.supports.probe && c.visibility.nonEmpty && coherentClientChannelId(c.name).nonEmpty)
      .sortBy(_.sourceId.start)
    private val hintSliceChannelMap = cacheParams.sliceCoherentClientMap
    hintSliceChannelMap.foreach(map =>
      require(map.length == banks, s"sliceCoherentClientMap length ${map.length} must match banks $banks")
    )
    private val hintChannelCount =
      if (hintProbeClients.nonEmpty)
        hintProbeClients.map(c => coherentClientChannelId(c.name).getOrElse(0)).foldLeft(0)(max) + 1
      else
        1
    require(hintChannelCount <= 2, s"dualPort hint encoding only supports up to 2 channels, got $hintChannelCount")
    require(
      hintProbeClients.groupBy(c => coherentClientChannelId(c.name).get).forall(_._2.size == 1),
      s"coherent hint channels must map to unique clients, got ${hintProbeClients.map(_.name).mkString(",")}"
    )

    val io = IO(new Bundle {
      val hartId = Input(UInt(hartIdLen.W))
      val pfCtrlFromCore = Input(new PrefetchCtrlFromCore)
      val l2_fdbk_pf_ctrl = Output(new L2ToL1PfCtrl)
      val l2PfqBusy = Output(Bool())
      val l2_hint = Vec(hintChannelCount, ValidIO(new L2ToL1Hint()(l2ECCParams)))
      val l2_tlb_req = new L2ToL1TlbIO(nRespDups = 1)(l2TlbParams)
      val debugTopDown = new Bundle {
        val robTrueCommit = Input(UInt(64.W))
        val robHeadPaddr = Flipped(Valid(UInt(36.W)))
        val l2MissMatch = Output(Bool())
      }
      val l2Miss = Output(Bool())
      val error = Output(new L2CacheErrorInfo()(l2ECCParams))
      val l2Flush = Option.when(cacheParams.enableL2Flush) (Input(Bool()))
      val l2FlushDone = Option.when(cacheParams.enableL2Flush) (Output(Bool()))
      val dft = Option.when(cacheParams.hasDFT)(Input(new SramBroadcastBundle))
      val dft_reset = Option.when(cacheParams.hasMbist)(Input(new DFTResetSignals()))
      val lcreditCHI = Option.when(!p(EnableL2DecoupledDownstreamCHI))(new PortIO)
      val decoupledCHI = Option.when(p(EnableL2DecoupledDownstreamCHI))(new DecoupledPortIO)
      val nodeID = Input(UInt())
      val cpu_wfi = Option.when(cacheParams.enableL2Flush)(Input(Bool()))
    })

    // Display info
    val sizeBytes = cacheParams.toCacheParams.capacity.toDouble
    val sizeStr = sizeBytesToStr(sizeBytes)
    println(s"====== Inclusive CHI ${cacheParams.name} ($sizeStr * $banks-bank)  ======")
    println(s"prefetch: ${cacheParams.prefetch}")
    println(s"bankBits: ${bankBits}")
    println(s"replacement: ${cacheParams.replacement}")
    println(s"replace policy: ${cacheParams.releaseData}")
    println(s"sets:${cacheParams.sets} ways:${cacheParams.ways} blockBytes:${cacheParams.blockBytes}")
    print_bundle_fields(node.in.head._2.bundle.requestFields, "usr")
    print_bundle_fields(node.in.head._2.bundle.echoFields, "echo")

    println(s"CHI Issue Version: ${p(CHIIssue)}")
    io.lcreditCHI.foreach { chi =>
      require(chi.tx.rsp.getWidth == chi.rx.rsp.getWidth)
      require(chi.tx.dat.getWidth == chi.rx.dat.getWidth)
      println(s"CHI REQ Flit Width: ${chi.tx.req.flit.getWidth}")
      println(s"CHI RSP Flit Width: ${chi.tx.rsp.flit.getWidth}")
      println(s"CHI SNP Flit Width: ${chi.rx.snp.flit.getWidth}")
      println(s"CHI DAT Flit Width: ${chi.rx.dat.flit.getWidth}")
      println(s"CHI Port Width: ${chi.getWidth}")
    }
    io.decoupledCHI.foreach { chi =>
      println(s"Decoupled CHI REQ Flit Width: ${chi.tx.req.bits.getWidth}")
      println(s"Decoupled CHI RSP Flit Width: ${chi.tx.rsp.bits.getWidth}")
      println(s"Decoupled CHI SNP Flit Width: ${chi.rx.snp.bits.getWidth}")
      println(s"Decoupled CHI DAT Flit Width: ${chi.rx.dat.bits.getWidth}")
      println(s"Decoupled CHI Port Width: ${chi.getWidth}")
    }

    println(s"Cacheable:")
    node.edges.in.headOption.foreach { n =>
      n.client.clients.zipWithIndex.foreach {
        case (c, i) =>
          println(s"\t${i} <= ${c.name};" +
            s"\tsourceRange: ${c.sourceId.start}~${c.sourceId.end}")
      }
    }

    println(s"MMIO:")
    mmioNode.edges.in.headOption.foreach { n =>
      n.client.clients.zipWithIndex.foreach {
        case (c, i) =>
          println(s"\t${i} <= ${c.name};" +
            s"\tsourceRange: ${c.sourceId.start}~${c.sourceId.end}")
      }
    }

    val mmio = mmioBridge.module

    // Connection between prefetcher and the slices
    val pftParams: Parameters = p.alterPartial {
      case EdgeInKey => node.in.head._2
      case EdgeOutKey => node.out.head._2
      case BankBitsKey => bankBits
    }
    val prefetcher = prefetchOpt.map(_ => Module(new Prefetcher()(pftParams)))
    prefetcher.foreach { pf =>
      pf.io.cbusySamples := 0.U.asTypeOf(pf.io.cbusySamples)
    }
    val hermesTxReq = Wire(DecoupledIO(new CHIREQ))
    hermesTxReq.valid := false.B
    hermesTxReq.bits := 0.U.asTypeOf(new CHIREQ)
    prefetcher.foreach { p =>
      p.io.hermesReq.ready := hermesTxReq.ready
      hermesTxReq.valid := p.io.hermesReq.valid
      hermesTxReq.bits.opcode := PrefetchTgt
      hermesTxReq.bits.addr := p.io.hermesReq.bits.addr
      hermesTxReq.bits.tgtID := SAM(sam).lookup(p.io.hermesReq.bits.addr)
      hermesTxReq.bits.size := log2Ceil(blockBytes).U(SIZE_WIDTH.W)
      hermesTxReq.bits.txnID := 0.U
      hermesTxReq.bits.qos := 1.U
      hermesTxReq.bits.rsvdc := p.io.hermesReq.bits.hermesSourceCode
      hermesTxReq.bits.memAttr := MemAttr(cacheable = true.B, allocate = true.B, device = false.B, ewa = true.B)
      hermesTxReq.bits.snpAttr := true.B
      hermesTxReq.bits.expCompAck := false.B
      hermesTxReq.bits.allowRetry := false.B
      hermesTxReq.bits.order := OrderEncodings.None
    }
    val prefetchTrains = prefetchOpt.map(_ => Wire(Vec(banks, DecoupledIO(new PrefetchTrain()(pftParams)))))
    val prefetchResps = prefetchOpt.map(_ => Wire(Vec(banks, DecoupledIO(new PrefetchResp()(pftParams)))))
    val prefetchReqsReady = WireInit(VecInit(Seq.fill(banks)(false.B)))
    io.l2_tlb_req <> DontCare // TODO: l2_tlb_req should be Option
    prefetchOpt.foreach {
      _ =>
        prefetcher.get.io.train <> prefetchTrains.get
        prefetcher.get.io.req.zip(prefetchReqsReady).foreach {
          case (r, ready) => r.ready := ready
        }
        prefetcher.get.hartId := io.hartId
        prefetcher.get.pfCtrlFromCore := io.pfCtrlFromCore
        prefetcher.get.io.resp <> prefetchResps.get
        prefetcher.get.io.tlb_req <> io.l2_tlb_req
    }
    if (prefetchOpt.isEmpty) {
      io.l2_fdbk_pf_ctrl := L2ToL1PfCtrl.default()
    } else {
      io.l2_fdbk_pf_ctrl := prefetcher.get.l2ToL1PfCtrl
    }
    prefetcher.foreach { pf =>
      hermes_recv_node match {
        case Some(node) => pf.io.l1Hermes <> node.in.head._1
        case None =>
          pf.io.l1Hermes.valid := false.B
          pf.io.l1Hermes.bits := 0.U.asTypeOf(new HermesRequest)
      }
    }
    pf_recv_node match {
      case Some(x) =>
        prefetcher.get.io.recv_addr.valid := x.in.head._1.addr_valid
        prefetcher.get.io.recv_addr.bits.addr := x.in.head._1.addr
        prefetcher.get.io.recv_addr.bits.pc := x.in.head._1.pc
        prefetcher.get.io.recv_addr.bits.pfSource := x.in.head._1.pf_source
        prefetcher.get.io.recv_addr.bits.hermes := x.in.head._1.hermes
        prefetcher.get.io.recv_addr.bits.hermesBypass := x.in.head._1.hermes
      case None =>
        prefetcher.foreach{
          p =>
            p.io.recv_addr := 0.U.asTypeOf(p.io.recv_addr)
        }
    }
    l3_pf_recv_node match {
      case Some(x) =>
        prefetcher.get.io.l3_recv := x.in.head._1
      case None =>
        prefetcher.foreach {
          p =>
            p.io.l3_recv := 0.U.asTypeOf(p.io.l3_recv)
        }
    }
    tpmeta_source_node match {
      case Some(x) =>
        x.out.head._1 <> prefetcher.get.tpio.tpmeta_port.get.req
      case None =>
    }
    tpmeta_sink_node match {
      case Some(x) =>
        prefetcher.get.tpio.tpmeta_port.get.resp <> x.in.head._1
      case None =>
    }

    // ** WARNING:TODO: this depends on where the latch is
    // ** if Hint latched in slice, while D-Channel latched in XSTile
    // ** we need only [hintCycleAhead - 1] later
    val sliceAhead = hintCycleAhead - 1

    val hintChosen = Wire(Vec(hintChannelCount, UInt(banks.W)))
    val hintFire = Wire(Vec(hintChannelCount, Bool()))

    val stashPrefetchIdBits = TXNID_WIDTH - bankBits - 2
    require(stashPrefetchIdBits > 0)

    def setSliceID(txnID: UInt, sliceID: UInt, mmioReq: Bool): UInt = {
      val entryID = txnID(stashPrefetchIdBits - 1, 0)
      Mux(
        mmioReq,
        Cat(1.U(1.W), txnID.tail(1)),
        if (banks <= 1) {
          Cat(0.U(1.W), 0.U(1.W), entryID)
        } else {
          Cat(0.U(1.W), sliceID(bankBits - 1, 0), 0.U(1.W), entryID)
        }
      )
    }
    def setStashPrefetchID(txnID: UInt): UInt = {
      val mmioFlag = 0.U(1.W)
      val stashFlag = 1.U(1.W)
      val entryID = txnID(stashPrefetchIdBits - 1, 0)
      if (banks <= 1) {
        Cat(mmioFlag, stashFlag, entryID)
      } else {
        val sliceId = 0.U(bankBits.W)
        Cat(mmioFlag, sliceId, stashFlag, entryID)
      }
    }
    def isStashPrefetchID(txnID: UInt): Bool = {
      val stashID = if (banks <= 1) txnID(TXNID_WIDTH - 2) else txnID(TXNID_WIDTH - bankBits - 2)
      !txnID.head(1).asBool && stashID
    }
    def restoreStashPrefetchID(txnID: UInt): UInt = {
      val entryID = txnID(stashPrefetchIdBits - 1, 0)
      if (banks <= 1) {
        Cat(0.U(2.W), entryID)
      } else {
        Cat(0.U((bankBits + 2).W), entryID)
      }
    }
    def getSliceID(txnID: UInt): UInt = if (banks <= 1) 0.U else txnID.tail(1).head(bankBits)
    def restoreTXNID(txnID: UInt): UInt = {
      val mmioReq = txnID.head(1).asBool
      Mux(
        mmioReq || (banks <= 1).B,
        Cat(0.U(1.W), txnID.tail(1)),
        Cat(0.U(1.W), 0.U(bankBits.W), txnID.tail(bankBits + 1))
      )
    }

    // if Hint indicates that this slice should fireD, yet no D resp comes out of this slice
    // then we releaseSourceD, enabling io.d.ready for other slices
    // TODO: if Hint for single slice is 100% accurate, may consider remove this
    val releaseSourceD = Wire(Vec(banks, Bool()))
    val anyHintFire = Cat(hintFire).orR
    val allCanFire = (RegNextN(!anyHintFire, sliceAhead) && RegNextN(!anyHintFire, sliceAhead + 1)) || Cat(releaseSourceD).orR

    val slices = node.in.zip(node.out).zipWithIndex.map {
      case (((in, edgeIn), (out, edgeOut)), i) =>
        require(in.params.dataBits == out.params.dataBits)
        val rst_L2 = reset
        val slice = withReset(rst_L2) {
          Module(new Slice()(p.alterPartial {
            case EdgeInKey => edgeIn
            case EdgeOutKey => edgeOut
            case BankBitsKey => bankBits
            case SliceIdKey => i
          }))
        }
        slice.io.in <> in
        if (enableHintGuidedGrant) {
          // If the hint of slice X is selected at cycle T, then at cycle (T + 3) & (T + 4)
          // we will try our best to select the grant of slice X.
          // If slice X has no grant then, it means that the hint at cycle T is wrong,
          // so we relax the restriction on grant selection.
          val sliceMatched = Cat((0 until hintChannelCount).map { ch =>
            hintFire(ch) && i.U === hintChosen(ch)
          }).orR
          val sliceCanFire = RegNextN(sliceMatched, sliceAhead) ||
            RegNextN(sliceMatched, sliceAhead + 1)

          releaseSourceD(i) := sliceCanFire && !slice.io.in.d.valid

          in.d.valid := slice.io.in.d.valid && (sliceCanFire || allCanFire)
          slice.io.in.d.ready := in.d.ready && (sliceCanFire || allCanFire)
        }
        in.b.bits.address := restoreAddress(slice.io.in.b.bits.address, i)
        slice.io.sliceId := i.U

        slice.io.error.ready := enableECC.asBool // TODO: fix the datapath as optional

        slice.io.l2Flush.foreach(_ := io.l2Flush.getOrElse(false.B))

        slice.io.prefetch.zip(prefetcher).foreach {
          case (s, p) =>
            s.req.valid := p.io.req(i).valid
            s.req.bits := p.io.req(i).bits
            prefetchReqsReady(i) := s.req.ready
            val train = Pipeline(s.train)
            val resp = Pipeline(s.resp)
            prefetchTrains.get(i) <> train
            prefetchResps.get(i) <> resp
            // restore to full address
            if(bankBits != 0){
              val train_full_addr = Cat(
                train.bits.tag, train.bits.set, i.U(bankBits.W), 0.U(offsetBits.W)
              )
              val (train_tag, train_set, _) = s.parseFullAddress(train_full_addr)
              val resp_full_addr = Cat(
                resp.bits.tag, resp.bits.set, i.U(bankBits.W), 0.U(offsetBits.W)
              )
              val (resp_tag, resp_set, _) = s.parseFullAddress(resp_full_addr)
              prefetchTrains.get(i).bits.tag := train_tag
              prefetchTrains.get(i).bits.set := train_set
              prefetchResps.get(i).bits.tag := resp_tag
              prefetchResps.get(i).bits.set := resp_set

              if (hasCDP) {
                val evict_full_addr = Cat(
                  train.bits.evict_tag.get, train.bits.evict_set.get, i.U(bankBits.W), 0.U(offsetBits.W)
                )
                val (evict_tag, evict_set, _) = s.parseFullAddress(evict_full_addr)
                prefetchTrains.get(i).bits.evict_tag.get := evict_tag
                prefetchTrains.get(i).bits.evict_set.get := evict_set
              }
            }
            s.tlb_req.req.valid := false.B
            s.tlb_req.req.bits := DontCare
            s.tlb_req.req_kill := DontCare
            s.tlb_req.resp.ready := true.B
        }

        if (hasCDP) {
          prefetcher.get.cdpio.cdp_trigger.get(i) <> slice.io_cdp_triggers.get
        }

        slice
    }

    val stashTxReqOpt = prefetcher.map { pf =>
      val req = Wire(DecoupledIO(new CHIREQ))
      req.valid := pf.io.stash_txreq.valid
      req.bits := pf.io.stash_txreq.bits
      req.bits.txnID := setStashPrefetchID(pf.io.stash_txreq.bits.txnID)
      pf.io.stash_txreq.ready := req.ready
      req
    }
    val txreqArbInputs = slices.map(_.io.out.tx.req) ++ Seq(mmio.io.tx.req) ++ stashTxReqOpt.toSeq :+ hermesTxReq
    val mmioTxReqIndex = slices.size
    val stashTxReqIndex = slices.size + 1
    val hermesTxReqIndex = slices.size + 1 + stashTxReqOpt.size
    val txreq_arb = Module(new TwoLevelRRArbiter(new CHIREQ, txreqArbInputs.size))
    ArbPerf(txreq_arb, "txreq_arb")
    val txreq = Wire(DecoupledIO(new CHIREQ))
    txreqArbInputs.zip(txreq_arb.io.in).foreach { case (req, in) => in <> req }
    txreq <> txreq_arb.io.out
    val txreqFromMMIO = txreq_arb.io.chosen === mmioTxReqIndex.U
    val txreqFromStashPrefetch = prefetchOpt.map(_ => txreq_arb.io.chosen === stashTxReqIndex.U).getOrElse(false.B)
    val txreqFromHermes = prefetchOpt.map(_ => txreq_arb.io.chosen === hermesTxReqIndex.U).getOrElse(false.B)
    txreq.bits.txnID := Mux(
      txreqFromStashPrefetch || txreqFromHermes,
      txreq_arb.io.out.bits.txnID,
      setSliceID(txreq_arb.io.out.bits.txnID, txreq_arb.io.chosen, txreqFromMMIO)
    )
    when(txreq.valid && !txreqFromStashPrefetch && !txreqFromHermes && !txreqFromMMIO) {
      assert(
        txreq_arb.io.out.bits.txnID < (1 << stashPrefetchIdBits).U,
        "normal TxnID %d exceeds stash prefetch ID space (2^%d)",
        txreq_arb.io.out.bits.txnID,
        stashPrefetchIdBits.U
      )
    }
    val txrsp = Wire(DecoupledIO(new CHIRSP))
    fastArb(slices.map(_.io.out.tx.rsp), txrsp, Some("txrsp"))

    val txdat = Wire(DecoupledIO(new CHIDAT))
    fastArb(slices.map(_.io.out.tx.dat) :+ mmio.io.tx.dat, txdat, Some("txdat"))

    val rxsnp = Wire(DecoupledIO(new CHISNP))
    val rxsnpSliceID = if (banks <= 1) 0.U else (rxsnp.bits.addr >> (offsetBits - 3))(bankBits - 1, 0)
    slices.zipWithIndex.foreach { case (s, i) =>
      s.io.out.rx.snp.valid := rxsnp.valid && rxsnpSliceID === i.U
      s.io.out.rx.snp.bits := rxsnp.bits
    }
    rxsnp.ready := Cat(slices.zipWithIndex.map { case (s, i) => s.io.out.rx.snp.ready && rxsnpSliceID === i.U }).orR

    val rxrsp = Wire(DecoupledIO(new CHIRSP))
    val hnCBusy = RegInit(VecInit(Seq.fill(banks)(0.U(3.W))))
    val snCBusy = RegInit(0.U(3.W))
    val snCBusyIdle = RegInit(0.U(10.W))
    val hnNodeIds = cacheParams.hnNodeIds
    val snNodeIds = cacheParams.snNodeIds
    def cBusyFromHn(srcID: UInt): Bool = {
      if (hnNodeIds.isEmpty) true.B
      else VecInit(hnNodeIds.map(_.U === srcID)).asUInt.orR
    }
    def cBusyFromSn(srcID: UInt): Bool = {
      if (snNodeIds.isEmpty) false.B
      else VecInit(snNodeIds.map(_.U === srcID)).asUInt.orR
    }
    val rxrspIsStashPrefetch = isStashPrefetchID(rxrsp.bits.txnID)
    val rxrspIsMMIO = rxrsp.bits.txnID.head(1).asBool && !rxrspIsStashPrefetch
    val isPCrdGrant = rxrsp.valid && rxrsp.bits.opcode === PCrdGrant

    class EmptyBundle extends Bundle
    class PCrdGranted extends Bundle {
      val pCrdType = UInt(PCRDTYPE_WIDTH.W)
      val srcID = UInt(SRCID_WIDTH.W)
    }

    val (mmioQuerys, mmioGrants) = mmio.io_pCrd.map { case x => (x.query, x.grant) }.unzip
    val (slicesQuerys, slicesGrants) = slices.map { case s =>
      (s.io_pCrd.map(_.query), s.io_pCrd.map(_.grant))
    }.unzip
    val mshrPCrdQuerys = mmioQuerys ++ slicesQuerys.flatten
    val mshrPCrdGrants = mmioGrants ++ slicesGrants.flatten
    val mshrEntryCount = mshrPCrdQuerys.length

    val pCrdQueue_s2 = Module(new Queue(new PCrdGranted, entries = mshrEntryCount - 2))
    val pCrdQueue_s3 = Module(new Queue(new PCrdGranted, entries = 2))
    pCrdQueue_s3.io.enq <> pCrdQueue_s2.io.deq

    val mshrPCrdHits = mshrPCrdQuerys.map((_, pCrdQueue_s3.io.deq)).map { case (q, h) =>
      q.valid && h.valid && q.bits.pCrdType === h.bits.pCrdType && q.bits.srcID === h.bits.srcID
    }
    val mshrPCrdArbGrants = Wire(Vec(mshrEntryCount, Bool()))
    val mshrPCrdArbIn = mshrPCrdHits.zip(mshrPCrdArbGrants).map { case (hit, grant) =>
      val arbPort = Wire(Decoupled(new EmptyBundle))
      arbPort.valid := hit
      grant := arbPort.ready && hit
      arbPort
    }
    val mshrPCrdArbOut = {
      val arbPort = Wire(Decoupled(new EmptyBundle))
      arbPort.ready := true.B
      pCrdQueue_s3.io.deq.ready := arbPort.valid
      arbPort
    }
    ArbPerf(twoLevelArb(mshrPCrdArbIn, mshrPCrdArbOut, Some("pcrdgrant")), "pcrdgrant_arb")
    mshrPCrdGrants.zip(mshrPCrdArbGrants).foreach { case (grant, arb) => grant := arb }

    val pCrdGrantValid_s1 = RegNext(isPCrdGrant)
    val pCrdGrantType_s1 = RegNext(rxrsp.bits.pCrdType)
    val pCrdGrantSrcID_s1 = RegNext(rxrsp.bits.srcID)
    pCrdQueue_s2.io.enq.valid := pCrdGrantValid_s1
    pCrdQueue_s2.io.enq.bits.pCrdType := pCrdGrantType_s1
    pCrdQueue_s2.io.enq.bits.srcID := pCrdGrantSrcID_s1
    val grantCnt = RegInit(0.U(64.W))
    when (pCrdQueue_s3.io.deq.ready) {
      grantCnt := grantCnt + 1.U
    }
    dontTouch(grantCnt)

    val rxrspSliceID = getSliceID(rxrsp.bits.txnID)
    val stashRxRspReady = WireInit(false.B)
    prefetcher.foreach { p =>
      p.io.hnCBusy := hnCBusy
      p.io.snCBusy := snCBusy
      p.io.txreqHardStall := txreq.valid && !txreq.ready
      p.io.stash_rxrsp.valid := rxrsp.valid && rxrspIsStashPrefetch && !isPCrdGrant
      p.io.stash_rxrsp.bits := rxrsp.bits
      p.io.stash_rxrsp.bits.txnID := restoreStashPrefetchID(rxrsp.bits.txnID)
      stashRxRspReady := p.io.stash_rxrsp.ready
    }
    slices.zipWithIndex.foreach { case (s, i) =>
      s.io.out.rx.rsp.valid := rxrsp.valid && rxrspSliceID === i.U && !rxrspIsMMIO && !rxrspIsStashPrefetch && !isPCrdGrant
      s.io.out.rx.rsp.bits := rxrsp.bits
      s.io.out.rx.rsp.bits.txnID := restoreTXNID(rxrsp.bits.txnID)
    }
    mmio.io.rx.rsp.valid := rxrsp.valid && rxrspIsMMIO && !isPCrdGrant
    mmio.io.rx.rsp.bits := rxrsp.bits
    mmio.io.rx.rsp.bits.txnID := restoreTXNID(rxrsp.bits.txnID)
    val rxrspSliceReady = Cat(slices.zipWithIndex.map {
      case (s, i) => s.io.out.rx.rsp.ready && rxrspSliceID === i.U
    }).orR
    rxrsp.ready := rxrsp.bits.opcode === PCrdGrant || Mux(
      rxrspIsStashPrefetch,
      stashRxRspReady,
      Mux(rxrspIsMMIO, mmio.io.rx.rsp.ready, rxrspSliceReady)
    )

    val rxdat = Wire(DecoupledIO(new CHIDAT))
    val rxdatIsStashPrefetch = isStashPrefetchID(rxdat.bits.txnID)
    val rxdatIsMMIO = rxdat.bits.txnID.head(1).asBool && !rxdatIsStashPrefetch
    val rxdatSliceID = getSliceID(rxdat.bits.txnID)
    assert(!rxdat.valid || !rxdatIsStashPrefetch, "Speculative prefetch should not receive RXDAT")
    slices.zipWithIndex.foreach { case (s, i) =>
      s.io.out.rx.dat.valid := rxdat.valid && rxdatSliceID === i.U && !rxdatIsMMIO && !rxdatIsStashPrefetch
      s.io.out.rx.dat.bits := rxdat.bits
      s.io.out.rx.dat.bits.txnID := restoreTXNID(rxdat.bits.txnID)
    }
    mmio.io.rx.dat.valid := rxdat.valid && rxdatIsMMIO
    mmio.io.rx.dat.bits := rxdat.bits
    mmio.io.rx.dat.bits.txnID := restoreTXNID(rxdat.bits.txnID)
    val rxdatSliceReady = Cat(slices.zipWithIndex.map {
      case (s, i) => s.io.out.rx.dat.ready && rxdatSliceID === i.U
    }).orR
    rxdat.ready := Mux(
      rxdatIsStashPrefetch,
      true.B,
      Mux(rxdatIsMMIO, mmio.io.rx.dat.ready, rxdatSliceReady)
    )

    val txreqStash = txreq.bits.opcode === StashOnceShared ||
      txreq.bits.opcode === StashOnceUnique ||
      txreq.bits.opcode === WriteUniqueFullStash ||
      txreq.bits.opcode === WriteUniquePtlStash

    XSPerfAccumulate("l2_l3_txreq_fire", txreq.fire)
    XSPerfAccumulate("l2_l3_txreq_stash", txreq.fire && txreqStash)
    XSPerfAccumulate("l2_l3_txreq_qos15", txreq.fire && txreq.bits.qos >= 15.U)
    XSPerfAccumulate("l2_l3_txreq_qos14", txreq.fire && txreq.bits.qos === 14.U)
    XSPerfAccumulate("l2_l3_txreq_qos8", txreq.fire && txreq.bits.qos === 8.U)
    XSPerfAccumulate("l2_l3_txreq_qos1", txreq.fire && txreq.bits.qos === 1.U)
    XSPerfAccumulate("l2_l3_txreq_qos0", txreq.fire && txreq.bits.qos === 0.U)
    XSPerfAccumulate("l2_l3_txreq_lowqos_head", txreq.valid && txreq.bits.qos < 14.U)
    XSPerfAccumulate("l2_l3_txreq_demand_stall", txreq.valid && txreq.bits.qos >= 15.U && !txreq.ready)
    XSPerfAccumulate("l2_l3_txreq_prefetch_stall", txreq.valid && txreq.bits.qos < 14.U && !txreq.ready)

    if (p(EnableL2DecoupledDownstreamCHI)) {
      io.decoupledCHI.get.tx.req <> txreq
      io.decoupledCHI.get.tx.rsp <> txrsp
      io.decoupledCHI.get.tx.dat <> txdat
      rxsnp <> io.decoupledCHI.get.rx.snp
      rxrsp <> Pipeline(io.decoupledCHI.get.rx.rsp)
      rxdat <> Pipeline(io.decoupledCHI.get.rx.dat)
    } else {
      val linkMonitor = Module(new LinkMonitor)
      val rxdatPipe = Pipeline(linkMonitor.io.in.rx.dat)
      val rxrspPipe = Pipeline(linkMonitor.io.in.rx.rsp)
      linkMonitor.io.in.tx.req <> txreq
      linkMonitor.io.in.tx.rsp <> txrsp
      linkMonitor.io.in.tx.dat <> txdat
      rxsnp <> linkMonitor.io.in.rx.snp
      rxrsp <> rxrspPipe
      rxdat <> rxdatPipe
      io.lcreditCHI.get <> linkMonitor.io.out
      linkMonitor.io.nodeID := io.nodeID
      linkMonitor.io.exitco.foreach { _ :=
        Cat(slices.zipWithIndex.map { case (s, i) => s.io.l2FlushDone.getOrElse(false.B)}).andR && io.cpu_wfi.getOrElse(false.B)
      }
    }

    // Decode actual completer IDs, not the destination L2 slice encoded in txnID.
    val cbusyCompleters = (cacheParams.hnNodeIds ++ cacheParams.snNodeIds).distinct
    prefetcher.foreach { pf =>
      Seq(
        (rxrsp.fire && !rxrspIsMMIO, rxrsp.bits.srcID, rxrsp.bits.cBusy),
        (rxdat.fire && !rxdatIsMMIO, rxdat.bits.srcID, rxdat.bits.cBusy)
      ).zipWithIndex.foreach { case ((fire, src, busy), lane) =>
        val matches = cbusyCompleters.map(id => src === id.U)
        pf.io.cbusySamples(lane).valid :=
          fire && busy.isDefined.B && (if (matches.nonEmpty) VecInit(matches).asUInt.orR else false.B)
        pf.io.cbusySamples(lane).bits.endpoint :=
          (if (matches.nonEmpty) OHToUInt(VecInit(matches)) else 0.U)
        pf.io.cbusySamples(lane).bits.busy := busy.getOrElse(0.U)
      }
    }

    val rspFromSn = rxrsp.fire && !rxrspIsMMIO && cBusyFromSn(rxrsp.bits.srcID)
    val datFromSn = rxdat.fire && !rxdatIsMMIO && cBusyFromSn(rxdat.bits.srcID)
    when(rxrsp.fire && !rxrspIsMMIO) {
      val rspCBusy = rxrsp.bits.cBusy.getOrElse(0.U(3.W))
      when(cBusyFromSn(rxrsp.bits.srcID)) {
        snCBusy := rspCBusy
      }.elsewhen(cBusyFromHn(rxrsp.bits.srcID)) {
        hnCBusy(rxrspSliceID) := rspCBusy
      }
    }
    when(rxdat.fire && !rxdatIsMMIO) {
      val datCBusy = rxdat.bits.cBusy.getOrElse(0.U(3.W))
      when(cBusyFromSn(rxdat.bits.srcID)) {
        snCBusy := datCBusy
      }.elsewhen(cBusyFromHn(rxdat.bits.srcID)) {
        hnCBusy(rxdatSliceID) := datCBusy
      }
    }
    when(rspFromSn || datFromSn) {
      snCBusyIdle := 0.U
    }.elsewhen(snCBusy(1, 0) =/= 0.U) {
      // DMT CompData may never return to this RN. Decay a stale SN hint so
      // already-accepted CHI prefetch can drain and demand cannot deadlock.
      when(snCBusyIdle === 1023.U) {
        snCBusy := 0.U
        snCBusyIdle := 0.U
      }.otherwise {
        snCBusyIdle := snCBusyIdle + 1.U
      }
    }

    XSPerfAccumulate("pcrd_count", pCrdQueue_s2.io.enq.fire)
    XSPerfAccumulate("cbusy_from_sn", rspFromSn || datFromSn)
    val cBusyFromHnRsp = rxrsp.fire && !rxrspIsMMIO && cBusyFromHn(rxrsp.bits.srcID)
    val cBusyFromHnDat = rxdat.fire && !rxdatIsMMIO && cBusyFromHn(rxdat.bits.srcID)
    XSPerfAccumulate("cbusy_from_hn", cBusyFromHnRsp || cBusyFromHnDat)
    XSPerfAccumulate("cbusy_sn_hot", snCBusy(1, 0) >= 2.U)
    XSPerfAccumulate("cbusy_sn_decay", snCBusyIdle === 1023.U && snCBusy(1, 0) =/= 0.U)
    XSPerfAccumulate("cbusy_hn_hot", PopCount(VecInit(hnCBusy.map(_(1, 0) >= 2.U))))
    val snHotPrev = RegNext(snCBusy(1, 0) >= 2.U, false.B)
    XSPerfAccumulate("cbusy_sn_release", snHotPrev && snCBusy(1, 0) < 2.U)
    XSPerfAccumulate("cbusy_sn_release_txreq", snHotPrev && snCBusy(1, 0) < 2.U && txreq.fire)

    val perfEvents = Seq(("noEvent", 0.U)) ++ slices.zipWithIndex.map {
      case (slide, slide_idx) =>
        slide.getPerfEvents.map{case (str, idx) => ("Slice" + slide_idx.toString + "_" + str, idx)}
    }.flatten
    generatePerfEvent()

    // ECC error
    if (enableECC) {
      val l2ECCArb = Module(new Arbiter(new L2CacheErrorInfo()(l2ECCParams), slices.size))
      val slices_l2ECC = slices.zipWithIndex.map {
        case (s, i) =>
          val sliceError = Wire(DecoupledIO(new L2CacheErrorInfo()(l2ECCParams)))
          sliceError := s.io.error
          sliceError.bits.address := restoreAddress(s.io.error.bits.address, i)
          sliceError
      }
      l2ECCArb.io.in <> VecInit(slices_l2ECC)
      l2ECCArb.io.out.ready := true.B
      io.error.valid := l2ECCArb.io.out.fire && l2ECCArb.io.out.bits.valid
      io.error.address := l2ECCArb.io.out.bits.address
    } else {
      io.error.valid := false.B
      io.error.address := 0.U.asTypeOf(io.error.address)
    }

    //L2 Flush Done
    io.l2FlushDone.foreach(_ :=  VecInit(slices.zipWithIndex.map { case (s, i) => s.io.l2FlushDone.getOrElse(false.B)}).reduce(_&_) )

    // Refill hint
    if (enableHintGuidedGrant) {
      // for timing consideration, hint should latch one cycle before sending to L1
      // instead of adding a Pipeline/Queue to latch here, we just set hintQueue in GrantBuf & CustomL1Hint "flow=false"
      val l1HintArbs = Seq.tabulate(hintChannelCount)(_ => Module(new RRArbiter(new L2ToL1HintInsideL2()(l2ECCParams), slices.size, true)))

      slices.zipWithIndex.foreach { case (s, i) =>
        val sliceHintChannelOH = if (hintChannelCount == 1) {
          Seq(true.B)
        } else {
          Seq(!s.io.l1Hint.bits.dualPort, s.io.l1Hint.bits.dualPort)
        }
        for (ch <- 0 until hintChannelCount) {
          l1HintArbs(ch).io.in(i).valid := s.io.l1Hint.valid && s.io.l1Hint.bits.isDcache && sliceHintChannelOH(ch)
          l1HintArbs(ch).io.in(i).bits := s.io.l1Hint.bits
        }
        s.io.l1Hint.ready := Mux(
          s.io.l1Hint.valid && s.io.l1Hint.bits.isDcache,
          Mux1H(sliceHintChannelOH.take(hintChannelCount), l1HintArbs.map(_.io.in(i).ready)),
          true.B
        )
      }

      val hintFireVec = Wire(Vec(hintChannelCount, Bool()))
      val hintChosenVec = Wire(Vec(hintChannelCount, UInt(banks.W)))
      hintFireVec.foreach(_ := false.B)
      hintChosenVec.foreach(_ := 0.U)

      for (ch <- 0 until hintChannelCount) {
        io.l2_hint(ch).valid := l1HintArbs(ch).io.out.fire && l1HintArbs(ch).io.out.bits.hasData
        io.l2_hint(ch).bits.sourceId := l1HintArbs(ch).io.out.bits.sourceId
        io.l2_hint(ch).bits.isKeyword := l1HintArbs(ch).io.out.bits.isKeyword
        l1HintArbs(ch).io.out.ready := !RegNext(io.l2_hint(ch).valid, false.B)
        hintFireVec(ch) := io.l2_hint(ch).valid
        hintChosenVec(ch) := l1HintArbs(ch).io.chosen
      }

      for (ch <- 0 until hintChannelCount) {
        hintChosen(ch) := hintChosenVec(ch)
        hintFire(ch) := hintFireVec(ch)
      }
    }
    // ==================== Prefetch replenish (after slice initilize)===================
    prefetcher.foreach{ p =>
      for ((f, s) <- p.pfFeedbackVec zip slices) {
        f.replaceRecord := s.io.replaceRecord.get
        f.dataRefill := s.io.dataRefill.get
        f.dirResult := s.io.dirResult.get
        f.pfStatInMSHR := s.io.pfStatInMSHR.get
        f.busContention := s.io.busContention.get
      }
    }

    // ==================== TopDown ====================
    val topDown = topDownOpt.map(_ => Module(new TopDownMonitor()(p.alterPartial {
      case EdgeInKey => node.in.head._2
      case EdgeOutKey => node.out.head._2
      case BankBitsKey => bankBits
    })))
    val pfMonitor = prefetchOpt.map(_ => Module(new prefetch.PrefetcherMonitor()(p.alterPartial {
      case EdgeInKey => node.in.head._2
      case EdgeOutKey => node.out.head._2
      case BankBitsKey => bankBits
    })))
    pfMonitor.foreach { m =>
      for ((s, i) <- slices.zipWithIndex) {
        m.io.sliceStat(i) := s.io.pfMonitorStat.get
      }
      if (hasCDP) {
        prefetcher.foreach(_.cdpio.pfStat.get := m.io.stat)
      }
    }
    topDown match {
      case Some(t) =>
        for ((s, i) <- slices.zipWithIndex) {
          t.io.msStatus(i) := s.io.msStatus.get
          t.io.msAlloc(i) := s.io.msAlloc.get
          t.io.dirResult(i) := s.io.dirResult.get
          t.io.pfStatInMSHR(i) := s.io.pfStatInMSHR.get
          t.io.pfSent(i) := s.io.pfSent.get
        }
        t.io.debugTopDown <> io.debugTopDown
      case None => io.debugTopDown.l2MissMatch := false.B
    }

    val sliceAMshrFull = slices.map(_.io.aMshrFull).reduce(_ || _)
    // L1 issue throttle is L2-local MSHR pressure only. pftQueue.full is an L2
    // prefetch hold/overwrite condition and must not stall timely L1 demand-side
    // prefetch issue, otherwise late L1 prefetch explodes when SN is busy.
    io.l2PfqBusy := sliceAMshrFull
    XSPerfAccumulate("l2_a_mshr_full", sliceAMshrFull)
    XSPerfAccumulate("l2_pftq_full_any", prefetcher.map(_.io.l2PfqBusy).getOrElse(false.B))
    io.l2Miss := RegNext(slices.map(_.io.l2Miss).reduce(_ || _))

    // ==================== XSPerf Counters ====================
    val grant_data_fire = slices.map { slice =>
      val (first, _, _, _) = node.in.head._2.count(slice.io.in.d)
      slice.io.in.d.fire && first && slice.io.in.d.bits.opcode === GrantData
    }
    XSPerfAccumulate("grant_data_fire", PopCount(VecInit(grant_data_fire)))

    private val sigFromSrams = Option.when(cacheParams.hasDFT)(SramHelper.genBroadCastBundleTop())
    private val cg = Option.when(cacheParams.hasMbist)(utility.ClockGate.genTeSrc)
    if (cacheParams.hasMbist) {
      cg.get.cgen := io.dft.get.cgen
    }
    sigFromSrams.foreach { sig => sig := DontCare }
    sigFromSrams.zip(io.dft).foreach {
      case (sig, dft) =>
        if (cacheParams.hasMbist) {
          sig.ram_hold := dft.ram_hold
          sig.ram_bypass := dft.ram_bypass
          sig.ram_bp_clken := dft.ram_bp_clken
          sig.ram_aux_clk := dft.ram_aux_clk
          sig.ram_aux_ckbp := dft.ram_aux_ckbp
          sig.ram_mcp_hold := dft.ram_mcp_hold
          sig.cgen := dft.cgen
        }
        if (cacheParams.hasSramCtl) {
          sig.ram_ctl := dft.ram_ctl
        }
    }

    private val mbistPl = MbistPipeline.PlaceMbistPipeline(Int.MaxValue, "L2Cache", cacheParams.hasMbist)
    private val l2MbistIntf = if (cacheParams.hasMbist) {
      val params = mbistPl.get.nodeParams
      val intf = Some(Module(new MbistInterface(
        params = Seq(params),
        ids = Seq(mbistPl.get.childrenIds),
        name = s"MbistIntfL2",
        pipelineNum = 1
      )))
      intf.get.toPipeline.head <> mbistPl.get.mbist
      if (cacheParams.hartId == 0) mbistPl.get.registerCSV(intf.get.info, "MbistL2")
      intf.get.mbist := DontCare
      dontTouch(intf.get.mbist)
      //TODO: add mbist controller connections here
      intf
    } else {
      None
    }
  }

  lazy val module = new CoupledL2Imp(this)
}
