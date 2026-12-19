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

package xscache.coupledL2

import chisel3._
import chisel3.util._
import utility._
import org.chipsalliance.cde.config.Parameters
import xscache.chi.{CHIREQ, SAM}
import xscache.prism.PrismOrigin

class PrismFirstRead(implicit p: Parameters) extends CoupledL2Bundle {
  val first = Bool()
  val id = UInt(mshrBits.W)
  val source = UInt(2.W)
  val ticket = new xscache.prism.PrismTicket
}

class TXBlockBundle(implicit p: Parameters) extends CoupledL2Bundle {
  // val blockSinkBReqEntrance = Bool()
  val blockMSHRReqEntrance = Bool()

  def apply() = 0.U.asTypeOf(this)
}

class TXREQ(implicit p: Parameters) extends CoupledL2Module {
  val io = IO(new Bundle() {
    val pipeReq = Flipped(DecoupledIO(new CHIREQ()))
    val mshrReq = Flipped(DecoupledIO(new CHIREQ()))
    val out = DecoupledIO(new CHIREQ())
    val mshrOrigin = cacheParams.prism.map(_ => Input(new PrismOrigin))
    val outOrigin = cacheParams.prism.map(_ => Output(new PrismOrigin))
    val prismPermission = cacheParams.prism.map(_ => Input(new xscache.prism.PrismPermission))
    val prismFirst = cacheParams.prism.map(_ => Input(new PrismFirstRead))
    val prismKilled = cacheParams.prism.map(_ => Input(Vec(mshrsAll, Bool())))
    val prismCommit = cacheParams.prism.map(_ => Valid(new PrismFirstRead))
    val prismCancel = cacheParams.prism.map(_ => Valid(new PrismFirstRead))
    val pipePrismSource = cacheParams.prism.map(_ => Input(UInt(2.W)))
    val prismIdle = cacheParams.prism.map(_ => Output(Bool()))

    val pipeStatusVec = Flipped(Vec(5, ValidIO(new PipeStatusWithCHI)))
    val toReqArb = Output(new TXBlockBundle)

    val sliceId = Input(UInt(bankBits.W))
  })

  assert(!io.pipeReq.valid || io.pipeReq.ready, "TXREQ should always be ready for pipeline req")
  require(chiOpt.isDefined)

  // TODO: an mshrsAll-entry queue is too much, evaluate for a proper size later
  val queue = Module(new Queue(new CHIREQ, entries = mshrsAll, flow = false))
  
  // Back pressure logic from TXREQ
  val queueCnt = queue.io.count
  // TODO: this may be imprecise, review this later
  val pipeStatus_s1_s5 = io.pipeStatusVec
  val pipeStatus_s2_s5 = pipeStatus_s1_s5.tail
  val pipeStatus_s1 = pipeStatus_s1_s5.head
  val pipeStatus_s2 = pipeStatus_s1_s5(1)
  val s2ReturnCredit = pipeStatus_s2.valid && !(pipeStatus_s2.bits.mshrTask && pipeStatus_s2.bits.toTXREQ)
  // inflightCnt equals the number of reqs on s2~s5 that may flow into TXREQ soon, plus queueCnt.
  // The calculation of inflightCnt might be imprecise and leads to false positive back pressue.
  val inflightCnt = PopCount(Cat(pipeStatus_s2_s5.map(s => s.valid && s.bits.mshrTask && s.bits.toTXREQ))) +
//    pipeStatus_s1.valid.asUInt +
    1.U - s2ReturnCredit.asUInt + //Fix Timing: always take credit and s2 return if not take 
    queueCnt

  assert(inflightCnt <= mshrsAll.U, "in-flight overflow at TXREQ")

  val noSpace = inflightCnt >= mshrsAll.U

  io.toReqArb.blockMSHRReqEntrance := noSpace

  queue.io.enq.valid := io.pipeReq.valid || io.mshrReq.valid && !noSpace
  queue.io.enq.bits := Mux(io.pipeReq.valid, io.pipeReq.bits, io.mshrReq.bits)

  io.pipeReq.ready := true.B
  io.mshrReq.ready := !io.pipeReq.valid && !noSpace

  // Decoupled2LCredit(queue.io.deq, io.out)
  io.out <> queue.io.deq
  cacheParams.prism.foreach { params =>
    val first = Module(new Queue(new PrismFirstRead, entries = mshrsAll, flow = false))
    first.io.enq.valid := queue.io.enq.valid
    first.io.enq.bits := Mux(io.pipeReq.valid, 0.U.asTypeOf(new PrismFirstRead), io.prismFirst.get)
    when(io.pipeReq.valid) { first.io.enq.bits.source := io.pipePrismSource.get }
    val head = first.io.deq.bits
    val headIndex = if (mshrsAll == 1) 0.U else head.id(log2Ceil(mshrsAll) - 1, 0)
    val stale = xscache.prism.PrismPermission.stale(head.source, head.ticket, io.prismPermission.get) ||
      io.prismKilled.get(headIndex)
    val drop = queue.io.deq.valid && head.first && stale
    io.out.valid := queue.io.deq.valid && !drop
    queue.io.deq.ready := io.out.ready || drop
    first.io.deq.ready := queue.io.deq.ready
    io.prismCommit.get.valid := io.out.fire && head.first
    io.prismCommit.get.bits := head
    io.prismCancel.get.valid := drop
    io.prismCancel.get.bits := head
    assert(first.io.enq.ready === queue.io.enq.ready)
    assert(first.io.deq.valid === queue.io.deq.valid)
    when(queue.io.deq.valid && head.first) {
      assert(head.id < mshrsAll.U)
      assert(head.id === queue.io.deq.bits.txnID)
    }
    val pending = RegInit(0.U(log2Ceil(mshrsAll + 1).W))
    val arrived = first.io.enq.fire && first.io.enq.bits.source.orR
    val departed = first.io.deq.fire && head.source.orR
    pending := pending + arrived.asUInt - departed.asUInt
    io.prismIdle.get := pending === 0.U
    assert(pending +& arrived.asUInt >= departed.asUInt)
    assert(!(io.prismCommit.get.valid && io.prismCancel.get.valid))
    val diagnostic = new xscache.prism.PrismTrace(params.trace)
    diagnostic("read_queued", first.io.enq.fire && first.io.enq.bits.first,
      "bank" -> p(SliceIdKey).U, "seq" -> first.io.enq.bits.ticket.sequence,
      "source" -> first.io.enq.bits.source, "step" -> first.io.enq.bits.ticket.step,
      "mshr" -> first.io.enq.bits.id)
    diagnostic("read_commit", io.prismCommit.get.valid, "bank" -> p(SliceIdKey).U,
      "seq" -> head.ticket.sequence, "source" -> head.source, "step" -> head.ticket.step,
      "mshr" -> head.id, "address" -> io.out.bits.addr)
    diagnostic("read_cancel", drop, "bank" -> p(SliceIdKey).U,
      "seq" -> head.ticket.sequence, "source" -> head.source, "step" -> head.ticket.step, "mshr" -> head.id)
    diagnostic("read_protocol", io.out.fire && head.source.orR && !head.first,
      "bank" -> p(SliceIdKey).U, "seq" -> head.ticket.sequence, "source" -> head.source,
      "step" -> head.ticket.step, "mshr" -> head.id, "opcode" -> io.out.bits.opcode,
      "address" -> io.out.bits.addr)
  }
  io.outOrigin.zip(io.mshrOrigin).foreach { case (out, in) =>
    val origins = Module(new Queue(new PrismOrigin, entries = mshrsAll, flow = false))
    origins.io.enq.valid := queue.io.enq.valid
    origins.io.enq.bits := Mux(io.pipeReq.valid, 0.U.asTypeOf(new PrismOrigin), in)
    origins.io.deq.ready := queue.io.deq.ready
    out := origins.io.deq.bits
    assert(origins.io.enq.ready === queue.io.enq.ready)
    assert(origins.io.deq.valid === queue.io.deq.valid)
  }
  io.out.bits.tgtID := SAM(sam).lookup(io.out.bits.addr)
  io.out.bits.size := log2Ceil(blockBytes).U(SIZE_WIDTH.W) // TODO
  io.out.bits.addr := restoreAddressUInt(queue.io.deq.bits.addr, io.sliceId)
}
