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

    val pipeReqPending_s1 = Input(Bool())
    val pipeStatusVec = Flipped(Vec(4, ValidIO(new PipeStatusWithCHI)))
    val toReqArb = Output(new TXBlockBundle)

    val sliceId = Input(UInt(bankBits.W))
  })

  require(chiOpt.isDefined)

  val queue = Module(new Queue(new CHIREQ, entries = pipeQueueEntries, flow = false))

  val pipePending = io.pipeStatusVec.map(status => status.valid && status.bits.mshrTask && status.bits.toTXREQ)
  val inflightCnt = queue.io.count +& PopCount(io.pipeReqPending_s1 +: pipePending)

  assert(inflightCnt <= pipeQueueEntries.U, "in-flight overflow at TXREQ")
  assert(!io.pipeReq.valid || queue.io.enq.ready, "TXREQ should always be ready for pipeline req")

  io.toReqArb.blockMSHRReqEntrance := inflightCnt >= pipeQueueEntries.U
  val roomForDirectAndPipe = inflightCnt < (pipeQueueEntries - 1).U
  val directReqReady = !io.pipeReq.valid && roomForDirectAndPipe

  queue.io.enq.valid := io.pipeReq.valid || io.mshrReq.valid && directReqReady
  queue.io.enq.bits := Mux(io.pipeReq.valid, io.pipeReq.bits, io.mshrReq.bits)

  io.pipeReq.ready := true.B
  io.mshrReq.ready := directReqReady

  // Decoupled2LCredit(queue.io.deq, io.out)
  io.out <> queue.io.deq
  io.out.bits.tgtID := SAM(sam).lookup(io.out.bits.addr)
  io.out.bits.size := log2Ceil(blockBytes).U(SIZE_WIDTH.W) // TODO
  io.out.bits.addr := restoreAddressUInt(queue.io.deq.bits.addr, io.sliceId)
}
