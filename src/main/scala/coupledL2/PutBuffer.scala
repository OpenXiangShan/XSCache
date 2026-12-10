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
import freechips.rocketchip.tilelink._
import org.chipsalliance.cde.config.Parameters
import utility.XSPerfAccumulate

/** Full-line A receive slots, held until MainPipe writes DS or captures data for putBuf. */
class PutBuffer(implicit p: Parameters) extends L2Module {
  private val entries = cacheParams.storeOffloadPutEntries
  private val idxBits = math.max(1, log2Ceil(entries))
  val io = IO(new Bundle {
    val a = Flipped(Decoupled(new TLBundleA(edgeIn.bundle)))
    val header = Input(new TaskBundle)
    val task = Decoupled(new TaskBundle)
    val busy = Output(Bool())
    val read = Flipped(Valid(UInt(idxBits.W)))
    val resp = Valid(new DSBlock)
    val release = Flipped(Valid(UInt(idxBits.W)))
  })

  val allocated = RegInit(VecInit(Seq.fill(entries)(false.B)))
  val complete = RegInit(VecInit(Seq.fill(entries)(false.B)))
  val headers = Reg(Vec(entries, new TaskBundle))
  val data = Reg(Vec(entries, Vec(beatSize, UInt((beatBytes * 8).W))))
  val receiving = RegInit(false.B)
  val recvIdx = Reg(UInt(idxBits.W))
  val beat = RegInit(0.U(math.max(1, log2Ceil(beatSize)).W))
  io.busy := allocated.asUInt.orR
  val free = VecInit(allocated.map(!_)).asUInt
  val slot = if (entries == 1) 0.U(0.W) else Mux(receiving, recvIdx, PriorityEncoder(free))
  val readIdx = if (entries == 1) 0.U(0.W) else io.read.bits
  val releaseIdx = if (entries == 1) 0.U(0.W) else io.release.bits
  val last = if (beatSize == 1) true.B else receiving && beat === (beatSize - 1).U

  io.a.ready := receiving || free.orR
  when(io.a.fire) {
    assert(io.a.bits.opcode === TLMessages.PutFullData)
    assert(io.a.bits.size === offsetBits.U)
    assert(io.a.bits.address(offsetBits - 1, 0) === 0.U)
    assert(io.a.bits.mask.andR)
    // TODO: support corrupt Store Offload Put input and its error response.
    assert(!io.a.bits.corrupt, "Store Offload Put input error handling is not implemented")
    data(slot)(Mux(receiving, beat, 0.U)) := io.a.bits.data
    when(!receiving) {
      allocated(slot) := true.B
      headers(slot) := io.header
      headers(slot).putBufIdx := slot
      recvIdx := slot
    }.otherwise {
      assert(io.header.sourceId === headers(slot).sourceId)
      assert(io.header.tag === headers(slot).tag && io.header.set === headers(slot).set)
      assert(io.header.param === headers(slot).param && io.header.size === headers(slot).size)
      assert(io.header.preferLLC === headers(slot).preferLLC)
    }
    receiving := !last
    beat := Mux(last, 0.U, Mux(receiving, beat + 1.U, 1.U))
    when(last) { complete(slot) := true.B }
  }

  val tasks = Module(new RRArbiter(new TaskBundle, entries))
  for (i <- 0 until entries) {
    tasks.io.in(i).valid := complete(i)
    tasks.io.in(i).bits := headers(i)
    when(tasks.io.in(i).fire) { complete(i) := false.B }
  }
  io.task <> tasks.io.out
  io.resp.valid := RegNext(io.read.valid, false.B)
  io.resp.bits.data := RegEnable(data(readIdx).asUInt, io.read.valid)
  when(io.read.valid) {
    assert(io.read.bits < entries.U && allocated(readIdx) && !complete(readIdx))
    assert(!receiving || recvIdx =/= io.read.bits)
  }
  when(io.release.valid) {
    assert(io.release.bits < entries.U && allocated(releaseIdx))
    assert(!complete(releaseIdx) && (!receiving || recvIdx =/= io.release.bits))
    allocated(releaseIdx) := false.B
  }
  XSPerfAccumulate("store_offload_put_beats", io.a.fire)
  XSPerfAccumulate("store_offload_put_full", io.a.valid && !io.a.ready)
  XSPerfAccumulate("store_offload_put_tasks", io.task.fire)
}
