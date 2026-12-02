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

package xscache.coupledL2

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import utility.ParallelPriorityMux
import xscache.coupledL2.utils._

class MSHRBufRead(implicit p: Parameters) extends L2Bundle {
  val id = Output(UInt(mshrBits.W))
}

class MSHRBufResp(implicit p: Parameters) extends L2Bundle {
  val data = Output(new DSBlock)
}

class MSHRBufWrite(implicit p: Parameters) extends L2Bundle {
  val id = Output(UInt(mshrBits.W))
  val data = Output(new DSBlock)
  val beatMask = Output(UInt(beatSize.W))
}

// MSHR Buffer is used when MSHR needs to save data, so each buffer entry corresponds to an MSHR
class MSHRBuffer(wPorts: Int = 1, rPorts: Int = 1)(implicit p: Parameters) extends L2Module {
  val io = IO(new Bundle() {
    val r = Flipped(Vec(rPorts, ValidIO(new MSHRBufRead)))
    val resp = Vec(rPorts, new MSHRBufResp)
    val w = Vec(wPorts, Flipped(ValidIO(new MSHRBufWrite)))
  })

  val buffer = Reg(Vec(mshrsAll, Vec(beatSize, UInt((beatBytes * 8).W))))

  buffer.zipWithIndex.foreach {
    case (block, i) =>
      val wens = VecInit(io.w.map(w => w.valid && w.bits.id === i.U)).asUInt
      assert(PopCount(wens) <= 2.U, "triple write to the same MSHR buffer entry")

      val write = if (rPorts == 1) PriorityMux(wens, io.w.map(_.bits))
        else ParallelPriorityMux(wens, io.w.map(_.bits))
      when(wens.orR) {
        block.zip(write.beatMask.asBools).zipWithIndex.foreach { case ((beat, sel), i) =>
          when (sel) { beat := write.data.data((i+1) * beatBytes * 8 - 1, i * beatBytes * 8) }
        }
      }
  }

  for ((read, response) <- io.r.zip(io.resp)) {
    val slot = read.bits.id(log2Up(mshrsAll) - 1, 0)
    val indexedData = buffer(slot).asUInt
    val rdata = if (rPorts == 1) indexedData else Mux(read.bits.id < mshrsAll.U, indexedData, 0.U)
    response.data.data := RegEnable(rdata, 0.U.asTypeOf(rdata), read.valid)
  }
}

// may consider just choose an empty entry to insert
// instead of using MSHRId to index
// by this, we can reduce the size of MSHRBuffer
// yet another problem, MSHR may be unable to insert because of FULL
