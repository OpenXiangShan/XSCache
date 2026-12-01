// Copyright (c) 2026 Beijing Institute of Open Source Chip (BOSC)
// XiangShan is licensed under Mulan PSL v2.
// You may obtain a copy of Mulan PSL v2 at http://license.coscl.org.cn/MulanPSL2

package xscache.coupledL2.prefetch

import chisel3._
import utility.Constantin

object BopRuntimeConstant {
  // Check the complete Constantin value before narrowing it to its hardware range.
  def apply(name: String, default: BigInt, minimum: BigInt, maximum: BigInt): UInt = {
    require(default >= minimum && default <= maximum)
    val raw = Constantin.createRecord(name, default)
    assert(raw >= minimum.U && raw <= maximum.U, s"Invalid Constantin value for $name")
    raw(math.max(1, maximum.bitLength) - 1, 0)
  }
}

class BopCongestionControl extends Bundle {
  val enabled = Bool()
  val state = UInt(2.W)
  val hardDisable = Bool()
}

class BopLearningControl extends Bundle {
  val enabled = Bool()
  val badScore = UInt(5.W)
  val roundMax = UInt(8.W)
}
