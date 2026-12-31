// SPDX-License-Identifier: MulanPSL-2.0
package xscache.coupledL2.prefetch

import chisel3._
import chisel3.experimental.ExtModule
import chisel3.util.{Cat, HasExtModuleInline, MuxCase, PopCount}
import org.chipsalliance.cde.config.Parameters
import utility.{Constantin, FileRegisters, XSPerfAccumulate}
import xs.utils.DifftestCompat
import xscache.coupledL2.BopOrigin

class BopLookup(implicit p: Parameters) extends PrefetchBundle {
  val line = UInt(vaddrBitsOpt.get.W)
  val load = Bool()
  val store = Bool()
  val l1pf = Bool()
}

private[prefetch] class BopPcFilter(implicit p: Parameters) extends BOPModule {
  require(banks <= 4 && noOffsetAddrBits <= 62 && pcBitOpt.get <= 64)
  val io = IO(new Bundle {
    val lookups = Input(Vec(banks, new BopLookup))
    val pc = Input(UInt(pcBitOpt.get.W))
    val origin = Input(UInt(2.W))
    val candidates = Input(UInt(2.W))
    val offsets = Input(Vec(2, SInt(offsetWidth.W)))
    val targets = Input(Vec(2, UInt(noOffsetAddrBits.W)))
    val blocked = Output(UInt(2.W))
  })

  val enabled = Constantin.createRecord(s"bop_pc_filter_enable${cacheParams.hartId}", initValue = true)
  val creditL1 = Constantin.createRecord(s"bop_pc_credit_l1pf${cacheParams.hartId}", initValue = false)
  val model = Module(new BopPcFilterModel)
  model.clock := clock
  model.hart := cacheParams.hartId.U
  model.clear := reset.asBool
  model.creditL1 := creditL1
  model.pc := io.pc
  model.origin := io.origin
  model.mask := io.candidates
  for (i <- io.targets.indices) {
    model.target(i) := io.targets(i)
    model.offset(i) := io.offsets(i).pad(32).asUInt
  }
  for (i <- model.feedback.indices) {
    if (i < banks) {
      val event = io.lookups(i)
      val kind = MuxCase(0.U(2.W), Seq(event.load -> 1.U, event.store -> 2.U, event.l1pf -> 3.U))
      model.feedback(i) := Cat(event.line, kind)
    } else {
      model.feedback(i) := 0.U
    }
  }

  val result = model.result
  io.blocked := Mux(enabled, result(1, 0) & io.candidates, 0.U)
  for ((source, name) <- Seq(BopOrigin.load -> "load", BopOrigin.stream -> "stream", BopOrigin.stride -> "stride")) {
    val valid = io.origin === source
    XSPerfAccumulate(s"pc_${name}_candidates", Mux(valid, PopCount(io.candidates), 0.U))
    XSPerfAccumulate(s"pc_${name}_blocked", Mux(valid, PopCount(io.blocked), 0.U))
  }
  XSPerfAccumulate("pc_bypass_candidates", Mux(io.origin === BopOrigin.unknown, PopCount(io.candidates), 0.U))
  XSPerfAccumulate("pc_blocked_primary", io.blocked(0))
  XSPerfAccumulate("pc_blocked_secondary", io.blocked(1))
  XSPerfAccumulate("pc_feedback_load", result(4, 2))
  XSPerfAccumulate("pc_feedback_store", result(7, 5))
  XSPerfAccumulate("pc_feedback_l1pf_seen", result(10, 8))
  XSPerfAccumulate("pc_duplicate_target", result(12, 11))
  XSPerfAccumulate("pc_feedback_expired", result(31, 13))
}

// One call per cycle. All banks resolve previous targets before either new lane is scored.
private[prefetch] class BopPcFilterModel extends ExtModule with HasExtModuleInline {
  val clock = IO(Input(Clock()))
  val hart = IO(Input(UInt(32.W)))
  val clear = IO(Input(Bool()))
  val creditL1 = IO(Input(Bool()))
  val pc = IO(Input(UInt(64.W)))
  val origin = IO(Input(UInt(32.W)))
  val mask = IO(Input(UInt(32.W)))
  val offset = IO(Input(Vec(2, UInt(32.W))))
  val target = IO(Input(Vec(2, UInt(64.W))))
  val feedback = IO(Input(Vec(4, UInt(64.W))))
  val result = IO(Output(UInt(32.W)))

  private val source = scala.io.Source.fromResource("BopPcFilter.cpp")
  private val model = try source.mkString finally source.close()
  try {
    val registry = Class.forName("difftest.DifftestModule$")
    val instance = registry.getField("MODULE$").get(null)
    registry.getMethod("createCppDPICModule", classOf[String], classOf[String]).invoke(instance, "bop_pc_step", model)
  } catch {
    case _: ClassNotFoundException => FileRegisters.add("BopPcFilter.cpp", model)
  }

  DifftestCompat.createCppExtModule(
    desiredName,
    s"""
       |extern "C" uint32_t bop_pc_step(uint32_t, uint8_t, uint8_t, uint64_t, uint32_t, uint32_t,
       |    uint32_t, uint32_t, uint64_t, uint64_t, uint64_t, uint64_t, uint64_t, uint64_t);
       |void $desiredName(uint32_t hart, uint8_t clear, uint8_t creditL1, uint64_t pc, uint32_t origin,
       |    uint32_t mask, uint32_t o0, uint32_t o1, uint64_t t0, uint64_t t1, uint64_t f0, uint64_t f1,
       |    uint64_t f2, uint64_t f3, uint32_t& result) {
       |  result = bop_pc_step(hart, clear, creditL1, pc, origin, mask, o0, o1, t0, t1, f0, f1, f2, f3);
       |}
       |""".stripMargin
  )
  setInline(
    s"$desiredName.sv",
    s"""
       |module $desiredName(
       |  input clock, input [31:0] hart, input clear, input creditL1, input [63:0] pc,
       |  input [31:0] origin, mask, offset_0, offset_1,
       |  input [63:0] target_0, target_1, feedback_0, feedback_1, feedback_2, feedback_3,
       |  output reg [31:0] result
       |);
       |  import "DPI-C" function int unsigned bop_pc_step(
       |    input int unsigned hart, input bit clear, input bit creditL1, input longint unsigned pc,
       |    input int unsigned origin, mask, o0, o1, input longint unsigned t0, t1, f0, f1, f2, f3);
       |  always @(negedge clock)
       |    result <= bop_pc_step(hart, clear, creditL1, pc, origin, mask, offset_0, offset_1,
       |                          target_0, target_1, feedback_0, feedback_1, feedback_2, feedback_3);
       |endmodule
       |""".stripMargin
  )
}
