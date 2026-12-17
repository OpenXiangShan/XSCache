// SPDX-License-Identifier: MulanPSL-2.0
package xscache.coupledL2.prefetch

import chisel3._
import chisel3.experimental.ExtModule
import chisel3.util.HasExtModuleInline
import utility.FileRegisters
import xs.utils.DifftestCompat

// Simulation only. The eight lanes use full line addresses after the RTL page check.
// Both backends return the query mask at the same edge as the original SRAM read.
private[prefetch] class ExactStudentMemory extends ExtModule with HasExtModuleInline {
  val clock  = IO(Input(Clock()))
  val hart   = IO(Input(UInt(32.W)))
  val clear  = IO(Input(Bool()))
  val query  = IO(Input(Bool()))
  val line   = IO(Input(UInt(64.W)))
  val writes = IO(Input(UInt(8.W)))
  val target = IO(Input(Vec(8, UInt(64.W))))
  val hits   = IO(Output(UInt(8.W)))
  val async  = IO(Output(Bool()))

  private val source = scala.io.Source.fromResource("BopExactStudent.cpp")
  private val model =
    try source.mkString
    finally source.close()
  // Standalone XSCache has no difftest dependency. Emit the same DPI source
  // next to its other simulation files when the XiangShan registry is absent.
  try {
    val registry = Class.forName("difftest.DifftestModule$")
    val instance = registry.getField("MODULE$").get(null)
    registry.getMethod("createCppDPICModule", classOf[String], classOf[String]).invoke(
      instance,
      "bop_exact_step",
      model
    )
  } catch {
    case _: ClassNotFoundException => FileRegisters.add("BopExactStudent.cpp", model)
  }
  DifftestCompat.createCppExtModule(
    desiredName,
    s"""
       |extern "C" uint8_t bop_exact_step(uint32_t, uint8_t, uint8_t, uint64_t, uint8_t,
       |    uint64_t, uint64_t, uint64_t, uint64_t, uint64_t, uint64_t, uint64_t, uint64_t);
       |void $desiredName(uint32_t hart, uint8_t clear, uint8_t query, uint64_t line, uint8_t writes,
       |    uint64_t a, uint64_t b, uint64_t c, uint64_t d, uint64_t e, uint64_t f, uint64_t g, uint64_t h,
       |    uint8_t& hits, uint8_t& async) {
       |  async = 1;
       |  hits = bop_exact_step(hart, clear, query, line, writes, a, b, c, d, e, f, g, h);
       |}
       |""".stripMargin
  )
  private val targets = (0 until 8).map(i => s"target_$i").mkString(", ")
  setInline(
    s"$desiredName.sv",
    s"""
       |module $desiredName(
       |  input clock, input [31:0] hart, input clear, input query, input [63:0] line, input [7:0] writes,
       |  input [63:0] $targets, output reg [7:0] hits, output async
       |);
       |  import "DPI-C" function byte unsigned bop_exact_step(
       |    input int unsigned hart, input bit clear, input bit query, input longint unsigned line,
       |    input byte unsigned writes, input longint unsigned a, b, c, d, e, f, g, h);
       |  assign async = 1'b0;
       |  always @(posedge clock)
       |    hits <= bop_exact_step(hart, clear, query, line, writes, $targets);
       |endmodule
       |""".stripMargin
  )
}
