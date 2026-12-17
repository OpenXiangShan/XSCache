// SPDX-License-Identifier: MulanPSL-2.0
package xscache.coupledL2.prefetch

import chisel3._
import chisel3.experimental.ExtModule
import chisel3.util.HasExtModuleInline
import utility.FileRegisters
import xs.utils.DifftestCompat

// Simulation-only single-port history. Same-bank reads are idealized and counted.
private[prefetch] class OneBopBitmap extends ExtModule with HasExtModuleInline {
  val clock  = IO(Input(Clock()))
  val hart   = IO(Input(UInt(32.W)))
  val clear  = IO(Input(Bool()))
  val phase  = IO(Input(Bool()))
  val write  = IO(Input(Bool()))
  val line   = IO(Input(UInt(64.W)))
  val valid  = IO(Input(UInt(32.W)))
  val lookup = IO(Input(Vec(10, UInt(64.W))))
  val result = IO(Output(UInt(32.W)))

  private val source = scala.io.Source.fromResource("OneBopBitmap.cpp")
  private val model =
    try source.mkString
    finally source.close()
  // Standalone XSCache has no difftest dependency. Emit the same DPI source
  // next to its other simulation files when the XiangShan registry is absent.
  try {
    val registry = Class.forName("difftest.DifftestModule$")
    val instance = registry.getField("MODULE$").get(null)
    registry.getMethod("createCppDPICModule", classOf[String], classOf[String]).invoke(instance, "one_bop_step", model)
  } catch {
    case _: ClassNotFoundException => FileRegisters.add("OneBopBitmap.cpp", model)
  }
  DifftestCompat.createCppExtModule(
    desiredName,
    s"""
       |extern "C" uint32_t one_bop_step(uint32_t, uint8_t, uint8_t, uint8_t, uint64_t, uint32_t,
       |    uint64_t, uint64_t, uint64_t, uint64_t, uint64_t, uint64_t, uint64_t, uint64_t, uint64_t, uint64_t);
       |void $desiredName(uint32_t hart, uint8_t clear, uint8_t phase, uint8_t write, uint64_t line, uint32_t valid,
       |    uint64_t a, uint64_t b, uint64_t c, uint64_t d, uint64_t e, uint64_t f, uint64_t g, uint64_t h,
       |    uint64_t i, uint64_t j, uint32_t& result) {
       |  result = one_bop_step(hart, clear, phase, write, line, valid, a, b, c, d, e, f, g, h, i, j);
       |}
       |""".stripMargin
  )
  private val lines = (0 until 10).map(i => s"lookup_$i").mkString(", ")
  setInline(
    s"$desiredName.sv",
    s"""
       |module $desiredName(
       |  input clock, input [31:0] hart, input clear, input phase, input write,
       |  input [63:0] line, input [31:0] valid, input [63:0] $lines, output reg [31:0] result
       |);
       |  import "DPI-C" function int unsigned one_bop_step(
       |    input int unsigned hart, input bit clear, input bit phase, input bit write,
       |    input longint unsigned line, input int unsigned valid,
       |    input longint unsigned a, b, c, d, e, f, g, h, i, j);
       |  always @(negedge clock)
       |    result <= one_bop_step(hart, clear, phase, write, line, valid, $lines);
       |endmodule
       |""".stripMargin
  )
}
