package xscache.prism

import chisel3._

/** Diagnostic records use decimal fields and the emitting module's reset-relative cycle. */
class PrismTrace(enabled: Boolean) {
  private val cycle = Option.when(enabled) {
    val value = RegInit(0.U(64.W))
    value := value + 1.U
    value
  }

  def apply(event: String, valid: Bool, fields: (String, Bits)*): Unit = {
    if (enabled) {
      val format = s"PRISM event=$event cycle=%d" + fields.map(field => s" ${field._1}=%d").mkString + "\n"
      when(valid) { printf(Printable.pack(format, (cycle.get +: fields.map(_._2)): _*)) }
    }
  }
}
