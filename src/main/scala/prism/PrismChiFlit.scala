package xscache.prism

import chisel3._

object PrismChiFlit {
  /** Match the explicit field order in the existing CHI credit converters. */
  def unpack[T <: Bundle](flit: UInt, prototype: T): T = {
    val decoded = Wire(prototype)
    var low = 0
    decoded.getElements.reverse.foreach { field =>
      val width = field.getWidth
      if (width > 0) {
        field := flit(low + width - 1, low).asTypeOf(field.cloneType)
        low += width
      }
    }
    decoded
  }
}
