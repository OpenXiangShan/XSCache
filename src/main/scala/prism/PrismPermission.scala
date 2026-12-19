package xscache.prism

import chisel3._

class PrismPermission extends Bundle {
  val epoch = UInt(32.W)
  val kill = Bool()
}

class PrismTicket extends Bundle {
  val sequence = UInt(64.W)
  val step = UInt(3.W)
  val permissionEpoch = UInt(32.W)
}

object PrismPermission {
  def stale(source: UInt, ticket: PrismTicket, permission: PrismPermission): Bool =
    source.orR && (permission.kill || ticket.permissionEpoch =/= permission.epoch)
}
