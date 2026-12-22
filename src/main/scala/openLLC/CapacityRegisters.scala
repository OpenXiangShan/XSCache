package xscache.openLLC


import chisel3._
import chisel3.util._
import freechips.rocketchip.diplomacy._
import freechips.rocketchip.regmapper._
import freechips.rocketchip.tilelink._
import org.chipsalliance.cde.config.Parameters

class OpenLLCCapacityController(address: AddressSet)(implicit p: Parameters) extends LazyModule {
  val node = TLRegisterNode(
    address = Seq(address),
    device = new SimpleDevice("llc-qos", Seq("xiangshan,llc-cbqri")),
    beatBytes = 8,
    concurrency = 1,
    undefZero = true
  )

  lazy val module = new ControllerImp

  class ControllerImp extends LazyModuleImp(this) {
    val capacity = IO(Flipped(new OpenLLCCapacityIO))
    val banks = capacity.events
    CapacityRegisters(node, capacity.wayMasks, capacity.occupancy, banks.map(_.insert),
      banks.map(bank => bank.remove -> bank.eviction),
      banks.map(bank => (bank.access.valid, bank.access.bits, bank.miss)))
  }
}

object CapacityRegisters {
  def apply(
    node: TLRegisterNode,
    wayMasks: Vec[UInt],
    resident: Vec[UInt],
    installs: Seq[ValidIO[UInt]],
    removals: Seq[(ValidIO[UInt], Bool)],
    accesses: Seq[(Bool, UInt, Bool)]
  ): Unit = {
    val nWays = wayMasks.head.getWidth
    require(nWays > 0 && nWays <= 32)
    val allWays = ((BigInt(1) << nWays) - 1).U(nWays.W)
    val masks = RegInit(VecInit(Seq.fill(16)(allWays)))
    val blockMask = RegInit(0.U(nWays.W))
    wayMasks := masks

    def writable(value: UInt, write: ValidIO[UInt]): RegField =
      RegField(32, value.pad(32), RegWriteFn { (valid, data) =>
        write.valid := valid
        write.bits := data
        true.B
      })

    def control(write: ValidIO[UInt], status: UInt, fields: BigInt): Seq[RegField] = {
      val command = RegEnable(write.bits & fields.U(32.W), 0.U(32.W), write.valid)
      val result = RegEnable(status.pad(32), 0.U(32.W), write.valid)
      Seq(writable(command, write), RegField.r(32, result))
    }

    val alloc = Wire(Valid(UInt(32.W)))
    val maskWrite = Wire(Valid(UInt(32.W)))
    val allocOp = alloc.bits(4, 0)
    val rcid = alloc.bits(11, 8)
    val allocStatus = MuxCase(1.U, Seq(
      (allocOp =/= 1.U && allocOp =/= 2.U) -> 2.U,
      alloc.bits(19, 12).orR -> 3.U,
      (allocOp === 1.U && !blockMask.orR) -> 5.U
    ))
    when(maskWrite.valid) { blockMask := maskWrite.bits(nWays - 1, 0) }
    when(alloc.valid && allocStatus === 1.U) {
      when(allocOp === 1.U) { masks(rcid) := blockMask }
        .otherwise { blockMask := masks(rcid) }
    }

    val monitor = Wire(Valid(UInt(32.W)))
    val monOp = monitor.bits(4, 0)
    val mcid = monitor.bits(13, 8)
    val event = monitor.bits(27, 20)
    val occupancy = 1.U
    val access = 128.U
    val miss = 129.U
    val eviction = 130.U
    val supported = Seq(0.U, occupancy, access, miss, eviction).map(_ === event).reduce(_ || _)
    val monStatus = MuxCase(1.U, Seq(
      (monOp =/= 1.U && monOp =/= 2.U && monOp =/= 24.U) -> 2.U,
      monitor.bits(19, 14).orR -> 3.U,
      (monOp === 1.U && !supported) -> 4.U
    ))
    val execute = monitor.valid && monStatus === 1.U
    val events = RegInit(VecInit(Seq.fill(64)(0.U(8.W))))
    val counters = RegInit(VecInit(Seq.fill(64)(0.U(63.W))))
    val snapshot = RegInit(0.U(64.W))
    when(execute && monOp === 2.U) { snapshot := counters(mcid) }
    when(execute && monOp === 24.U) { snapshot := resident(mcid) }

    for (id <- 0 until 64) {
      val added = PopCount(installs.map(port => port.valid && port.bits === id.U))
      val removed = removals.map { case (port, _) => port.valid && port.bits === id.U }
      val lost = PopCount(removed)
      val evicted = removals.zip(removed).map { case ((_, eviction), active) => active && eviction }
      val hits = accesses.map { case (valid, mcid, _) => valid && mcid === id.U }
      val misses = accesses.zip(hits).map { case ((_, _, miss), active) => active && miss }
      val count = counters(id)
      val selected = events(id)
      val increment = Mux1H(Seq(
        (selected === access) -> PopCount(hits),
        (selected === miss) -> PopCount(misses),
        (selected === eviction) -> PopCount(evicted)
      ))
      when(execute && monOp === 1.U && mcid === id.U) {
        events(id) := event
        when(event.orR) { count := 0.U }
      }.elsewhen(selected === occupancy) {
        when(added > lost) { count := count + (added - lost) }
        when(lost > added) {
          val delta = lost - added
          count := Mux(count >= delta, count - delta, 0.U)
        }
      }.elsewhen(increment.orR) {
        count := count + increment
      }
    }

    node.regmap(
      0x00 -> Seq(RegField.r(64, ((nWays << 8) | 0x10).U(64.W))),
      0x08 -> control(monitor, monStatus, 0x0fffff1f),
      0x10 -> Seq(RegField.r(64, snapshot)),
      0x18 -> control(alloc, allocStatus, 0x000fff1f),
      0x20 -> Seq(writable(blockMask, maskWrite), RegField.r(32, 0.U(32.W))),
      0x28 -> Seq(RegField.r(64, 0.U(64.W))),
      0x1000 -> Seq(RegField.r(64, 0x0f.U(64.W)))
    )
  }
}
