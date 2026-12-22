package xscache.openLLC

import chisel3._
import chisel3.util._
import freechips.rocketchip.diplomacy._
import freechips.rocketchip.regmapper._
import freechips.rocketchip.tilelink._
import org.chipsalliance.cde.config.Parameters

class OpenLLCBandwidthController(address: AddressSet)(implicit p: Parameters) extends LazyModule {
  val node = TLRegisterNode(
    address = Seq(address),
    device = new SimpleDevice("llc-bandwidth", Seq("xiangshan,llc-bandwidth")),
    beatBytes = 8,
    concurrency = 1,
    undefZero = true
  )

  lazy val module = new ControllerImp

  class ControllerImp extends LazyModuleImp(this) {
    val events = IO(Input(Vec(p(OpenLLCParamKey).banks, new BandwidthEvents)))

    def readOnly(value: UInt): Seq[RegField] = Seq(RegField.r(64, value.pad(64)))
    def command(value: UInt, result: UInt, write: ValidIO[UInt]): Seq[RegField] = Seq(
      RegField(32, value, RegWriteFn { (valid, data) =>
        write.valid := valid
        write.bits := data
        true.B
      }),
      RegField.r(32, result.pad(32))
    )
    def accumulate(delta: UInt): UInt = {
      val count = RegInit(0.U(64.W))
      when(delta.orR) { count := count + delta }
      count
    }

    val monitor = Wire(Valid(UInt(32.W)))
    val op = monitor.bits(4, 0)
    val mcid = monitor.bits(13, 8)
    val event = monitor.bits(27, 20)
    val status = MuxCase(1.U, Seq(
      (op =/= 1.U && op =/= 2.U) -> 2.U,
      monitor.bits(19, 14).orR -> 3.U,
      (op === 1.U && event > 3.U) -> 4.U
    ))
    val monCommand = RegEnable(monitor.bits & 0x0fffff1f.U(32.W), 0.U(32.W), monitor.valid)
    val monStatus = RegEnable(status, 0.U(3.W), monitor.valid)
    val execute = monitor.valid && status === 1.U
    val errors = PopCount(events.map(_.error))
    val errorCount = accumulate(errors)
    val counters = Wire(Vec(64, UInt(64.W)))
    val requests = Wire(Vec(64, UInt(64.W)))
    val reads = Wire(Vec(64, UInt(64.W)))
    val writes = Wire(Vec(64, UInt(64.W)))
    val exemptReads = Wire(Vec(64, UInt(64.W)))
    for (id <- counters.indices) {
      def bytes(port: ValidIO[BandwidthBeat]): UInt =
        Mux(port.valid && port.bits.ssqosid(9, 4) === id.U, port.bits.bytes, 0.U)
      val readDelta = events.map(bank => bytes(bank.read)).reduce(_ +& _)
      val writeDelta = events.map(bank => bytes(bank.write)).reduce(_ +& _)
      val exemptDelta = events.map(bank => Mux(bank.read.bits.exempt, bytes(bank.read), 0.U)).reduce(_ +& _)
      val writeRequests = events.map(_.writeReq).map(port => port.valid && port.bits.ssqosid(9, 4) === id.U)
      requests(id) := accumulate(PopCount(writeRequests))
      reads(id) := accumulate(readDelta)
      writes(id) := accumulate(writeDelta)
      exemptReads(id) := accumulate(exemptDelta)

      val selected = RegInit(0.U(2.W))
      val count = RegInit(0.U(62.W))
      val overflow = RegInit(false.B)
      val invalid = RegInit(false.B)
      val delta = Mux(selected === 1.U, readDelta +& writeDelta, Mux(selected === 2.U, readDelta, writeDelta))
      val sum = count +& delta
      when(execute && op === 1.U && mcid === id.U) {
        selected := event(1, 0)
        when(event.orR) {
          count := 0.U
          overflow := false.B
          invalid := false.B
        }
      }.elsewhen(selected.orR) {
        count := sum(61, 0)
        overflow := overflow || sum(62)
        invalid := invalid || errors.orR
      }
      counters(id) := Cat(overflow, invalid, count)
    }
    val capture = execute && op === 2.U
    def snapshot(values: Vec[UInt]): Seq[RegField] = readOnly(RegEnable(values(mcid), 0.U(64.W), capture))

    node.regmap(
      0x00 -> readOnly(0x10.U),
      0x08 -> command(monCommand, monStatus, monitor),
      0x10 -> snapshot(counters),
      0x18 -> readOnly(0.U),
      0x20 -> readOnly(0.U),
      0x1070 -> readOnly(errorCount),
      0x1080 -> snapshot(requests),
      0x1088 -> snapshot(reads),
      0x1090 -> snapshot(writes),
      0x1098 -> snapshot(exemptReads)
    )
  }
}
