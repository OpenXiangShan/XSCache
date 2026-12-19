package xscache.openLLC

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import xscache.coupledL2.utils.SRAMTemplate
import xscache.prism._

/** Serial metadata transactions share the LLC's real data array with ordinary traffic. */
class PrismMetaBank(implicit p: Parameters) extends LLCModule {
  PrismGeometry.llc(cacheParams)
  require(cacheParams.ways == 16 && blockBytes == 64 && beatBytes == 32)
  require(setsForMetadata <= 8192)

  private def setsForMetadata = cacheParams.sets

  val io = IO(new Bundle {
    val normalRead = Flipped(Valid(new DSRequest))
    val normalWrite = Flipped(Valid(new DSRequest))
    val normalWriteData = Input(new DSBlock)
    val normalReadData = Output(new DSBlock)
    val command = Flipped(Decoupled(new PrismMetaCommand))
    val result = Decoupled(new PrismMetaResult)
    val markovWays = Input(UInt(4.W))
    val patWays = Input(UInt(2.W))
    val initialized = Output(Bool())
    val busy = Output(Bool())
    val metadataRead = Output(Bool())
    val metadataWrite = Output(Bool())
    val wantsRead = Output(Bool())
    val wantsWrite = Output(Bool())
    // The partition controller uses this only after all commands have drained.
    val clear = Flipped(Decoupled(new PrismMetaAddress))
    val clearDone = Output(Bool())
  })

  val storage = Module(new DataStorage)
  val transaction = Module(new PrismMetaLine)
  val validArray = Module(new SRAMTemplate(UInt(15.W), setsForMetadata, singlePort = true))
  val initializing = RegInit(true.B)
  val initSet = RegInit(0.U(setBits.W))
  val idle :: validRead :: dataRead :: dataWait :: returnData :: holdLine :: clearing :: Nil = Enum(7)
  val state = RegInit(idle)
  val address = Reg(new PrismMetaAddress)
  val clearTransaction = RegInit(false.B)
  val validBits = Reg(UInt(10.W))
  val response = Reg(new PrismStoredLine)
  val readDelay = RegInit(0.U(2.W))
  val metadataBit = 15.U - address.way
  val decodedValidity = PrismSecded.decode(validArray.io.r.resp.data(0))

  transaction.io.command.valid := io.command.valid && !initializing && state === idle && !io.clear.valid
  transaction.io.command.bits := io.command.bits
  io.command.ready := transaction.io.command.ready && !initializing && state === idle && !io.clear.valid
  io.result <> transaction.io.result
  transaction.io.markovWays := io.markovWays
  transaction.io.patWays := io.patWays
  io.clear.ready := !initializing && state === idle && transaction.io.command.ready
  io.clearDone := state === clearing
  io.initialized := !initializing
  io.busy := state =/= idle || !transaction.io.command.ready

  storage.io.read := io.normalRead
  storage.io.write := io.normalWrite
  storage.io.wdata := io.normalWriteData
  io.normalReadData := storage.io.rdata
  io.metadataRead := false.B
  io.metadataWrite := false.B
  io.wantsRead := state === dataRead
  io.wantsWrite := transaction.io.write.valid

  val startRead = transaction.io.read.fire || io.clear.fire
  val requestedAddress = Mux(io.clear.fire, io.clear.bits, transaction.io.read.bits)
  transaction.io.read.ready := state === idle && !initializing && !io.clear.fire
  validArray.io.r(startRead, requestedAddress.set(setBits - 1, 0))
  validArray.io.w(false.B, 0.U, 0.U, 1.U)
  transaction.io.readResult.valid := state === returnData
  transaction.io.readResult.bits := response
  transaction.io.write.ready := state === holdLine && !io.normalWrite.valid

  when(initializing) {
    validArray.io.w(true.B, 0.U, initSet, 1.U)
    when(initSet === (setsForMetadata - 1).U) { initializing := false.B }
      .otherwise { initSet := initSet + 1.U }
  }
  when(startRead) {
    assert(requestedAddress.way >= 6.U)
    assert(requestedAddress.set < setsForMetadata.U)
    address := requestedAddress
    clearTransaction := io.clear.fire
    state := validRead
  }
  when(state === validRead) {
    validBits := Mux(decodedValidity.uncorrectable, 0.U, decodedValidity.corrected)
    response := 0.U.asTypeOf(response)
    response.corrected := decodedValidity.correctable && !decodedValidity.uncorrectable
    response.corrupt := decodedValidity.uncorrectable
    val rowValid = !decodedValidity.uncorrectable && decodedValidity.corrected(metadataBit)
    response.valid := rowValid
    state := Mux(clearTransaction, clearing, Mux(rowValid, dataRead, returnData))
    // Correct the validity row while the transaction still owns it.
    when(decodedValidity.correctable || decodedValidity.uncorrectable) {
      validArray.io.w(true.B,
        PrismSecded.encode(Mux(decodedValidity.uncorrectable, 0.U(10.W), decodedValidity.corrected)),
        address.set(setBits - 1, 0), 1.U)
    }
  }
  when(state === dataRead && !io.normalRead.valid) {
    storage.io.read.valid := true.B
    storage.io.read.bits.set := address.set
    storage.io.read.bits.way := address.way
    io.metadataRead := true.B
    readDelay := 2.U
    state := dataWait
  }
  when(state === dataWait) {
    readDelay := readDelay - 1.U
    when(readDelay === 1.U) {
      response.bits := storage.io.rdata.asUInt
      state := returnData
    }
  }
  when(transaction.io.readResult.fire) { state := holdLine }

  when(transaction.io.write.fire) {
    assert(transaction.io.write.bits.address.asUInt === address.asUInt)
    storage.io.write.valid := true.B
    storage.io.write.bits.set := address.set
    storage.io.write.bits.way := address.way
    storage.io.wdata := transaction.io.write.bits.bits.asTypeOf(new DSBlock)
    io.metadataWrite := true.B
    validArray.io.w(true.B, PrismSecded.encode(validBits | UIntToOH(metadataBit, 10)),
      address.set(setBits - 1, 0), 1.U)
  }
  when(transaction.io.invalidate.valid) {
    assert(state === returnData)
    validArray.io.w(true.B, PrismSecded.encode(validBits & ~UIntToOH(metadataBit, 10)),
      address.set(setBits - 1, 0), 1.U)
  }
  when(io.result.fire) { state := idle }
  when(state === clearing) {
    validArray.io.w(true.B, PrismSecded.encode(validBits & ~UIntToOH(metadataBit, 10)),
      address.set(setBits - 1, 0), 1.U)
    state := idle
  }
  val diagnostic = new PrismTrace(cacheParams.prism.get.trace)
  diagnostic("metadata_ds_read", io.metadataRead, "bank" -> address.bank,
    "set" -> address.set, "way" -> address.way)
  diagnostic("metadata_ds_write", io.metadataWrite, "bank" -> address.bank,
    "set" -> address.set, "way" -> address.way)
  diagnostic("metadata_clear", io.clear.fire, "bank" -> io.clear.bits.bank,
    "set" -> io.clear.bits.set, "way" -> io.clear.bits.way)
}
