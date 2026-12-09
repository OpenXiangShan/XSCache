package xscache.openLLC

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import xscache.tpmeta.{TPMetaCacheEviction, TPMetaCachePort, TPMetaCacheResult}

class LLCTPMetaVictim(implicit p: Parameters) extends LLCBundle {
  val way = UInt(wayBits.W)
  val tag = UInt(tagBits.W)
}

class LLCTPMetaRequest(implicit p: Parameters) extends LLCBundle {
  val set = UInt(setBits.W)
  val owner = UInt(tpMetaTagBits.W)
  val write = Bool()
  val data = UInt((blockBytes * 8).W)
  val bank = Option.when(cacheParams.shareTPMeta)(UInt(bankBits.W))
  val releasedVictim = Option.when(cacheParams.shareTPMeta)(Valid(new LLCTPMetaVictim))
}

class LLCTPMetaResult(implicit p: Parameters) extends TPMetaCacheResult(
  p(OpenLLCParamKey).tpMetaOwnerBits.get + log2Ceil(p(OpenLLCParamKey).clientCaches.size),
  p(OpenLLCParamKey).blockBytes * 8
) {
  val set = UInt(log2Ceil(p(OpenLLCParamKey).sets).W)
}

class LLCTPMetaPort(implicit p: Parameters) extends LLCBundle {
  val request = Flipped(Decoupled(new LLCTPMetaRequest))
  val result = Decoupled(new LLCTPMetaResult)
  val refillEviction = Option.when(cacheParams.shareTPMeta)(Decoupled(
    new TPMetaCacheEviction(setBits, tpMetaTagBits)))
}

class LLCTPMetaRouter(implicit p: Parameters) extends LLCModule {
  require(cacheParams.enableTPMeta && isPow2(banks) && isPow2(cacheParams.sets) && numRNs > 0)
  private val lineBits = fullAddressBits - offsetBits
  private val dataBits = blockBytes * 8
  val io = IO(new Bundle {
    val client = Vec(numRNs, new TPMetaCachePort(lineBits, tpMetaLocalOwnerBits, dataBits, tpMetaBankSetBits))
    val slice = Vec(banks, Flipped(new LLCTPMetaPort))
  })

  private def inBank(line: UInt, bank: Int): Bool =
    if (bankBits == 0) true.B else line(bankBits - 1, 0) === bank.U

  private def source(owner: UInt): UInt =
    if (tpMetaSourceBits == 0) 0.U else owner(tpMetaTagBits - 1, tpMetaLocalOwnerBits)

  private val requests = Seq.fill(banks)(Module(new RRArbiter(new LLCTPMetaRequest, numRNs)))
  private val results = Seq.fill(numRNs)(Module(new RRArbiter(new TPMetaCacheResult(tpMetaLocalOwnerBits, dataBits), banks)))
  private val evictionSources = if (cacheParams.shareTPMeta) banks * 2 else banks
  private val evictions = Seq.fill(numRNs)(Module(new RRArbiter(
    new TPMetaCacheEviction(tpMetaBankSetBits, tpMetaLocalOwnerBits), evictionSources)))

  private def bankSet(set: UInt, bank: Int): UInt =
    if (bankBits == 0) set else Cat(set, bank.U(bankBits.W))

  for ((port, client) <- io.client.zipWithIndex) {
    for ((arb, bank) <- requests.zipWithIndex) {
      val in = arb.io.in(client)
      in.valid := port.request.valid && inBank(port.request.bits.line, bank)
      in.bits.set := (port.request.bits.line >> bankBits)(setBits - 1, 0)
      in.bits.owner := (if (tpMetaSourceBits == 0) port.request.bits.owner
        else Cat(client.U(tpMetaSourceBits.W), port.request.bits.owner))
      in.bits.write := port.request.bits.write
      in.bits.data := port.request.bits.data
      in.bits.bank.foreach(_ := bank.U)
      in.bits.releasedVictim.foreach(victim => victim := 0.U.asTypeOf(victim))
    }
    port.request.ready := requests.zipWithIndex.map { case (arb, bank) =>
      inBank(port.request.bits.line, bank) && arb.io.in(client).ready
    }.reduce(_ || _)
    port.result <> results(client).io.out
    port.eviction.get <> evictions(client).io.out
  }

  for ((port, bank) <- io.slice.zipWithIndex) {
    port.request <> requests(bank).io.out
    val response = port.result
    val notificationSent = RegInit(false.B)
    val notify = response.valid && response.bits.evictedOwner.valid && !notificationSent
    val canReply = !response.bits.evictedOwner.valid || notificationSent
    for (client <- io.client.indices) {
      val reply = results(client).io.in(bank)
      val eviction = evictions(client).io.in(bank)
      reply.valid := response.valid && canReply && source(response.bits.owner) === client.U
      reply.bits.owner := response.bits.owner(tpMetaLocalOwnerBits - 1, 0)
      reply.bits.write := response.bits.write
      reply.bits.success := response.bits.success
      reply.bits.data := response.bits.data
      reply.bits.evictedOwner := 0.U.asTypeOf(reply.bits.evictedOwner)
      eviction.valid := notify && source(response.bits.evictedOwner.bits) === client.U
      eviction.bits.owner := response.bits.evictedOwner.bits(tpMetaLocalOwnerBits - 1, 0)
      eviction.bits.location := bankSet(response.bits.set, bank)
    }
    response.ready := results.zipWithIndex.map { case (arb, client) =>
      canReply && source(response.bits.owner) === client.U && arb.io.in(bank).ready
    }.reduce(_ || _)
    when(evictions.map(_.io.in(bank).fire).reduce(_ || _)) { notificationSent := true.B }
    when(response.fire) { notificationSent := false.B }
    when(response.valid) {
      assert(source(response.bits.owner) < numRNs.U)
      when(response.bits.evictedOwner.valid) { assert(source(response.bits.evictedOwner.bits) < numRNs.U) }
    }
    port.refillEviction.foreach { notice =>
      val owner = source(notice.bits.owner)
      for (client <- io.client.indices) {
        val eviction = evictions(client).io.in(bank + banks)
        eviction.valid := notice.valid && owner === client.U
        eviction.bits.owner := notice.bits.owner(tpMetaLocalOwnerBits - 1, 0)
        eviction.bits.location := bankSet(notice.bits.location, bank)
      }
      notice.ready := evictions.zipWithIndex.map { case (arb, client) =>
        owner === client.U && arb.io.in(bank + banks).ready
      }.reduce(_ || _)
      when(notice.valid) { assert(owner < numRNs.U) }
    }
  }
}
