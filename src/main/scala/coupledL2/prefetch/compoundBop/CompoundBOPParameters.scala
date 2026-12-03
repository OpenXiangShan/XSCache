// Copyright (c) 2026 Institute of Computing Technology, Chinese Academy of Sciences
// XiangShan is licensed under Mulan PSL v2. See LICENSE for more details.

package xscache.coupledL2.prefetch.compoundBop

import chisel3.util.{isPow2, log2Ceil}
import xscache.coupledL2.prefetch.PrefetchParameters

object CompoundBOPDefaults {
  val vbopOffsets: Seq[Int] = Seq(
    -117, -147, -91, 117, 147, 91, -256, -250, -243, -240, -225, -216, -200, -192, -180, -162, -160, -150, -144, -135,
    -128, -125, -120, -108, -100, -96, -90, -81, -80, -75, -72, -64, -60, -54, -50, -48, -45, -40, -36, 32, 36, 40, 45,
    48, 50, 54, 60, 64, 72, 75, 80, 81, 90, 96, 100, 108, 120, 125, 128, 135, 144, 150, 160, 162, 180, 192, 200, 216,
    225, 240, 243, 250
  )
  val pbopOffsets: Seq[Int] = Seq(1, 2, 3, 4, 5, 6, 8, 9, 10, 12, 15, 16, 18, 20, 24, 25, 27, 30)
    .flatMap(x => Seq(x, -x)) :+ -32

  def mergeOffsets(vbop: Seq[Int], pbop: Seq[Int]): Seq[(Int, Int)] = {
    require(vbop.nonEmpty, "vbop.offsetList must not be empty")
    val prefixSize = vbop.indexOf(vbop.min)
    vbop.take(prefixSize).map((_, 0)) ++ (vbop.drop(prefixSize).map((_, 0)) ++ pbop.map((_, 1))).sortBy(_._1)
  }
}

case class CompoundBOPDomainParameters(
    offsetList: Seq[Int],
    studentPoolSize: Int,
    badScore: Int,
    useDelayOut: Boolean,
    reqBufferEntries: Int = 8,
    tlbWeight: Int = 1,
    issueWeight: Int = 1
)

case class CompoundBOPParameters(
    vbop: CompoundBOPDomainParameters = CompoundBOPDomainParameters(
      offsetList = CompoundBOPDefaults.vbopOffsets,
      studentPoolSize = 2,
      badScore = 2,
      useDelayOut = true,
      tlbWeight = 3,
      issueWeight = 3
    ),
    pbop: CompoundBOPDomainParameters =
      CompoundBOPDomainParameters(
        offsetList = CompoundBOPDefaults.pbopOffsets,
        studentPoolSize = 6,
        badScore = 0,
        useDelayOut = false
      ),
    bankNum: Int = 4,
    maxTestNum: Int = 2,
    teacherTestQueueEntries: Int = 4,
    rrTableEntries: Int = 256,
    rrTagBits: Int = 12,
    roundMax: Int = 33,
    scoreMax: Int = 24,
    fallbackBadScore: Int = 2,
    dQEntries: Int = 16,
    dQLatency: Int = 300,
    crossPage: Boolean = true,
    studentFilterTableBits: Int = 2048,
    studentFilterEntryBits: Int = 64,
    studentHashMode: String = "pairs_low9",
    studentHashAddrBits: Int = 50,
    studentPrimaryCoverageThresholdPct: Int = 33,
    studentExtraMarginalThresholdPct: Int = 3,
    // Promote a strong VBOP best when its own marginal is hidden by the current PBOP primary.
    secondChance: Boolean = true,
    confAlpha: Int = 0,
    issueConfThreshold: Int = 14,
    issueConfMax: Int = 15,
    issuePassDecrement: Int = 1,
    issueFailIncrement: Int = 2,
    recentFilterEntries: Int = 128,
    trainBufferEntries: Int = 4,
    tlbReplayCnt: Int = 10,
    enableRecentFilter: Boolean = false
) extends PrefetchParameters {
  override val hasPrefetchBit: Boolean = true
  override val hasPrefetchSrc: Boolean = true
  override val inflightEntries: Int = 16

  val domains: Seq[CompoundBOPDomainParameters] = Seq(vbop, pbop)
  domains.zipWithIndex.foreach { case (d, id) =>
    val name = if (id == 0) "vbop" else "pbop"
    require(d.offsetList.nonEmpty, s"$name.offsetList must not be empty")
    require(!d.offsetList.contains(0), s"$name.offsetList must not contain zero")
    require(d.offsetList.distinct.size == d.offsetList.size, s"$name.offsetList must contain unique offsets")
    require(d.studentPoolSize > 0, s"$name.studentPoolSize must be positive")
    require(d.badScore >= 0, s"$name.badScore must be nonnegative")
    require(d.reqBufferEntries > 0, s"$name.reqBufferEntries must be positive")
    require(d.tlbWeight > 0 && d.issueWeight > 0, s"$name.tlbWeight and issueWeight must be positive")
  }
  require(
    (vbop.offsetList.toSet intersect pbop.offsetList.toSet).isEmpty,
    "vbop.offsetList and pbop.offsetList must not overlap"
  )
  val offsets: Seq[(Int, Int)] = CompoundBOPDefaults.mergeOffsets(vbop.offsetList, pbop.offsetList)
  val offsetCount: Int = offsets.size
  val totalStudentSlots: Int = domains.map(_.studentPoolSize).sum
  require(totalStudentSlots <= 8, "total studentPoolSize must be at most 8")
  require(isPow2(bankNum), "bankNum must be a positive power of two")
  require(isPow2(rrTableEntries), "rrTableEntries must be a positive power of two")
  require(rrTableEntries % bankNum == 0, "rrTableEntries must be divisible by bankNum")
  require(
    maxTestNum >= 1 && maxTestNum <= bankNum && maxTestNum <= offsetCount,
    "maxTestNum must be in [1, min(bankNum, offsetCount)]"
  )
  require(teacherTestQueueEntries >= maxTestNum, "teacherTestQueueEntries must hold one complete test batch")
  require(rrTagBits > 0, "rrTagBits must be positive")
  require(roundMax > 0, "roundMax must be positive")
  require(scoreMax > 0, "scoreMax must be positive")
  require(fallbackBadScore >= 0, "fallbackBadScore must be nonnegative")
  require(dQEntries > 0 && dQLatency > 0, "dQEntries and dQLatency must be positive")
  require(
    isPow2(studentFilterTableBits) && studentFilterTableBits >= 1024,
    "studentFilterTableBits must be a power of two and at least 1024"
  )
  require(
    isPow2(studentFilterEntryBits) && studentFilterTableBits % studentFilterEntryBits == 0,
    "studentFilterEntryBits must be a power of two dividing studentFilterTableBits"
  )
  require(studentHashMode == "pairs_low9", "studentHashMode must be pairs_low9")
  require(studentHashAddrBits >= 16 && studentHashAddrBits <= 64, "studentHashAddrBits must be in [16, 64]")
  require(
    studentPrimaryCoverageThresholdPct >= 0 && studentPrimaryCoverageThresholdPct <= 100,
    "studentPrimaryCoverageThresholdPct must be in [0, 100]"
  )
  require(
    studentExtraMarginalThresholdPct >= 0 && studentExtraMarginalThresholdPct <= 100,
    "studentExtraMarginalThresholdPct must be in [0, 100]"
  )
  require(confAlpha == 0, "confAlpha must be zero")
  require(issueConfMax == 15, "issueConfMax must be 15")
  require(
    issueConfThreshold >= 0 && issueConfThreshold <= issueConfMax,
    "issueConfThreshold must be in [0, issueConfMax]"
  )
  require(
    issuePassDecrement > 0 && issueFailIncrement > 0,
    "issuePassDecrement and issueFailIncrement must be positive"
  )
  require(
    recentFilterEntries > 0 && trainBufferEntries > 0,
    "recentFilterEntries and trainBufferEntries must be positive"
  )
  require(tlbReplayCnt > 0, "tlbReplayCnt must be positive")

  val slotRanges: Seq[Range] = Seq(0 until vbop.studentPoolSize, vbop.studentPoolSize until totalStudentSlots)
  val slotDomains: Seq[Int] = domains.indices.flatMap(d => Seq.fill(domains(d).studentPoolSize)(d))
  val offsetWidth: Int = Iterator.from(2).find { width =>
    offsets.forall { case (off, _) =>
      BigInt(off) >= -(BigInt(1) << (width - 1)) && BigInt(off) < (BigInt(1) << (width - 1))
    }
  }.get
  val scoreBits: Int = math.max(1, BigInt(scoreMax).bitLength)
  val roundBits: Int = math.max(1, BigInt(roundMax).bitLength)
  val countBits: Int = math.max(1, (BigInt(offsetCount) * roundMax).bitLength)
  val poolIdxBits: Int = math.max(1, log2Ceil(totalStudentSlots))
  val rrIdxBits: Int = log2Ceil(rrTableEntries)
  val studentFilterRows: Int = studentFilterTableBits / studentFilterEntryBits
  val studentFilterRowBits: Int = math.max(1, log2Ceil(studentFilterRows))
  val studentFilterIdxBits: Int = log2Ceil(studentFilterTableBits)

  def describe: String = s"CompoundBOP trial_0149: offsets=${domains.map(_.offsetList.size).mkString("/")} " +
    s"total=$offsetCount slots=${domains.map(_.studentPoolSize).mkString("/")} " +
    s"bankNum=$bankNum maxTestNum=$maxTestNum testQueue=$teacherTestQueueEntries RR=$rrTableEntries/$rrTagBits " +
    s"roundMax=$roundMax scoreMax=$scoreMax scoreBits=$scoreBits countBits=$countBits " +
    s"DQ=$dQEntries/$dQLatency filter=$studentFilterTableBits x $totalStudentSlots row=$studentFilterEntryBits " +
    s"thresholdPct=$studentPrimaryCoverageThresholdPct/$studentExtraMarginalThresholdPct " +
    s"secondChance=$secondChance " +
    s"issueThreshold=$issueConfThreshold badScore=${domains.map(_.badScore).mkString("/")} " +
    s"delayOut=${domains.map(_.useDelayOut).mkString("/")} reqEntries=${domains.map(_.reqBufferEntries).mkString("/")} " +
    s"enableRecentFilter=$enableRecentFilter " +
    s"tlbWeights=${domains.map(_.tlbWeight).mkString("/")} issueWeights=${domains.map(_.issueWeight).mkString("/")}"
}
