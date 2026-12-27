package xscache.coupledL2.prefetch

import chisel3._
import chisel3.util._

/** One bank's T/U/D/P observations for the Scan and TPL2 sources.  Production
  * uses two-bit fields for concurrent drops and directory hits. The
  * simulation can widen eventBits to exercise saturation directly.
  */
class L2HintBankEvents(val eventBits: Int = 1) extends Bundle {
  val scanTimely = UInt(eventBits.W)
  val scanUnused = UInt(eventBits.W)
  val scanDuplicate = UInt(eventBits.W)
  val scanPressure = UInt(eventBits.W)
  val tpl2Timely = UInt(eventBits.W)
  val tpl2Unused = UInt(eventBits.W)
  val tpl2Duplicate = UInt(eventBits.W)
  val tpl2Pressure = UInt(eventBits.W)
}

/** Two-source L2 hint learner implementing the fixed v5.5 window policy.
  *
  * A qualified training handshake closes a shared 256-event window.  All bank
  * events presented on the closing cycle are included before either source is
  * evaluated.  Scan and TPL2 keep independent 16-bit saturating T/U/D/P
  * counters and independent tier state.  A tier change is carried by four
  * registers before it is visible at the L2-to-L1 interface.
  */
class L2HintLearner(banks: Int = 1, eventBits: Int = 1) extends Module {
  require(banks > 0, "L2HintLearner requires at least one bank")
  require(eventBits > 0, "L2HintLearner requires a positive event width")

  val io = IO(new Bundle {
    val enable = Input(Bool())
    val trainValid = Input(Bool())
    val events = Input(Vec(banks, new L2HintBankEvents(eventBits)))
    val scanTier = Output(UInt(2.W))
    val tpl2Tier = Output(UInt(2.W))
  })

  private val WindowEvents = 256
  private val MinReliableSamples = 16
  private val NoSampleRecoveryWindows = 32
  private val ReturnCycles = 4

  val trainCount = RegInit(0.U(8.W))
  val scanTierReg = RegInit(3.U(2.W))
  val tpl2TierReg = RegInit(3.U(2.W))
  val scanBadStreak = RegInit(0.U(2.W))
  val tpl2BadStreak = RegInit(0.U(2.W))
  val scanNoSampleWindows = RegInit(0.U(8.W))
  val tpl2NoSampleWindows = RegInit(0.U(8.W))

  val scanWindowTimely = RegInit(0.U(16.W))
  val scanWindowUnused = RegInit(0.U(16.W))
  val scanWindowDuplicate = RegInit(0.U(16.W))
  val scanWindowPressure = RegInit(0.U(16.W))
  val tpl2WindowTimely = RegInit(0.U(16.W))
  val tpl2WindowUnused = RegInit(0.U(16.W))
  val tpl2WindowDuplicate = RegInit(0.U(16.W))
  val tpl2WindowPressure = RegInit(0.U(16.W))

  val scanReturnValid = RegInit(VecInit(Seq.fill(ReturnCycles)(false.B)))
  val scanReturnTier = RegInit(VecInit(Seq.fill(ReturnCycles)(3.U(2.W))))
  val tpl2ReturnValid = RegInit(VecInit(Seq.fill(ReturnCycles)(false.B)))
  val tpl2ReturnTier = RegInit(VecInit(Seq.fill(ReturnCycles)(3.U(2.W))))

  val windowCloses = io.trainValid && trainCount === (WindowEvents - 1).U

  private def sumBanks(select: L2HintBankEvents => UInt): UInt = {
    val raw = io.events.map(select).reduce(_ +& _)
    if (raw.getWidth < 16) raw.pad(16) else raw
  }

  private def saturatingAdd(current: UInt, increment: UInt): UInt = {
    val sum = current +& increment
    Mux(sum > 0xffff.U, 0xffff.U(16.W), sum(15, 0))
  }

  private def evaluateWindow(
    currentTier: UInt,
    currentBadStreak: UInt,
    currentNoSample: UInt,
    timely: UInt,
    unused: UInt,
    duplicate: UInt,
    pressure: UInt
  ): (UInt, UInt, UInt, Bool, Bool) = {
    val resolved = timely +& unused
    val resource = duplicate +& pressure
    val reliable = resolved +& resource
    val enough = reliable >= MinReliableSamples.U

    val qualityBad = resolved >= 8.U && (timely * 8.U(4.W)) < resolved
    val pressureBad = (resource * 8.U(4.W)) >= (reliable * 7.U(3.W))
    val bad = qualityBad || pressureBad
    val good = !bad && resolved >= 8.U &&
      (timely * 2.U(2.W)) >= resolved &&
      (resource * 2.U(2.W)) <= reliable

    val badStreakIncrement = Mux(currentBadStreak >= 2.U, 2.U(2.W),
      (currentBadStreak +& 1.U)(1, 0))
    val noSampleIncrement = Mux(currentNoSample >= 255.U, 255.U(8.W),
      (currentNoSample +& 1.U)(7, 0))

    val decrease = enough && bad && currentTier > 0.U && badStreakIncrement >= 2.U
    val sparseIncrease = !enough && currentTier <= 1.U &&
      noSampleIncrement >= NoSampleRecoveryWindows.U
    val goodIncrease = enough && good && currentTier < 3.U
    val nextTier = Mux(decrease, (currentTier - 1.U)(1, 0),
      Mux(sparseIncrease || goodIncrease, (currentTier +& 1.U)(1, 0), currentTier))

    val nextBadRaw = Mux(!enough, currentBadStreak,
      Mux(bad, Mux(currentTier > 0.U, badStreakIncrement, 0.U(2.W)), 0.U(2.W)))
    val nextNoSampleRaw = Mux(enough, 0.U(8.W),
      Mux(currentTier <= 1.U, noSampleIncrement, currentNoSample))

    val changed = nextTier =/= currentTier
    val nextBadStreak = Mux(changed, 0.U(2.W), nextBadRaw)
    val nextNoSample = Mux(changed, 0.U(8.W), nextNoSampleRaw)
    (nextTier, nextBadStreak, nextNoSample, changed, enough)
  }

  val scanCombinedTimely = saturatingAdd(scanWindowTimely, sumBanks(_.scanTimely))
  val scanCombinedUnused = saturatingAdd(scanWindowUnused, sumBanks(_.scanUnused))
  val scanCombinedDuplicate = saturatingAdd(scanWindowDuplicate, sumBanks(_.scanDuplicate))
  val scanCombinedPressure = saturatingAdd(scanWindowPressure, sumBanks(_.scanPressure))
  val tpl2CombinedTimely = saturatingAdd(tpl2WindowTimely, sumBanks(_.tpl2Timely))
  val tpl2CombinedUnused = saturatingAdd(tpl2WindowUnused, sumBanks(_.tpl2Unused))
  val tpl2CombinedDuplicate = saturatingAdd(tpl2WindowDuplicate, sumBanks(_.tpl2Duplicate))
  val tpl2CombinedPressure = saturatingAdd(tpl2WindowPressure, sumBanks(_.tpl2Pressure))

  val scanEval = evaluateWindow(
    scanTierReg, scanBadStreak, scanNoSampleWindows,
    scanCombinedTimely, scanCombinedUnused, scanCombinedDuplicate, scanCombinedPressure
  )
  val tpl2Eval = evaluateWindow(
    tpl2TierReg, tpl2BadStreak, tpl2NoSampleWindows,
    tpl2CombinedTimely, tpl2CombinedUnused, tpl2CombinedDuplicate, tpl2CombinedPressure
  )

  val scanNextTier = Mux(windowCloses, scanEval._1, scanTierReg)
  val scanNextBadStreak = Mux(windowCloses, scanEval._2, scanBadStreak)
  val scanNextNoSample = Mux(windowCloses, scanEval._3, scanNoSampleWindows)
  val scanTierChange = windowCloses && scanEval._4

  val tpl2NextTier = Mux(windowCloses, tpl2Eval._1, tpl2TierReg)
  val tpl2NextBadStreak = Mux(windowCloses, tpl2Eval._2, tpl2BadStreak)
  val tpl2NextNoSample = Mux(windowCloses, tpl2Eval._3, tpl2NoSampleWindows)
  val tpl2TierChange = windowCloses && tpl2Eval._4

  val scanNextWindowTimely = Mux(windowCloses && scanEval._5, 0.U(16.W), scanCombinedTimely)
  val scanNextWindowUnused = Mux(windowCloses && scanEval._5, 0.U(16.W), scanCombinedUnused)
  val scanNextWindowDuplicate = Mux(windowCloses && scanEval._5, 0.U(16.W), scanCombinedDuplicate)
  val scanNextWindowPressure = Mux(windowCloses && scanEval._5, 0.U(16.W), scanCombinedPressure)
  val tpl2NextWindowTimely = Mux(windowCloses && tpl2Eval._5, 0.U(16.W), tpl2CombinedTimely)
  val tpl2NextWindowUnused = Mux(windowCloses && tpl2Eval._5, 0.U(16.W), tpl2CombinedUnused)
  val tpl2NextWindowDuplicate = Mux(windowCloses && tpl2Eval._5, 0.U(16.W), tpl2CombinedDuplicate)
  val tpl2NextWindowPressure = Mux(windowCloses && tpl2Eval._5, 0.U(16.W), tpl2CombinedPressure)

  when(io.enable) {
    trainCount := Mux(windowCloses, 0.U(8.W),
      Mux(io.trainValid, (trainCount +& 1.U)(7, 0), trainCount))
    scanTierReg := scanNextTier
    tpl2TierReg := tpl2NextTier
    scanBadStreak := scanNextBadStreak
    tpl2BadStreak := tpl2NextBadStreak
    scanNoSampleWindows := scanNextNoSample
    tpl2NoSampleWindows := tpl2NextNoSample

    scanWindowTimely := scanNextWindowTimely
    scanWindowUnused := scanNextWindowUnused
    scanWindowDuplicate := scanNextWindowDuplicate
    scanWindowPressure := scanNextWindowPressure
    tpl2WindowTimely := tpl2NextWindowTimely
    tpl2WindowUnused := tpl2NextWindowUnused
    tpl2WindowDuplicate := tpl2NextWindowDuplicate
    tpl2WindowPressure := tpl2NextWindowPressure

    scanReturnValid(0) := scanTierChange
    scanReturnTier(0) := scanNextTier
    tpl2ReturnValid(0) := tpl2TierChange
    tpl2ReturnTier(0) := tpl2NextTier
    for (i <- 1 until ReturnCycles) {
      scanReturnValid(i) := scanReturnValid(i - 1)
      when(scanReturnValid(i - 1)) {
        scanReturnTier(i) := scanReturnTier(i - 1)
      }
      tpl2ReturnValid(i) := tpl2ReturnValid(i - 1)
      when(tpl2ReturnValid(i - 1)) {
        tpl2ReturnTier(i) := tpl2ReturnTier(i - 1)
      }
    }
  }.otherwise {
    trainCount := 0.U(8.W)
    scanTierReg := 3.U(2.W)
    tpl2TierReg := 3.U(2.W)
    scanBadStreak := 0.U(2.W)
    tpl2BadStreak := 0.U(2.W)
    scanNoSampleWindows := 0.U(8.W)
    tpl2NoSampleWindows := 0.U(8.W)
    scanWindowTimely := 0.U(16.W)
    scanWindowUnused := 0.U(16.W)
    scanWindowDuplicate := 0.U(16.W)
    scanWindowPressure := 0.U(16.W)
    tpl2WindowTimely := 0.U(16.W)
    tpl2WindowUnused := 0.U(16.W)
    tpl2WindowDuplicate := 0.U(16.W)
    tpl2WindowPressure := 0.U(16.W)
    scanReturnValid := VecInit(Seq.fill(ReturnCycles)(false.B))
    scanReturnTier := VecInit(Seq.fill(ReturnCycles)(3.U(2.W)))
    tpl2ReturnValid := VecInit(Seq.fill(ReturnCycles)(false.B))
    tpl2ReturnTier := VecInit(Seq.fill(ReturnCycles)(3.U(2.W)))
  }

  io.scanTier := Mux(io.enable, scanReturnTier(ReturnCycles - 1), 3.U(2.W))
  io.tpl2Tier := Mux(io.enable, tpl2ReturnTier(ReturnCycles - 1), 3.U(2.W))
}
