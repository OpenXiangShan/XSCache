// Copyright (c) 2026 Beijing Institute of Open Source Chip (BOSC)
// XiangShan is licensed under Mulan PSL v2.

package xscache.coupledL2.prefetch

// Preserve existing BOP interfaces while sharing the predictor with HN consumers.
class BopCBusySample(endpoints: Int) extends utility.CBusySample(endpoints)
class BopCongestionPredictor(endpoints: Int) extends utility.CBusyPredictor(endpoints)
