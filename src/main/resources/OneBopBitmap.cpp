// SPDX-License-Identifier: MulanPSL-2.0
#include <array>
#include <cstdint>
#include <unordered_map>
#include <unordered_set>

namespace {
constexpr uint8_t MaxRrpv = 3;
constexpr uint8_t SrripInsertRrpv = MaxRrpv - 1;
constexpr uint16_t BrripThreshold = 512;
constexpr uint16_t MaxPsel = 2 * BrripThreshold - 1;

struct Page {
  uint64_t number = 0;
  uint64_t bits = 0;
  uint64_t current = 0;
};

struct Set {
  static constexpr unsigned Ways = 4;
  std::array<Page, Ways> ways{};
  std::array<uint8_t, Ways> rrpv{};

  unsigned find(uint64_t page) const {
    for (unsigned i = 0; i < ways.size(); ++i)
      if (ways[i].bits && ways[i].number == page) return i;
    return ways.size();
  }

  unsigned victim() {
    unsigned oldest = 0;
    for (unsigned i = 0; i < ways.size(); ++i) {
      if (!ways[i].bits) return i;
      if (rrpv[i] > rrpv[oldest]) oldest = i;
    }
    // Age all ways by the same amount until the oldest reaches MaxRrpv.
    const uint8_t increment = MaxRrpv - rrpv[oldest];
    for (auto &value : rrpv) value += increment;
    return oldest;
  }
};

struct Bitmap {
  // Low three page bits select the bank, the next three the set.
  std::array<Set, 64> sets{};
  uint16_t psel = BrripThreshold - 1;
  uint8_t brripLfsr = 1;
  // Measurement only. A hit here can never affect the finite table or its replacement.
  std::unordered_set<uint64_t> seen;

  uint8_t insertionRrpv(unsigned setIndex) {
    const unsigned bank = setIndex & 7;
    const unsigned setInBank = setIndex >> 3;
    // Each bank has one leader per policy. A leader's write miss votes for its rival.
    if (setInBank == bank) {
      if (psel < MaxPsel) ++psel;
      return SrripInsertRrpv;
    }
    if (setInBank + bank == 7) {
      if (psel > 0) --psel;
    } else if (psel < BrripThreshold) {
      return SrripInsertRrpv;
    }

    // BRRIP inserts at MaxRrpv except for 8 of the LFSR's 255 states.
    brripLfsr = (brripLfsr >> 1) ^ ((brripLfsr & 1) ? 0xb8 : 0);
    return (brripLfsr & 31) == 1 ? SrripInsertRrpv : MaxRrpv;
  }

  bool write(uint64_t line) {
    const uint64_t page = line >> 6;
    const uint64_t bit = uint64_t{1} << (line & 63);
    const unsigned setIndex = page & 63;
    auto &set = sets[setIndex];
    unsigned way = set.find(page);
    bool replaced = false;
    if (way == set.ways.size()) {
      way = set.victim();
      replaced = set.ways[way].bits != 0;
      set.ways[way] = {page, 0, 0};
      set.rrpv[way] = insertionRrpv(setIndex);
    } else if (!(set.ways[way].bits & bit)) {
      // A distinct delayed training line adds history to the resident page.
      set.rrpv[way] = 0;
    }
    set.ways[way].bits |= bit;
    set.ways[way].current |= bit;
    seen.insert(line);
    return replaced;
  }

  // Each group of ten bits follows the query lane order, Teacher first.
  // [9:0] hits, [19:10] old hits, [29:20] lost to replacement, [30] bank conflict.
  uint32_t query(uint32_t valid, const uint64_t *lines) const {
    uint32_t result = 0;
    uint64_t banks[8] = {};
    unsigned used = 0;
    for (unsigned i = 0; i < 10; ++i) {
      if (!(valid & (1u << i))) continue;
      const uint64_t line = lines[i];
      const uint64_t page = line >> 6;
      const unsigned bank = page & 7;
      if ((used & (1u << bank)) && banks[bank] != page) result |= 1u << 30;
      used |= 1u << bank;
      banks[bank] = page;

      const auto &set = sets[page & 63];
      const unsigned way = set.find(page);
      const uint64_t bit = uint64_t{1} << (line & 63);
      if (way != set.ways.size() && (set.ways[way].bits & bit)) {
        result |= 1u << i;
        if (!(set.ways[way].current & bit)) result |= 1u << (10 + i);
      } else if (seen.count(line)) {
        result |= 1u << (20 + i);
      }
    }
    return result;
  }
};
} // namespace

extern "C" uint32_t one_bop_step(uint32_t hart, uint8_t reset, uint8_t phase, uint8_t write,
                                 uint64_t line, uint32_t valid, uint64_t t0, uint64_t t1,
                                 uint64_t s0, uint64_t s1, uint64_t s2, uint64_t s3,
                                 uint64_t s4, uint64_t s5, uint64_t s6, uint64_t s7) {
  static std::unordered_map<uint32_t, Bitmap> tables;
  if (reset) {
    tables.erase(hart);
    return 0;
  }
  if (!phase && !write && !valid) return 0;
  auto &table = tables[hart];
  if (phase) {
    for (auto &set : table.sets)
      for (auto &page : set.ways) page.current = 0;
  }
  if (write) return table.write(line) ? 1u << 31 : 0;
  const uint64_t lines[] = {t0, t1, s0, s1, s2, s3, s4, s5, s6, s7};
  return table.query(valid, lines);
}
