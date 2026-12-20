// SPDX-License-Identifier: MulanPSL-2.0
#include <array>
#include <cstdint>
#include <unordered_map>
#include <unordered_set>

namespace {
struct Page {
  uint64_t number = 0;
  uint64_t bits = 0;
  uint64_t current = 0;
};

struct Set {
  std::array<Page, 4> ways{};
  unsigned root = 0;
  unsigned next[2] = {};
  unsigned replacementCount = 0;

  unsigned find(uint64_t page) const {
    for (unsigned i = 0; i < ways.size(); ++i)
      if (ways[i].bits && ways[i].number == page) return i;
    return ways.size();
  }

  unsigned victim() const {
    for (unsigned i = 0; i < ways.size(); ++i)
      if (!ways[i].bits) return i;
    return 2 * root + next[root];
  }

  void touch(unsigned way, bool replaced = false) {
    const unsigned half = way >> 1;
    next[half] = (way & 1) ^ 1;
    // Keep new pages in the victim half. Rotate on every 16th replacement
    // so a scan without hits still uses both halves of the set.
    if (replaced) {
      replacementCount = (replacementCount + 1) % 16;
      if (replacementCount != 0) return;
    }
    root = half ^ 1;
  }
};

struct Bitmap {
  // Low three page bits select the bank, the next three the set.
  std::array<Set, 64> sets{};
  // Measurement only. A hit here can never affect the finite table or its replacement.
  std::unordered_set<uint64_t> seen;

  bool write(uint64_t line) {
    const uint64_t page = line >> 6;
    auto &set = sets[page & 63];
    unsigned way = set.find(page);
    bool replaced = false;
    if (way == set.ways.size()) {
      way = set.victim();
      replaced = set.ways[way].bits != 0;
      set.ways[way] = {page, 0, 0};
    }
    const uint64_t bit = uint64_t{1} << (line & 63);
    set.ways[way].bits |= bit;
    set.ways[way].current |= bit;
    set.touch(way, replaced);
    seen.insert(line);
    return replaced;
  }

  // Each group of ten bits follows the query lane order, Teacher first.
  // [9:0] hits, [19:10] old hits, [29:20] lost to replacement, [30] bank conflict.
  uint32_t query(uint32_t valid, const uint64_t *lines) {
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

      auto &set = sets[page & 63];
      const unsigned way = set.find(page);
      const uint64_t bit = uint64_t{1} << (line & 63);
      if (way != set.ways.size() && (set.ways[way].bits & bit)) {
        result |= 1u << i;
        if (!(set.ways[way].current & bit)) result |= 1u << (10 + i);
        set.touch(way);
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
