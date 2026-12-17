// SPDX-License-Identifier: MulanPSL-2.0
#include <array>
#include <cstdint>
#include <unordered_map>
#include <unordered_set>

// One instance per hart. The candidate pool is fixed until the next clear.
// The RTL supplies only committed single-port writes, including its page mask.
extern "C" uint8_t bop_exact_step(uint32_t hart, uint8_t clear, uint8_t query, uint64_t line, uint8_t writes,
                                  uint64_t a, uint64_t b, uint64_t c, uint64_t d,
                                  uint64_t e, uint64_t f, uint64_t g, uint64_t h) {
  if (!clear && !query && !writes) return 0;
  using Tables = std::array<std::unordered_set<uint64_t>, 8>;
  static std::unordered_map<uint32_t, Tables> by_hart;
  auto &tables = by_hart[hart];
  if (clear) {
    for (auto &table : tables) table.clear();
    return 0;
  }

  const uint64_t targets[] = {a, b, c, d, e, f, g, h};
  uint8_t hits = 0;
  for (std::size_t i = 0; i < tables.size(); ++i) {
    if (query && tables[i].count(line)) hits |= 1u << i;
    if (writes & (1u << i)) tables[i].insert(targets[i]);
  }
  return hits;
}
