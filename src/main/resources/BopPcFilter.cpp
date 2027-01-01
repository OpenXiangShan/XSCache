// SPDX-License-Identifier: MulanPSL-2.0
#include <cstdint>
#include <list>
#include <unordered_map>

namespace onebop_pc {

constexpr uint64_t observationLoads = 4096;
constexpr int minObservations = 32;
constexpr int unusedPerUseful = 10;
constexpr int hysteresis = 4;
constexpr int decayInterval = 64;

struct Key {
  uint64_t pc;
  uint32_t origin;
  int32_t offset;

  bool operator==(const Key &other) const {
    return pc == other.pc && origin == other.origin && offset == other.offset;
  }
};

struct KeyHash {
  std::size_t operator()(const Key &key) const {
    return (key.pc * 0x9e3779b97f4a7c15ULL) ^ (uint64_t(key.origin) << 32) ^ uint32_t(key.offset);
  }
};

struct Quality {
  enum class State : uint8_t { Observe, Open, Block };

  State state = State::Observe;
  uint8_t useful = 0;
  uint8_t unused = 0;
  uint8_t resolved = 0;

  void updateState() {
    if (state == State::Observe && useful + unused < minObservations) return;
    const int limit = unusedPerUseful * useful;
    if (state == State::Block) {
      if (unused + hysteresis <= limit) state = State::Open;
    } else {
      state = unused >= limit + hysteresis ? State::Block : State::Open;
    }
  }

  void resolve(bool wasUseful) {
    if (wasUseful) ++useful;
    else ++unused;
    updateState();

    // CQF evaluates the last outcome before decay, then rechecks the rounded counts.
    if (++resolved == decayInterval) {
      useful >>= 1;
      unused >>= 1;
      resolved = 0;
      updateState();
    }
  }

  bool blocked() const {
    return state == State::Block;
  }
};

struct Observation {
  uint64_t line;
  uint64_t born;
  Quality *owner;
  bool seenL1;
};

struct Filter {
  uint64_t loads = 0;
  // References to the table's elements survive rehash. Entries live until reset.
  std::unordered_map<Key, Quality, KeyHash> quality;
  std::list<Observation> pending;
  std::unordered_map<uint64_t, std::list<Observation>::iterator> byLine;

  void lookup(uint64_t event, bool creditL1, uint32_t &result) {
    const unsigned kind = event & 3;
    if (!kind) return;
    const uint64_t line = event >> 2;
    if (kind == 1) ++loads;

    auto hit = byLine.find(line);
    if (hit != byLine.end()) {
      auto obs = hit->second;
      if (kind == 3 && !obs->seenL1) {
        result += 1u << 8;
        obs->seenL1 = true;
      }
      if (kind != 3 || creditL1) {
        if (kind == 1) result += 1u << 2;
        if (kind == 2) result += 1u << 5;
        obs->owner->resolve(true);
        pending.erase(obs);
        byLine.erase(hit);
      }
    }

    // A use on the 4096th load still counts. Stores and L1 prefetches do not age the window.
    if (kind != 1) return;
    while (!pending.empty() && loads - pending.front().born >= observationLoads) {
      auto &obs = pending.front();
      obs.owner->resolve(false);
      byLine.erase(obs.line);
      pending.pop_front();
      if ((result >> 13) < 0x7ffffu) result += 1u << 13;
    }
  }

  void predict(Key key, uint64_t line, unsigned lane, uint32_t &result) {
    auto &record = quality[key];
    if (record.blocked()) result |= 1u << lane;
    // Sample before gating. A suppressed candidate can still earn positive feedback.
    auto inserted = byLine.emplace(line, pending.end());
    if (inserted.second) {
      inserted.first->second = pending.insert(pending.end(), {line, loads, &record, false});
    } else {
      result += 1u << 11;
    }
  }
};

} // namespace onebop_pc

extern "C" uint32_t bop_pc_step(uint32_t hart, uint8_t clear, uint8_t creditL1, uint64_t pc,
                                uint32_t origin, uint32_t mask, uint32_t offset0, uint32_t offset1,
                                uint64_t target0, uint64_t target1, uint64_t f0, uint64_t f1,
                                uint64_t f2, uint64_t f3) {
  static std::unordered_map<uint32_t, onebop_pc::Filter> filters;
  if (clear) {
    filters.erase(hart);
    return 0;
  }
  if (!(mask | ((f0 | f1 | f2 | f3) & 3))) return 0;
  auto &filter = filters[hart];
  uint32_t result = 0;
  for (auto event : {f0, f1, f2, f3}) filter.lookup(event, creditL1, result);
  if (origin && pc) {
    if (mask & 1) filter.predict({pc, origin, int32_t(offset0)}, target0, 0, result);
    if (mask & 2) filter.predict({pc, origin, int32_t(offset1)}, target1, 1, result);
  }
  return result;
}
