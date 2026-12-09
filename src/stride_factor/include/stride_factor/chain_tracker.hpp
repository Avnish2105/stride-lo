// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
//
// ChainTracker: which LoFactors a graph backend may add. Header-only, no dependencies.
//
// Factors only connect frames of one chain. chain_id changes when STRIDE restarts its map (after
// LOST); no factor will ever connect two chains, so the backend bridges the break with its own
// sensors (IMU, legs, wheels) or a weak prior. observe() classifies each incoming factor:
//  FIRST         first factor seen
//  CONTINUE      same chain, starts where the previous factor ended
//  GAP           same chain, starts later (a factor message was lost; still valid)
//  NEW_CHAIN     a newer chain: no factor will ever connect it to the previous chain
//  STALE         an older chain: drop
//  OUT_OF_ORDER  same chain, ends at or before the last one: drop (duplicate or reordered)
#pragma once

#include <cstdint>

namespace stride_factor {

class ChainTracker
{
public:
  enum class Decision { FIRST, CONTINUE, GAP, NEW_CHAIN, STALE, OUT_OF_ORDER };

  Decision observe(std::uint64_t chain_id, std::int64_t t_i_ns, std::int64_t t_j_ns)
  {
    if (!have_) {
      have_ = true;
      chain_ = chain_id;
      last_j_ = t_j_ns;
      return Decision::FIRST;
    }
    if (chain_id < chain_) {return Decision::STALE;}
    if (chain_id > chain_) {
      chain_ = chain_id;
      last_j_ = t_j_ns;
      ++breaks_;
      return Decision::NEW_CHAIN;
    }
    if (t_j_ns <= last_j_) {return Decision::OUT_OF_ORDER;}
    const Decision d = t_i_ns == last_j_ ? Decision::CONTINUE : Decision::GAP;
    last_j_ = t_j_ns;
    return d;
  }

  /// stride_msgs/LoFactor, or any type with its field names.
  template<class Msg>
  Decision observe(const Msg & m)
  {
    return observe(m.chain_id, ns(m.stamp_i), ns(m.stamp_j));
  }

  static bool usable(Decision d) {return d != Decision::STALE && d != Decision::OUT_OF_ORDER;}
  std::uint64_t chain() const {return chain_;}
  std::uint64_t breaks() const {return breaks_;}

private:
  template<class Stamp>
  static std::int64_t ns(const Stamp & s)
  {
    return static_cast<std::int64_t>(s.sec) * 1000000000LL + static_cast<std::int64_t>(s.nanosec);
  }

  bool have_{false};
  std::uint64_t chain_{0};
  std::int64_t last_j_{0};
  std::uint64_t breaks_{0};
};

inline const char * toString(ChainTracker::Decision d)
{
  switch (d) {
    case ChainTracker::Decision::FIRST: return "first";
    case ChainTracker::Decision::CONTINUE: return "continue";
    case ChainTracker::Decision::GAP: return "gap";
    case ChainTracker::Decision::NEW_CHAIN: return "new_chain";
    case ChainTracker::Decision::STALE: return "stale";
    case ChainTracker::Decision::OUT_OF_ORDER: return "out_of_order";
  }
  return "?";
}

}  // namespace stride_factor
