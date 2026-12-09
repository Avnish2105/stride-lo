// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
// stride_synth_run <scenario> [--seed N] [--overlap] [--verbose] [--tmax S] [--set name=value ...]
//              [--range-noise M]   (override the scenario's 1-sigma range noise [m])
//              [--soak-hours H]   (one pipeline, the closed-loop scenario repeated for H hours)
// Runs one synthetic scenario through stride::Pipeline and prints the metrics. Scenarios:
// room warehouse corridor open_field stairs crowd turn180 imu_dropout clock_jump ptp_loss
// point_dropout lens_blocked leg_in_fov ; "suite" runs the 11 fault-injection scenarios.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "stride_core/config/config.hpp"
#include "stride_synth/param_override.hpp"
#include "stride_synth/runner.hpp"

int main(int argc, char ** argv)
{
  if (argc < 2) {
    std::fprintf(stderr, "usage: stride_synth_run <scenario|suite> [--seed N] [--overlap] [--verbose] "
      "[--tmax S] [--set name=value]... [--soak-hours H]\n");
    return 2;
  }
  std::string name = argv[1];
  std::uint64_t seed = 1;
  stride::synth::RunOptions opt;
  std::vector<std::string> overrides;
  double soak_hours = 0.0;
  double range_noise = -1.0;
  for (int i = 2; i < argc; ++i) {
    if (!std::strcmp(argv[i], "--seed") && i + 1 < argc) {seed = std::strtoull(argv[++i], nullptr, 10);}
    else if (!std::strcmp(argv[i], "--overlap")) {opt.use_requests = false;}
    else if (!std::strcmp(argv[i], "--verbose")) {opt.verbose = true;}
    else if (!std::strcmp(argv[i], "--tmax") && i + 1 < argc) {opt.t_max = std::atof(argv[++i]);}
    else if (!std::strcmp(argv[i], "--set") && i + 1 < argc) {overrides.push_back(argv[++i]);}
    else if (!std::strcmp(argv[i], "--range-noise") && i + 1 < argc) {range_noise = std::atof(argv[++i]);}
    else if (!std::strcmp(argv[i], "--soak-hours") && i + 1 < argc) {soak_hours = std::atof(argv[++i]);}
    else {std::fprintf(stderr, "unknown argument %s\n", argv[i]); return 2;}
  }
  std::vector<std::string> names = {name};
  if (name == "suite") {names = stride::synth::faultSuiteNames();}
  int total_false = 0;
  for (const auto & n : names) {
    stride::synth::Scenario sc = stride::synth::makeScenario(n, seed);
    if (range_noise >= 0.0) {sc.range_noise = range_noise;}
    stride::Config cfg = stride::synth::syntheticConfig(sc, opt.use_requests);
    for (const auto & kv : overrides) {
      if (!stride::synth::applyOverride(cfg, kv)) {
        std::fprintf(stderr, "bad override %s\n", kv.c_str());
        return 2;
      }
    }
    const auto errors = stride::validate(cfg);
    if (!errors.empty()) {
      for (const auto & e : errors) {std::fprintf(stderr, "config: %s\n", e.c_str());}
      return 2;
    }
    if (soak_hours > 0.0) {
      int last_print = 0;
      const stride::synth::SoakReport rep = stride::synth::runSoak(sc, cfg, soak_hours,
          [&last_print](const stride::synth::SoakReport & r) {
            if (static_cast<int>(r.hours * 4.0) > last_print) {   // every 15 min of data
              last_print = static_cast<int>(r.hours * 4.0);
              std::printf("soak: %5.2f h  RSS %7.1f MB  scans %d  factors %d  false accepts %d\n",
                r.hours, r.rss_mb.back(), r.metrics.scans, r.metrics.factors, r.metrics.false_accepts);
              std::fflush(stdout);
            }
          });
      const bool flat = rep.rss_spread_pct <= 5.0;
      const auto & m = rep.metrics;
      std::printf("soak %s: %.2f h of data (%d repetitions)  RSS first %.1f MB last %.1f MB, spread "
        "%.2f %% over the second half -> %s\n", n.c_str(), rep.hours, rep.repetitions,
        rep.rss_mb.front(), rep.rss_mb.back(), rep.rss_spread_pct, flat ? "FLAT" : "NOT FLAT");
      std::printf("soak %s: scans %d accepted %d degraded %d rejected %d factors %d false accepts %d "
        "mean NEES %.2f chain breaks %llu losts %llu  t_med %.1f ms p99 %.1f ms max %.1f ms\n",
        n.c_str(), m.scans, m.accepted, m.degraded, m.rejected, m.factors, m.false_accepts,
        m.mean_nees, static_cast<unsigned long long>(m.chain_breaks),
        static_cast<unsigned long long>(rep.diagnostics.losts), m.timing_median_ms, m.timing_p99_ms,
        m.timing_max_ms);
      return (flat && m.false_accepts == 0) ? 0 : 1;
    }
    const stride::synth::RunOutput out = stride::synth::runScenario(sc, cfg, opt);
    std::printf("%-14s %s\n", n.c_str(), out.metrics.summary().c_str());
    if (sc.expect_degenerate) {
      // the fault suite's recall check: >= 90 % of the factors of a degenerate scene must say so
      int degenerate = 0;
      for (const auto & f : out.factors) {degenerate += (f.f.num_degenerate > 0) ? 1 : 0;}
      const int nf = out.metrics.factors;
      std::printf("               degenerate recall: %d/%d = %.3f (fault suite needs > 0.9)\n", degenerate, nf,
        nf > 0 ? static_cast<double>(degenerate) / nf : 0.0);
    }
    const auto & d = out.diagnostics;
    std::printf("               reasons:");
    for (std::size_t r = 1; r < d.reject_reasons.size(); ++r) {
      if (d.reject_reasons[r]) {
        std::printf(" %s=%llu", stride::toString(static_cast<stride::RejectReason>(r)),
          static_cast<unsigned long long>(d.reject_reasons[r]));
      }
    }
    std::printf(" | losts=%llu recov=%llu fallbacks=%llu blocked=%llu joints_missing=%llu\n",
      static_cast<unsigned long long>(d.losts), static_cast<unsigned long long>(d.recoveries),
      static_cast<unsigned long long>(d.deskew_fallbacks),
      static_cast<unsigned long long>(d.blocked_scans),
      static_cast<unsigned long long>(d.joints_missing_scans));
    if (cfg.long_map.enable) {
      std::printf("               long map: flushes=%llu resets=%llu inserted=%llu voxels=%zu promoted=%zu |",
        static_cast<unsigned long long>(d.long_flushes), static_cast<unsigned long long>(d.long_resets),
        static_cast<unsigned long long>(d.long_inserted), d.long_voxels, d.long_promoted);
      for (std::size_t k = 0; k < d.long_status.size(); ++k) {
        if (d.long_status[k]) {
          std::printf(" %s=%llu", stride::toString(static_cast<stride::LongStatus>(k)),
            static_cast<unsigned long long>(d.long_status[k]));
        }
      }
      std::printf("\n");
    }
    total_false += out.metrics.false_accepts;
  }
  return total_false == 0 ? 0 : 1;
}
