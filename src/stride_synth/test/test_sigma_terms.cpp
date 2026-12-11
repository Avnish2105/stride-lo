// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
// Debug covariance-term decomposition (types/sigma_terms.hpp): the recorded terms rebuild every
// emitted covariance, and turning the recording on changes no output.
#include <gtest/gtest.h>

#include <vector>

#include "stride_synth/runner.hpp"

using namespace stride;
using namespace stride::synth;

namespace {
struct Emitted
{
  FactorOut f;
  bool has_terms{false};
  SigmaTermsRecord rec;
};

class RecordingSink : public Sink
{
public:
  explicit RecordingSink(Pipeline & p) : p_(p) {}
  void onImu(const ImuSample & s, TimeNs a) override {p_.addImu(s, a);}
  void onJoints(const JointSample & s, TimeNs) override {p_.addJoints(s);}
  void onRequest(TimeNs t, TimeNs) override {p_.addNodeRequest(t); take(p_.answerRequests());}
  void onScan(const RawScan & scan, TimeNs arrival, TimeNs) override
  {
    take(p_.process(scan, arrival).factors);
  }
  std::vector<Emitted> out;

private:
  void take(const FactorList & list)
  {
    const SigmaTermsLog & lg = p_.sigmaTermsLog();
    EXPECT_EQ(lg.dropped, 0u);
    int k = 0;
    for (const FactorOut & f : list) {
      Emitted e;
      e.f = f;
      if (k < lg.size) {
        e.has_terms = true;
        e.rec = lg.items[static_cast<std::size_t>(k)];
      }
      ++k;
      out.push_back(e);
    }
    if (p_.sigmaTermsLog().size > 0) {
      EXPECT_EQ(lg.size, list.size);
    }
    p_.clearSigmaTermsLog();
  }
  Pipeline & p_;
};

/// GrandTour-like condition terms, so most term types fire.
Config termsConfig(const Scenario & sc)
{
  Config cfg = syntheticConfig(sc, true);
  cfg.cov.floor_rot_deg = 0.1;
  cfg.cov.rate_rot = 0.1;
  cfg.cov.rate_trans = 1.15;
  cfg.cov.seed_fallback_scale = 4.0;
  cfg.cov.gap_trans_per_s = 0.5;
  cfg.cov.gap_rot_deg_per_s = 5.0;
  cfg.cov.degenerate_leak = 0.05;
  return cfg;
}

std::vector<Emitted> run(const std::string & scenario, bool terms)
{
  const Scenario sc = makeScenario(scenario, 3);
  const Config cfg = termsConfig(sc);
  Simulator sim(sc);
  auto kin = std::make_shared<KinematicModel>(sim.robot().model());
  Pipeline pipeline(cfg, extrinsicsFromConfig(cfg), kin);
  pipeline.setSigmaTerms(terms);
  RecordingSink sink(pipeline);
  sim.run(sink, 20.0);
  return sink.out;
}

void expectTermsRebuildSigma(const std::string & scenario)
{
  const Scenario sc = makeScenario(scenario, 3);
  const Config cfg = termsConfig(sc);
  const std::vector<Emitted> on = run(scenario, true);
  const std::vector<Emitted> off = run(scenario, false);
  ASSERT_GT(on.size(), 50u);
  ASSERT_EQ(on.size(), off.size());
  for (std::size_t i = 0; i < on.size(); ++i) {
    // recording changes nothing
    EXPECT_EQ(on[i].f.t_j, off[i].f.t_j);
    EXPECT_TRUE(on[i].f.covariance == off[i].f.covariance) << "factor " << i;
    EXPECT_TRUE(on[i].f.T_ij.matrix() == off[i].f.T_ij.matrix()) << "factor " << i;
    EXPECT_EQ(on[i].f.flags, off[i].f.flags);
    // the terms rebuild the emitted covariance
    ASSERT_TRUE(on[i].has_terms) << "factor " << i;
    const SigmaTermsRecord & r = on[i].rec;
    EXPECT_FALSE(r.terms.overflow);
    EXPECT_EQ(r.t_i, on[i].f.t_i);
    EXPECT_EQ(r.t_j, on[i].f.t_j);
    const Mat6 S = evaluateSigmaTerms(r.terms, cfg);
    const double err = (S - on[i].f.covariance).norm() / on[i].f.covariance.norm();
    EXPECT_LT(err, 1e-9) << "factor " << i << " flags " << on[i].f.flags;
  }
}
}  // namespace

TEST(SigmaTerms, RebuildEveryCovarianceCrowd)
{
  expectTermsRebuildSigma("crowd");
}

TEST(SigmaTerms, RebuildEveryCovarianceCorridor)
{
  expectTermsRebuildSigma("corridor");   // degenerate directions: DEG, LEAK, POSTDEG terms
}

TEST(SigmaTerms, CoefficientsFollowConfig)
{
  Config cfg;
  cfg.cov.kappa = 7.0;
  cfg.cov.floor_rot_deg = 0.2;
  cfg.cov.seed_fallback_scale = 3.0;
  cfg.cov.fallback_scale = 2.0;
  EXPECT_DOUBLE_EQ(sigmaTermCoefficient(sigma_term::HESS, cfg), 7.0);
  EXPECT_DOUBLE_EQ(sigmaTermCoefficient(sigma_term::FLOOR_R, cfg),
    (0.2 * kDegToRad) * (0.2 * kDegToRad));
  EXPECT_DOUBLE_EQ(sigmaTermCoefficient(sigma_term::DEG, cfg), 1.0);
  EXPECT_DOUBLE_EQ(sigmaTermMultiplier(sigma_term::M_FALLBACK | sigma_term::M_SEED_FALLBACK, cfg), 6.0);
}
