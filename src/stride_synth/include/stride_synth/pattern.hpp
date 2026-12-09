// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
// Synthetic LiDAR scan patterns.
//   MID360: Mid-360-like non-repetitive pattern (an approximation, not Livox's proprietary one):
//     fixed 200 kHz emission, 4 interleaved lines, 360 deg azimuth, -7..+52 deg elevation,
//     mutually incommensurate frequencies so every frame lands somewhere new.
//   SPINNING: a rotating multi-beam LiDAR (Ouster OS1-32 / Hesai XT32 class): `lines` beams
//     evenly spaced in elevation fire in turn while the head turns at f_rot; every scan repeats
//     the same rays (the opposite of MID360's coverage-over-time).
#pragma once

#include <cmath>

#include "stride_core/types/se3.hpp"

namespace stride::synth {

struct ScanPattern
{
  enum class Kind { MID360, SPINNING };

  Kind kind = Kind::MID360;
  double rate = 200000.0;        ///< points per second
  int points_per_scan = 20000;
  int lines = 4;                 ///< point i is emitted on line i % lines
  double el_min_deg = -7.0;
  double el_max_deg = 52.0;
  // MID360
  double f_az = 137.508;         ///< rotor azimuth frequency [Hz]
  double f_el = 4.7214;          ///< elevation triangle frequency [Hz]
  double f_wobble = 31.83;
  double wobble = 0.0618;
  // SPINNING
  double f_rot = 10.0;           ///< head rotation [Hz] (one scan per turn)

  /// 32 beams over +-22.5 deg, 1024 columns per turn at 10 Hz.
  static ScanPattern spinning32()
  {
    ScanPattern p;
    p.kind = Kind::SPINNING;
    p.lines = 32;
    p.f_rot = 10.0;
    p.points_per_scan = 32 * 1024;
    p.rate = p.points_per_scan * p.f_rot;
    p.el_min_deg = -22.5;
    p.el_max_deg = 22.5;
    return p;
  }

  /// Unit direction (sensor frame) of a point emitted at absolute time t [s] on `line`.
  Vec3 direction(double t, int line) const
  {
    if (kind == Kind::SPINNING) {
      const double az = 2.0 * M_PI * frac(f_rot * t) - M_PI;
      const double el = (el_min_deg + (el_max_deg - el_min_deg) * line / (lines - 1)) * kDegToRad;
      return Vec3(std::cos(el) * std::cos(az), std::cos(el) * std::sin(az), std::sin(el));
    }
    const double lq = 0.25 * static_cast<double>(line);
    const double az = 2.0 * M_PI * frac(f_az * t + lq) - M_PI;
    const double u = f_el * t + lq + wobble * std::sin(2.0 * M_PI * f_wobble * t);
    const double s = 1.0 - std::abs(2.0 * frac(u) - 1.0);
    const double smin = std::sin(el_min_deg * kDegToRad);
    const double smax = std::sin(el_max_deg * kDegToRad);
    const double el = std::asin(smin + s * (smax - smin));   // uniform per solid angle
    return Vec3(std::cos(el) * std::cos(az), std::cos(el) * std::sin(az), std::sin(el));
  }

  static double frac(double x) {return x - std::floor(x);}
};

}  // namespace stride::synth
