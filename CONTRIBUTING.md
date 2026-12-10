# Contributing to stride-lo

Thanks for helping. This page covers the rules every change must keep, how to build and test,
and what a pull request needs. For how the code is organised, start with
[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md). For the dev container and tools, see
[docs/development.md](docs/development.md).

## Hard rules

These come from the specification ([docs/DESIGN.md](docs/DESIGN.md)). A change that breaks one
of them will not be merged, however much it improves accuracy.

1. **No IMU information in the factor.** The gyro only deskews scans, seeds registration and
   rejects bad matches. It may never pull a factor's value. There is no IMU term in the
   registration cost, and the map is built only from LiDAR-odometry poses.
2. **Never confidently wrong.** Every failed check means no factor, or Σ inflated in the
   directions in doubt. A missing factor is fine. A tight wrong factor is not.
3. **Covariance order is `[rx ry rz tx ty tz]`, right (body-frame) perturbation, base frame.**
   Sophus uses `[trans, rot]`, so touch it only through `stride_core/types/se3.hpp`.
4. **`stride_core` is ROS-free C++17.** It depends on exactly Eigen, Sophus, small_gicp and OpenMP:
   no PCL, no GTSAM, no CUDA. GTSAM lives only in `stride_gtsam` and the examples.
5. **Zero heap allocations per scan after warm-up.** Size buffers from `limits.*` at
   construction. The allocation-counter test must stay at 0.
6. **Deterministic.** Decisions use message time only; the wall clock is used only for timing
   statistics. OpenMP runs a fixed team of 2 with static schedules and ordered reductions,
   and voxels are iterated in order. The same bag gives bit-identical output (the `lo_replay`
   hash).
7. **No exceptions in the hot path**: use status codes. Own packages build with `-Wall -Werror`
   and pass clang-tidy (`scripts/tidy.sh`).
8. **Portable to Jetson:** no `-march=native`, no x86-only dependencies, and a GPU is never
   required.
9. **Vendored code is not edited in place.** `src/third_party/small_gicp` stays pristine; changes
   go in `patches/small_gicp/*.patch`, which `scripts/build.sh` applies.

## Build and test

```bash
scripts/build.sh --packages-select stride_core          # only what changed (--packages-above: + dependents)
scripts/test.sh --quick --packages-select stride_core   # seconds
scripts/test.sh --quick                                 # unit, allocation and determinism tests
scripts/test.sh                                         # everything, incl. the fault suite: before a PR
```

Run these inside the dev container, or from the host prefixed with `scripts/dc run --rm dev`.

## Pull requests

- **One topic per PR**, with a description of what changed and why.
- **Accuracy and covariance changes need numbers.** Report RPE/ATE, NEES, false accepts,
  availability and timing, before and after, on the same bags, plus the fault suite result.
  No numbers, no claimed improvement.
- **New behaviour goes behind a parameter.** Add it with a default, a range and units in
  `stride_core/config/schema.hpp`, then run `scripts/gen_parameters_doc.sh`. When it is off, output must stay bit-identical.
- **Record new design choices** in [docs/DECISIONS.md](docs/DECISIONS.md) as a new row, and cite
  its id in the code.
- **`scripts/test.sh` passes in full.** The pull-request CI runs the quick tests; the full suite,
  sanitizers and arm64 run nightly, so run the full suite locally before you open the PR.

## Reporting a bug

Include:
- the STRIDE commit;
- the robot config YAML;
- the `/diagnostics` output around the problem;
- if you can share it, a short bag: the LiDAR, the IMU, `/tf_static` and ground truth if you
  have it.

`lo_replay` reproduces a bag bit-identically, so a bag plus a config is usually enough to find
the cause.
