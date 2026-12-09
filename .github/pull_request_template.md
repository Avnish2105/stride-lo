## What and why

<!-- One topic per PR. What changes, and why. -->

## Checklist

- [ ] `scripts/test.sh` passes in full.
- [ ] The hard rules in CONTRIBUTING.md still hold: no IMU information in the factor, never
      confidently wrong, zero allocations per scan, deterministic.
- [ ] New behaviour sits behind a parameter, and with it off the `lo_replay` output hash is unchanged.
- [ ] For accuracy or covariance changes: before/after RPE/ATE, NEES, false accepts,
      availability and timing on the same bags, plus the fault suite result (paste below).
- [ ] New design choices are recorded in `docs/DECISIONS.md`.

## Numbers

<!-- Required for accuracy, covariance or timing changes. -->
