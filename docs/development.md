# Development

Building, testing, the dev container and the tools around STRIDE. For using STRIDE in your own
stack see [INTEGRATION.md](INTEGRATION.md); for how the code is organised, [ARCHITECTURE.md](ARCHITECTURE.md).

## Build and test

The host needs only Docker. Everything runs in the `stride-lo:dev` image (Jazzy, GTSAM 4.3.0,
Livox SDK2 + driver, Sophus, Gazebo Harmonic) through `scripts/dc`. The repo is mounted at its
own path; bags are mounted read-only at `/data/bags` (`STRIDE_BAGS_DIR`).

```bash
scripts/dc build dev
scripts/dc run --rm dev scripts/build.sh                      # Release, -Wall -Werror
scripts/dc run --rm dev scripts/test.sh                       # all tests (unit, fault suite, determinism, allocations)
scripts/dc run --rm dev scripts/test.sh --quick               # skip the slow fault suite
scripts/dc run --rm dev scripts/build.sh --packages-select stride_core   # any colcon selection
scripts/dc run --rm dev scripts/build.sh --sanitizer=address  # also undefined | thread
```

Inside the dev container drop the `scripts/dc run --rm dev` prefix. colcon options shared by
the scripts and a bare `colcon build` (Ninja, ccache, symlink install, quiet output) are in
`colcon_defaults.yaml`; `VERBOSE=1` shows full build/test output.

## The dev container and its buttons

Open the repo in the dev container (VS Code: **Reopen in Container**). The status bar then has
five buttons (from `.vscode/tasks.json`, also under *Terminal → Run Task*):

| Button | What it does |
|---|---|
| ▶ Launch | starts the shared screen, opens it in your browser and opens the launcher window there (builds the workspace first if needed) |
| 🔨 Build | `scripts/build.sh` |
| ✓ Test | `scripts/test.sh` |
| 🖥 Screen | opens the shared screen in the browser |
| ■ Stop | stops the running launch (Gazebo, RViz, STRIDE); `scripts/stop_all.sh --screen` also closes the screen |

**The shared screen.** Gazebo, RViz and the launcher window run on a virtual display in the
container (`scripts/screen`: Xvfb `:99` → x11vnc → noVNC). You watch and use it in a browser tab at
http://localhost:6080 (VS Code forwards the port). `scripts/screen shot [all|rviz|gazebo|launcher]`
saves a screenshot. Nothing draws on your real desktop, and no GPU is
needed (Mesa llvmpipe).

The launcher window has every option:

- **Simulation**: scenario (`crowd room warehouse corridor open_field stairs turn180`), seed,
  rate, Gazebo world, Gazebo window, RViz, STRIDE + GTSAM graph demo, record a bag (into `data/`).
  No recorded data is needed: `stride_sim` generates the Mid-360 scans, the IMU and ground truth live.
- **Replay a bag**: pick a bag directory. Robot, ground-truth topic and IMU topic are filled in from
  its `metadata.yaml`. STRIDE runs live on it, and the bag's own recorded STRIDE outputs are not
  replayed.

**Launch** starts everything. **Stop** (in the window or the status bar) stops `ros2 launch`
and the recorder first (SIGINT), so nodes shut down in order and a recorded bag is finalised,
then anything left in the process group (SIGKILL only if it hangs), so nothing keeps running.

What RViz shows (fixed frame `world`, camera follows the robot):

| Layer | Meaning |
|---|---|
| green path | ground truth |
| orange path | STRIDE LiDAR odometry (debug output, aligned to ground truth at the first pose) |
| blue path | GTSAM graph built from STRIDE's factors (`lo_graph_demo`) |
| coloured cloud | STRIDE's local map, coloured by height |
| white points | the current deskewed scan |
| robot model | the rig at STRIDE's pose (legs from `/joint_states`) |
| text above the robot | STRIDE state, factor health, active flags, distance to ground truth |

Gazebo shows the same scene: grey/brown static geometry, blue cylinders = people, orange box
= the rig, camera following it. Gazebo is display only. The rig's clock drives everything, and
Gazebo follows it (DECISIONS I37), so a slow Gazebo window can't disturb STRIDE.

Without the launcher, the same thing by hand (in the container):

```bash
scripts/screen start && export DISPLAY=:99
ros2 launch stride_sim sim.launch.py scenario:=crowd                    # Gazebo + RViz + STRIDE
ros2 launch stride_sim sim.launch.py scenario:=crowd gazebo:=false      # RViz only
```

## Scripts and tools

| Command | What it does |
|---|---|
| `scripts/dc` | `docker compose` wrapper (host side): mounts the repo at its own path, bags from `STRIDE_BAGS_DIR` at `/data/bags` (read-only), runs as your uid. `dc build dev`, `dc run --rm dev <cmd>`. |
| `scripts/build.sh` | colcon Release build (Ninja + ccache, `colcon_defaults.yaml`) with `-Wall -Werror`; `--sanitizer=address\|undefined\|thread` builds into `build_<san>/`; extra args go to colcon. Applies the small_gicp patches first. |
| `scripts/test.sh` | `colcon test` (ctest `-j TEST_JOBS`, default 4) + results for the Release or a sanitizer build; `--quick` skips tests labelled `slow`. |
| `scripts/check_consumer.sh [BAG]` | builds `examples/minimal_backend` in a fresh workspace against `install/` (proves the package exports); with a bag, runs it live against `stride_lo` and checks the factors. |
| `scripts/check_determinism.sh [DIR]` | end-to-end determinism: a synthetic bag through `lo_replay` twice must give the same output hash and 0 false accepts. |
| `scripts/gen_parameters_doc.sh` | regenerates the stride_core tables of `docs/parameters.md` from `schema.hpp` (the test `params_doc_up_to_date` fails when they drift). |
| `scripts/tidy.sh` | clang-tidy over STRIDE's own C++ (needs `compile_commands.json` from a build). |
| `scripts/patch_small_gicp.sh` | copies the pristine `src/third_party/small_gicp` to `.stride_patched/` and applies `patches/small_gicp/*.patch` (called by `build.sh`). |
| `scripts/vendor_small_gicp.sh [tag]` | re-vendors upstream small_gicp (default `v1.0.1`). |
| `scripts/launcher` | ▶ Launch button: shared screen + the launcher window on it (builds first if needed). |
| `scripts/screen` | the shared screen: `start`, `stop`, `status`, `url`, `shot [all\|rviz\|gazebo\|launcher]`. |
| `scripts/stop_all.sh` | ■ Stop button: stops the running launch; `--screen` also closes the screen. |
| `stride_launcher.py` | the launcher window itself. |
| `lo_viz.py` (stride_sim) | RViz helper: aligns LO/graph to ground truth, paths, robot TF, status text. Viz only. |
| `lo_replay` | runs the pipeline over a bag offline, deterministic, writes an output bag + `summary.json`. |
| `stride_synth_bag <scenario> <out>` | writes a synthetic scenario as an MCAP bag with the real drivers' topics. |
| `stride_synth_run suite` | the 13 synthetic scenarios incl. 11 fault cases, no ROS graph needed. |
| `evaluate.py OUT` | RPE, NEES, false accepts, availability against ground truth (`--plot`, `--json`). |
| `bag_suite.py OUT BAG...` | replay + evaluate a set of bags into one `SUITE.md` table. |
| `fault_inject.py IN OUT --fault ...` | IMU dropout, clock jump, PTP drift, point dropout, blocked lens, leg points, vibration. |
| `run_fault_suite.sh [BAG]` | synthetic fault suite, plus every injectable fault on a bag; fails on any false accept. |
| `soak.py --hours H` | long synthetic run; fails if memory grows more than 5 %. |
| `time_offset.py OUT BAG` | estimates `imu.time_offset` without ground truth. |
| `live_check.sh BAG [OUT] [S]` | live end to end: bag play → node + graph demo → record → evaluate. |
| `to_tum.py OUT TOPIC FILE.tum` | a trajectory from a bag as TUM, in the base frame (`--body-frame` uses `/tf_static`). |
| `benchmark.py BENCH_DIR` | scores every `<mission>/<method>.tum` against `gt.tum`: ATE, RPE, coverage, timing → `BENCH.md`. |
| `trajmath.py` | the alignment and error math shared by `evaluate.py` and `benchmark.py` (unit-tested). |
| `grandtour_convert.py RAW OUT` | converts a GrandTour mission into one ROS 2 bag with STRIDE's topics. |
| `rtk_slam_eval.py BENCH_DIR` | scores trajectories at the RTK-SLAM dataset's surveyed checkpoints. |

`stride_tools` entries run as `ros2 run stride_tools <name>`; `stride_synth_run` is on `PATH` after `source install/setup.bash`.

## Continuous integration

| Workflow | When | What |
|---|---|---|
| `ci.yml` | every pull request and push | Release build with `-Wall -Werror`, `test.sh --quick`, `check_determinism.sh`, `check_consumer.sh`; clang-tidy in a parallel job. Target: under 15 min with warm caches. |
| `nightly.yml` | nightly, on demand | the full `test.sh` (slow fault suite included) on x86 and on an arm64 runner (the Jetson Orin architecture); a Humble build plus quick tests (experimental, allowed to fail). |
| `sanitizers.yml` | nightly, on demand, `[sanitizers]` in a feature-branch commit message | ASan, UBSan and TSan builds, each running every test. |
| `soak.yml` | weekly, on demand, `[soak]` in a feature-branch commit message | 8 h of synthetic data; memory must stay flat, 0 false accepts. |
| `docs.yml` | push to main touching `docs/` | builds and publishes the documentation site. |

All jobs build in the `ci` image (`docker/Dockerfile`), cached in GitHub Actions together with
ccache, so only the first run of a new image compiles GTSAM.

## Documentation site

The site is built from `docs/` by mkdocs-material (`mkdocs.yml`) and published to GitHub Pages
by `.github/workflows/docs.yml` on every push to main that touches the docs. To preview locally:

```bash
pip install mkdocs-material
mkdocs serve                      # http://127.0.0.1:8000
```

Links from `docs/` into the source tree (`../src/...`) are rewritten to GitHub URLs by
`scripts/mkdocs_hooks.py`. The README animation `docs/media/demo.gif` is rebuilt with
`scripts/demo_gif.sh`.

## Data

Bags are optional and not in git: the synthetic simulator (`stride_synth`, `stride_sim`) needs none.
`scripts/bags_link.sh` (run by `scripts/dc` and by the devcontainer's `initializeCommand`) makes
`data/bags` a link to `STRIDE_BAGS_DIR`, keeps an existing link, or creates an empty directory
(you can also copy bags into `data/bags`); it is mounted read-only at `/data/bags`, so the
container starts on a fresh clone either way. `data/` is gitignored local scratch: replay
outputs, `SUITE.md`/`*.eval.json` results of suite runs, sweep and kappa runs, and build/test
logs. Nothing in the repo needs it.

## Personal setup

Personal additions stay out of git: `docker/compose.local.yml` (merged by `scripts/dc` when it
exists; an executable `docker/compose.local.sh` next to it runs first) and `.devcontainer/local/devcontainer.json`
(VS Code offers it as a second configuration). Both paths are gitignored.
