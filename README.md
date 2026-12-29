# IA-Tracker · Joint

This branch preserves the **P2 + G3-tail + B7 + M3 + joint observation cost** used for the R75 Gazebo comparison. Its parent is the public A0 snapshot at `795580d`. Use the launcher below for this configuration. The legacy catkin workspace still has its original defaults.

## Build and run

Use the project's ROS Noetic / Gazebo Classic environment with its original Linux x86-64 build dependencies, including GCC, OpenCV, Eigen, Python 3, NumPy and PyYAML. The R75 fixture inherits platform-specific binaries and the prebuilt-map setup from A0.

```bash
bash run-r75.sh "$(mktemp -d /tmp/ia-joint.XXXXXXXX)" --build-only
bash run-r75.sh "$(mktemp -d /tmp/ia-joint.XXXXXXXX)" 72002
```

Use a fresh output directory for each command. Supply one or more seeds from 72001 through 72008, or omit seeds to launch all eight. The launcher builds the common R75 inputs, checks the A0 source snapshot, applies the four frozen tracking files in the new output directory, checks the entire resulting source tree, and builds the Joint node. It leaves the checkout unchanged.

Look under `runs/Joint/B7/G3-tail/H/future_first/`. Verify `R73 sight=Joint G3-tail=1 B7=1 M3=1` in tracking.log. R73 is a historical log prefix. The test uses visibility-gated simulated target observations and target heading. It does not execute the hardware perception network.

## Code and scope

- [Tracker entry](research/full_sim/joint-v1/current/src/tracking.cpp) selects `setup69(2)`. The [geometry](research/full_sim/joint-v1/current/src/joint.inc) projects time-aligned forecast revisions and integrates the upper envelope of field-of-view and local occlusion residuals. The controller retains six speed/steering pairs and one L-BFGS solve.
- [Control objective](research/full_sim/joint-v1/current/include/tracking/paper.hpp) and [MPC](research/full_sim/joint-v1/current/src/tracking/mpc.cpp) are the frozen sources. [Source checksums](research/full_sim/joint-v1/current.sha256) include unchanged files staged from the A0 fixture. [Binary hashes](research/full_sim/joint-v1/binaries.sha256) identify the archived build. Absolute source paths embedded in diagnostics and toolchain changes can affect binary hashes.
- [Native source snapshot](research/full_sim/joint-v1/native) includes the original P2 matrix predictor and offline evaluation code for reference. The native harness requires separate compiled simulation libraries, frontend objects and map inputs from the local archive. Use the Gazebo launcher for execution from this branch.
- The full historical run logs and internal research documents are excluded. R75 reports inherited from the parent describe earlier baselines.
