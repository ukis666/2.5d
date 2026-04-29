# Gazebo Experiment Suite

`scripts/run_gazebo_experiment_suite.py` runs the live Gazebo validation matrix
from one command. It preserves the existing `full_sim.launch.py` flow and writes
one run directory per `world x detector x slam_mode` configuration.

This is simulation validation tooling. Oracle detector output remains
simulation/debug only, and `/sim/ground_truth/*` is launched only through the
evaluation workflow. Ground truth is not fed to SLAM, fusion, memory, or the
semantic renderer.

The suite is for repeatable controlled-world runs, not for final real-world
claims. `oracle` rows are oracle-assisted, `color` rows are controlled
simulation image-detector rows, and `yolo` or `yolo_surface` rows must state the
ONNX model provenance. A model trained only from exported Gazebo labels is
synthetic-trained.

## Build First

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

## Example

```bash
cd /home/uki/codex_ws/2_5d
python3 scripts/run_gazebo_experiment_suite.py \
  --worlds height_test \
  --detectors oracle,color \
  --slam-modes pre_slam \
  --duration-sec 30 \
  --rviz false \
  --evaluate true \
  --record-bag false
```

RViz is disabled by default, so the suite can run headless when Gazebo itself is
available.

## Arguments

- `--worlds`: comma-separated list from `height_test,furniture_room,dynamic_room,stress_sync`.
- `--detectors`: comma-separated list from `oracle,color,yolo,yolo_surface`.
- `--slam-modes`: comma-separated list from `pre_slam,lidar_imu`.
- `--duration-sec`: wall-clock hold time for each launched configuration after startup.
- `--rviz`: `true|false`, default `false`.
- `--record-bag`: `true|false`, default `false`.
- `--evaluate`: `true|false`, default `true`.
- `--output-root`: output directory, default `results/gazebo_suite/<timestamp>`.

The runner also exposes `--bag-storage`, `--startup-delay-sec`, and
`--process-check-delay-sec` for local environment tuning.

## Supported World Scope

| World | Suite status | What the run validates |
| --- | --- | --- |
| `height_test` | Supported | Height-band fusion, memory, renderer, and controlled evaluation GT. |
| `furniture_room` | Supported | Multi-class static semantic memory behavior. |
| `dynamic_room` | Supported | Dynamic-label handling and decay policies. |
| `stress_sync` | Supported | Detection/scan synchronization and deskew diagnostics. |
| `empty_room` | Use direct launch/smoke script | Basic launch, bridges, frames, and no-object checks. |
| `corridor_loop` | Not committed | Planned world only; do not report suite results. |

Use the README first-run commands or `scripts/smoke_gazebo_semantic_pipeline.sh`
for `empty_room`. Add `corridor_loop` to this table only after the world,
launch support, and evaluation descriptor exist.

## Outputs

The output root contains:

```text
summary.csv
suite_metadata.json
001_height_test__oracle__pre_slam/
  metadata.json
  metrics.csv
  logs/
    runner.log
    full_sim.log
    eval.log
    bag_record.log
  bag/
```

`summary.csv` is written incrementally and includes status, metrics path, bag
path, detector mode, SLAM mode, world, commit hash, runtime, failure reason,
return codes, and selected latest metrics when the evaluation CSV contains
metric rows.

Per-run `metadata.json` records launch commands, git commit, dirty flag, ground
truth descriptor used for evaluation, YOLO model status, and log paths.

## YOLO Handling

The runtime YOLO modes use
`ros2_ws/src/monolidar_25d_bringup/config/yolo_detector.yaml`. The configured
ONNX model is an ignored artifact, normally
`models/yolo/monolidar_yolo_sim.onnx`.

If the model file is missing, `yolo` and `yolo_surface` configurations are
marked `skipped` in `summary.csv` with an explicit reason. The suite does not
launch those runs and does not fabricate metrics.

## Evaluation Ground Truth

For `height_test`, the suite passes the controlled object descriptor
`oracle_objects_height_test.json` to `eval.launch.py`.

For worlds without committed controlled-object descriptors, it passes
`oracle_objects_empty.json`. Metrics that require unavailable ground truth stay
missing or `NaN`; they must not be filled with placeholders.

Robot pose ground truth from TF is disabled by default because it is valid only
when the TF source is Gazebo/control truth and not an estimated SLAM transform.

## Bags And Ablations

When `--record-bag true` is set, bags are written inside the run directory under
the output root. Since the default output root is under `results/`, these
artifacts are ignored by git.

Recorded bags can be replayed through the existing ablation runner for
parameter sweeps:

```bash
cd /home/uki/codex_ws/2_5d
python3 scripts/ablation_runner.py \
  --bag results/gazebo_suite/<timestamp>/<run_id>/bag \
  --configs monolidar_25d_bringup/config/ablation
```

Use the live Gazebo suite to generate reproducible detector/world/SLAM runs.
Use `scripts/ablation_runner.py` when the same recorded sensor stream must be
replayed across multiple parameter configurations.
