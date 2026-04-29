# Dynamic Object Protocol

This protocol validates that dynamic detections can appear in semantic memory
without contaminating the persistent semantic map. It is a stress check for the
memory policy, not evidence of final real-world tracking performance.

## Scope

The dynamic policy applies to canonical classes:

```text
person
dynamic_person
moving_object
```

The `semantic_memory_node` consumes only `/semantic_observations`. It does not
subscribe to Gazebo ground truth or evaluation topics. Oracle detections may be
used only through `detector_mode:=oracle` for simulation/debug validation and
must be labelled oracle-assisted.

## Expected Behavior

- A dynamic object may appear in the temporary semantic object layer.
- Dynamic object confidence decays with `lambda_dynamic`, which is configured
  higher than `lambda_static`.
- A dynamic object never becomes persistent when
  `dynamic_never_persistent:=true`.
- Static objects can become persistent after repeated observations once their
  accumulated memory weight exceeds `w_persist`.
- Dynamic persistence violations are reported as
  `dynamic_persistent_violation_count` on `/debug/semantic_memory_stats` and in
  evaluation metrics.

## Parameters

The dynamic-room protocol uses these memory parameters:

```text
lambda_dynamic: 0.5
lambda_static: 0.005
w_persist: 3.0
w_min: 0.05
dynamic_never_persistent: true
dynamic_marker_namespace: semantic_memory_dynamic
```

`dynamic_classes` must include `person`, `dynamic_person`, and
`moving_object`. The same dynamic classes are mirrored in fusion parameters so
observations are marked dynamic before reaching memory.

## Stress Script

Run the memory-only policy stress check:

```bash
scripts/run_dynamic_memory_test.sh
```

The script starts `semantic_memory_node`, publishes repeated static `box` and
dynamic `dynamic_person` semantic observations, and fails if any dynamic object
is published as persistent. It also requires a static object to become
persistent, proving that persistence is still available for non-dynamic memory.

## Dynamic Room Launch

For simulation visualization:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
ros2 launch monolidar_25d_bringup full_sim.launch.py \
  world:=dynamic_room detector_mode:=oracle use_sim_time:=true rviz:=true
```

Then inspect:

```bash
ros2 topic echo /semantic_objects --once
ros2 topic echo /debug/semantic_memory_stats --once
```

The `dynamic_room` oracle descriptor is simulation/debug only. It is intended to
exercise bbox-to-LiDAR fusion and memory policy; it is not a real detector and
must not be used for final detector claims.

## Reporting Limits

Dynamic-object results must be reported separately from static semantic mapping
claims. A passing protocol means dynamic classes did not become persistent in
this validation setup; it does not prove complete moving-object tracking,
identity persistence, or dynamic scene understanding.
