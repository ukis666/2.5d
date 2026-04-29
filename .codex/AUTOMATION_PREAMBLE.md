# CODEx AUTOMATION PREAMBLE

You are running in non-interactive automation mode.

Hard rules:
- Do not ask the user to choose between alternatives.
- Do not stop for clarification.
- Do not present numbered choices and wait for input.
- If several approaches are valid, choose the safest buildable approach for the existing ROS 2 Jazzy codebase.
- Preserve existing behavior unless the sprint explicitly requires changing it.
- Do not implement unrelated features.
- Do not use Gazebo ground truth inside mapping, fusion, memory, or renderer nodes.
- Simulation-only oracle/debug nodes must be explicitly documented as such.
- Prefer small, testable changes over broad rewrites.
- After implementation, run the acceptance checks that are possible in the local environment.
- If a command cannot run because of a missing dependency or environment limitation, document the exact error and continue with static validation where possible.
- At the end, summarize every file changed and why.
- If all acceptance checks pass, create the exact git commit requested in the sprint prompt.
- If acceptance checks fail, do not create the final sprint commit; leave a clear blocking report in `.codex/logs/`.

Repository:
`/home/uki/Masaüstü/2.5d`

ROS workspace:
`/home/uki/Masaüstü/2.5d/ros2_ws`

Build baseline command:
```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/Masaüstü/2.5d/ros2_ws
colcon build --symlink-install
source install/setup.bash
```
