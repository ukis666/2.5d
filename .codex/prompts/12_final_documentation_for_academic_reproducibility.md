PROMPT 12 — Final documentation for academic reproducibility

Bu en son.

You are working in:

/home/uki/Masaüstü/2.5d

Prepare the repository for academic-level reproducibility.

Do NOT implement new algorithms unless small doc/test fixes are needed.
Focus on documentation, experiment protocol, and run scripts.

Required docs:
1. README.md:
   - Project claim
   - Sensor setup
   - What is and is not claimed
   - How to run pre-SLAM simulation
   - How to run height_test
   - How to run oracle detector
   - How to run color detector
   - How to run semantic fusion
   - How to run semantic memory
   - How to run height-aware renderer
   - How to record bag
   - How to replay bag
   - How to run evaluation
   - How to run ablation
   - Expected topics
   - Common failure modes

2. docs/architecture.md:
   - Mathematical block → ROS 2 node mapping
   - topic contracts
   - frame tree
   - data flow

3. docs/experiments.md:
   - empty_room
   - height_test
   - furniture_room
   - dynamic_room
   - stress_sync
   - metrics per experiment
   - acceptance criteria

4. docs/limitations.md:
   - not dense 3D reconstruction
   - monocular camera has no direct depth
   - 2D LiDAR only gives planar range
   - height is 2.5D band from camera vertical angle + LiDAR horizontal anchor
   - detector quality affects results
   - pre-SLAM vs real SLAM distinction

5. scripts:
   - run_height_test_oracle.sh
   - run_height_test_color.sh
   - record_height_test.sh
   - replay_and_eval.sh
   Ensure scripts are executable.

6. .gitignore:
   - no build/install/log
   - no bags/results by default unless explicitly intended

Acceptance:
1. Build passes.
2. A new user can follow README and reproduce:
   - Gazebo launch
   - RViz outputs
   - detections
   - semantic observations
   - semantic objects
   - semantic 2.5D markers
   - bag recording
   - evaluation command

Summarize every file changed and why.

Commit mesajı:

git commit -m "docs: add academic reproducibility guide"
