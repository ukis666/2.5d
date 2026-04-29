PROMPT 9 — Ablation runner

Makale için en önemli kısım. Aynı bag üzerinde farklı ayarlarla koşacak.

You are working in:

/home/uki/Masaüstü/2.5d

Implement ablation runner for semantic 2.5D mapping.

Goal:
Run multiple algorithm configurations on the same recorded rosbag and write comparable metrics.

Do NOT change core algorithms unless necessary to expose parameters.
Focus on scripts/configs/launch.

Required configurations:
A1: single center beam, no sector
A2: bbox sector + min range
A3: bbox sector + Q0.20 for object / median for surface
A4: no de-skew
A5: yaw-only de-skew
A6: height using rho_hat instead of d_C
A7: height using d_C
A8: no semantic memory, direct observations only
A9: spatial hash semantic memory
A10: oracle detector
A11: color detector

If some configurations cannot run yet because SLAM or detector is missing:
- define config files and document as TODO
- do not fake results

Implement:
- scripts/ablation_runner.py
- monolidar_25d_bringup/config/ablation/*.yaml
- results output directory convention:
  results/ablation/<bag_name>/<config_name>/metrics.csv
- summary CSV:
  results/ablation/<bag_name>/summary.csv

Runner behavior:
1. Take bag path as argument.
2. For each config:
   - start ros2 bag play --clock
   - start semantic pipeline with config parameters
   - start evaluation node with output CSV
   - stop cleanly after bag ends or timeout
3. Use subprocess robustly.
4. Write logs per config.
5. Do not require manual RViz.

Metrics to compare:
- object xy error
- height error
- semantic precision/recall/F1
- runtime/latency if available
- memory object count
- repeated observation stability

README:
Add section:
"Running ablation experiments"

Acceptance:
1. Build passes.
2. User can run:
   python3 scripts/ablation_runner.py --bag bags/height_test_oracle_01 --configs monolidar_25d_bringup/config/ablation
3. It creates a summary CSV.
4. Missing not-yet-implemented configs must be marked as skipped, not silently fake results.

Summarize every file changed and why.

Commit mesajı:

git commit -m "feat: add ablation runner for reproducible experiments"
