PROMPT 4 — Semantic memory: spatial hash + weighted update

Fusion anlık gözlem üretir. Memory bunu akademik semantik haritaya dönüştürür.

You are working in:

/home/uki/Masaüstü/2.5d

Implement semantic_memory_node as a real spatial semantic memory module.

Context:
semantic_fusion_node publishes /semantic_observations.
Each observation is a single-frame measurement:
class_name, p_M, z_min, z_max, confidence, covariance_xy, dynamic flag.

Goal:
Build a persistent semantic 2.5D memory:
SemanticObject M_j = {
  id,
  class_name,
  position_map,
  z_min,
  z_max,
  confidence/weight,
  covariance_xy,
  persistent,
  dynamic,
  t_last
}

Do NOT implement SLAM in this sprint.
Do NOT use Gazebo ground truth.
Do NOT create fake objects.
Memory must only consume /semantic_observations.

Inputs:
- /semantic_observations

Outputs:
- /semantic_objects
- /semantic_markers
- /debug/semantic_association optional
- /debug/semantic_memory_stats optional

Required algorithm:

1. Subscribe to semantic observations.
2. For each observation o:
   - reject if confidence < tau_memory_insert
   - reject if z_min > z_max
   - reject if z_max > H_room + margin
   - class policy dynamic/static

3. Spatial hash:
   - hash cell size r_h = class-dependent tau_C(class)
   - h_x = floor(x / r_h)
   - h_y = floor(y / r_h)
   - candidates from 3x3 neighboring hash cells only
   - only same class candidates are considered

4. Association:
   For each candidate M_j:
   - d_E = norm(p_o - p_j)
   - d_M = sqrt((p_o-p_j)^T (Sigma_j + Sigma_o + eps I)^-1 (p_o-p_j))
   Match if:
   - d_E < tau_C(class)
   - d_M < tau_M
   Select candidate with minimum d_M.

5. If matched:
   Weighted update:
   w_o = confidence
   kappa = w_o / (w_j + w_o + eps)
   p_j = p_j + kappa*(p_o - p_j)
   z_min_j = z_min_j + kappa*(z_min_o - z_min_j)
   z_max_j = z_max_j + kappa*(z_max_o - z_max_j)
   Sigma_j = (1-kappa)*Sigma_j + kappa*Sigma_o + kappa*(1-kappa)*(p_o-p_j)*(p_o-p_j)^T
   w_j = min(w_max, w_j + w_o)
   t_last = now
   update hash cell if object moved

6. If not matched:
   create new SemanticObject
   id = next_id
   dynamic = class in dynamic_classes
   persistent = false initially
   insert into spatial hash

7. Decay:
   Periodically:
   w_j(t+dt) = w_j(t)*exp(-lambda(class)*dt)
   dynamic classes use lambda_dyn >> lambda_static
   if w_j < w_min, remove or deactivate
   if static and w_j > w_persist, persistent=true
   if dynamic, persistent=false

8. Markers:
   Publish /semantic_markers at 2–5 Hz.
   Marker types:
   - center sphere/cube
   - vertical height band line or box from z_min to z_max
   - text label with class_name and confidence
   - dynamic and persistent should be visually distinguishable by namespace or marker type, but do not rely on hardcoded colors if project style avoids it.
   - marker.header.frame_id = map
   - marker lifetime = 0 or long enough to stay visible

9. /semantic_objects:
   Publish full current object list.

Parameters:
- tau_C_default
- per_class_tau_C
- tau_M
- tau_memory_insert
- w_max
- w_min
- w_persist
- lambda_static
- lambda_dynamic
- marker_rate
- H_room
- debug_publish

Acceptance:
1. Build passes.
2. Run:
   ros2 launch monolidar_25d_bringup full_sim.launch.py world:=height_test detector_mode:=oracle use_sim_time:=true rviz:=true
3. Verify:
   ros2 topic echo /semantic_observations --once
   ros2 topic echo /semantic_objects --once
   ros2 topic echo /semantic_markers --once
4. Same object observed repeatedly should update one object, not create many duplicate objects.
5. confidence should increase with repeated observations.
6. static objects can become persistent.
7. dynamic classes must not become persistent.
8. RViz must show semantic marker height bands.

Summarize every file changed and why.

Commit mesajı:

git commit -m "feat: implement spatial hash semantic memory"
