PROMPT 11 — Stress sync + de-skew ablation

SLAM skeleton’dan sonra.

You are working in:

/home/uki/Masaüstü/2.5d

Implement de-skew and synchronization validation workflow.

Goal:
Validate the effect of IMU yaw de-skew and camera-LiDAR time gating.

World:
- stress_sync.world

Required:
1. Add parameters:
   - enable_deskew true/false
   - artificial_detection_delay_s
   - sigma_t
   - tau_sync

2. In semantic_fusion_node:
   - expose q_t and time offset in debug logs/topic
   - reject or downweight detections when abs(t_D - t_r) > tau_sync

3. In SLAM:
   - enable/disable yaw de-skew
   - publish /debug/deskewed_scan and /debug/raw_scan_points

4. Evaluation:
   - compare no-de-skew vs yaw-de-skew if pose GT available
   - compare q_t behavior as artificial delay increases

5. Add ablation configs:
   - no_deskew.yaml
   - yaw_deskew.yaml
   - sync_delay_0.yaml
   - sync_delay_100ms.yaml
   - sync_delay_300ms.yaml

Acceptance:
1. Build passes.
2. User can run stress_sync world.
3. Debug topics show raw vs deskewed scan.
4. q_t decreases when artificial detection delay increases.
5. Ablation runner can include these configs.

Summarize every file changed and why.

Commit mesajı:

git commit -m "feat: add de-skew and synchronization validation workflow"
