# Isolated YOLO Workflow

This directory contains offline tooling for training or fine-tuning YOLO on
synthetic Gazebo exports and converting the result to ONNX for ROS inference.
It intentionally uses a repository-local virtual environment at `.venv_yolo`.

Do not install these Python packages globally. Do not source `.venv_yolo` in a
ROS 2 terminal unless you explicitly intend to run this offline YOLO tooling;
the venv is separate from the ROS 2 Jazzy Python environment.

## Create the venv

```bash
cd /home/uki/codex_ws/2_5d
bash tools/yolo/create_yolo_venv.sh
```

The script installs `tools/yolo/requirements-yolo.txt` using
`.venv_yolo/bin/python -m pip`, keeping Ultralytics and ONNX dependencies out of
the system Python and ROS 2 environment.

## Export a synthetic dataset

Start a controlled Gazebo world with the oracle detector enabled, then run the
offline exporter from the repository root:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch monolidar_25d_bringup full_sim.launch.py \
  world:=height_test detector_mode:=oracle use_sim_time:=true rviz:=false
```

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
cd /home/uki/codex_ws/2_5d
python3 scripts/export_yolo_dataset_from_gazebo.py \
  --world height_test \
  --output datasets/yolo_height_test_debug \
  --frames 200 \
  --rate 5 \
  --detector-source oracle_projection \
  --min-box-area 4 \
  --train-val-split 0.8
```

The generated dataset directory is ignored by git. Its `data.yaml` is the input
to the training script.

## Train or fine-tune

```bash
cd /home/uki/codex_ws/2_5d
bash tools/yolo/train_yolo_sim.sh \
  --data datasets/yolo_height_test_debug/data.yaml \
  --model yolov8n.pt \
  --epochs 50 \
  --imgsz 640 \
  --device cpu \
  --project runs/yolo_2_5d
```

Use `--device 0` on a machine where the isolated venv has a compatible CUDA
PyTorch installation. Training outputs under `runs/` are ignored by git.

## Export ONNX

```bash
cd /home/uki/codex_ws/2_5d
bash tools/yolo/export_yolo_onnx.sh \
  --model runs/yolo_2_5d/sim_finetune/weights/best.pt \
  --output models/yolo/monolidar_yolo_sim.onnx \
  --imgsz 640 \
  --device cpu
```

`models/yolo/monolidar_yolo_sim.onnx` is an ignored artifact. The committed
bringup config points at that default path but does not require the model to be
present in the repository.

## Reporting

A model trained from Gazebo oracle labels is synthetic-trained. Report it only
as controlled simulation detector validation. A real-trained detector requires
real camera images with independently created labels and held-out real
evaluation data. Mixed training must disclose both sources and must not be
presented as real-world detector evidence unless evaluated on real held-out
data.
