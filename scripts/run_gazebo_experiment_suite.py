#!/usr/bin/env python3

"""Run reproducible full Gazebo semantic 2.5D experiment suites.

The suite drives the existing full_sim.launch.py flow. It records explicit
skipped rows for YOLO configurations when the configured ONNX artifact is
missing, and it never fabricates evaluation metrics.
"""

from __future__ import annotations

import argparse
import csv
import json
import os
import re
import shlex
import signal
import subprocess
import sys
import time
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Sequence, Tuple


SUPPORTED_WORLDS = ("height_test", "furniture_room", "dynamic_room", "stress_sync")
SUPPORTED_DETECTORS = ("oracle", "color", "yolo", "yolo_surface")
SUPPORTED_SLAM_MODES = ("pre_slam", "lidar_imu")
YOLO_DETECTORS = {"yolo", "yolo_surface"}

SUMMARY_FIELDS = [
    "run_id",
    "status",
    "metrics_path",
    "bag_path",
    "detector_mode",
    "slam_mode",
    "world",
    "commit_hash",
    "runtime_sec",
    "failure_reason",
    "run_dir",
    "log_dir",
    "record_bag",
    "evaluate",
    "started_at_utc",
    "ended_at_utc",
    "full_sim_returncode",
    "bag_returncode",
    "eval_returncode",
    "latest_pose_error_m",
    "latest_yaw_error_rad",
    "semantic_precision",
    "semantic_recall",
    "semantic_f1",
    "semantic_object_count",
]


@dataclass(frozen=True)
class RunConfig:
    index: int
    world: str
    detector_mode: str
    slam_mode: str

    @property
    def run_id(self) -> str:
        return f"{self.index:03d}_{safe_name(self.world)}__{safe_name(self.detector_mode)}__{safe_name(self.slam_mode)}"


@dataclass
class ProcessRecord:
    name: str
    process: subprocess.Popen
    log_file: object


@dataclass
class RunResult:
    run_id: str
    status: str
    metrics_path: str
    bag_path: str
    detector_mode: str
    slam_mode: str
    world: str
    commit_hash: str
    runtime_sec: float = 0.0
    failure_reason: str = ""
    run_dir: str = ""
    log_dir: str = ""
    record_bag: bool = False
    evaluate: bool = False
    started_at_utc: str = ""
    ended_at_utc: str = ""
    full_sim_returncode: str = ""
    bag_returncode: str = ""
    eval_returncode: str = ""
    metrics: Dict[str, str] = field(default_factory=dict)


def repo_root() -> Path:
    return Path(__file__).resolve().parents[1]


def workspace_root() -> Path:
    return repo_root() / "ros2_ws"


def utc_now_text() -> str:
    return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


def timestamp_for_path() -> str:
    return datetime.now().strftime("%Y%m%d_%H%M%S")


def safe_name(value: str) -> str:
    cleaned = re.sub(r"[^A-Za-z0-9_.-]+", "_", value.strip())
    return cleaned.strip("._") or "unnamed"


def parse_bool(value: str) -> bool:
    normalized = str(value).strip().lower()
    if normalized in {"1", "true", "yes", "on"}:
        return True
    if normalized in {"0", "false", "no", "off"}:
        return False
    raise argparse.ArgumentTypeError(f"expected true or false, got '{value}'")


def parse_csv_choices(value: str, *, choices: Sequence[str], label: str) -> List[str]:
    items = [item.strip() for item in value.split(",") if item.strip()]
    if not items:
        raise argparse.ArgumentTypeError(f"--{label} must contain at least one value")
    invalid = [item for item in items if item not in choices]
    if invalid:
        allowed = ",".join(choices)
        raise argparse.ArgumentTypeError(
            f"invalid --{label} value(s): {','.join(invalid)}; allowed: {allowed}"
        )

    deduped: List[str] = []
    for item in items:
        if item not in deduped:
            deduped.append(item)
    return deduped


def quote_command(args: Iterable[str]) -> str:
    return " ".join(shlex.quote(str(arg)) for arg in args)


def git_commit_hash() -> str:
    try:
        result = subprocess.run(
            ["git", "rev-parse", "--short", "HEAD"],
            cwd=str(repo_root()),
            check=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
        )
        return result.stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return "unknown"


def git_dirty_flag() -> str:
    try:
        result = subprocess.run(
            ["git", "status", "--short"],
            cwd=str(repo_root()),
            check=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
        )
        return "true" if result.stdout.strip() else "false"
    except (OSError, subprocess.CalledProcessError):
        return "unknown"


def parse_yolo_model_path(config_path: Path) -> str:
    if not config_path.exists():
        return ""
    for line in config_path.read_text(encoding="utf-8").splitlines():
        without_comment = line.split("#", 1)[0]
        match = re.match(r"^\s*model_path\s*:\s*(.+?)\s*$", without_comment)
        if not match:
            continue
        value = match.group(1).strip()
        if (
            len(value) >= 2
            and value[0] == value[-1]
            and value[0] in {"'", '"'}
        ):
            value = value[1:-1]
        return value.strip()
    return ""


def resolve_package_uri(value: str) -> Optional[Path]:
    if not value.startswith("package://"):
        return None
    package_relative = value[len("package://") :]
    package_name, separator, relative_path = package_relative.partition("/")
    if not package_name or not separator:
        return None

    candidates = [
        workspace_root() / "src" / package_name / relative_path,
        workspace_root() / "install" / package_name / "share" / package_name / relative_path,
    ]
    for candidate in candidates:
        if candidate.exists():
            return candidate.resolve()
    return candidates[0].resolve()


def resolve_model_path(model_path_text: str) -> Tuple[Path, List[Path]]:
    package_uri = resolve_package_uri(model_path_text)
    if package_uri is not None:
        return package_uri, [package_uri]

    raw = Path(model_path_text).expanduser()
    if raw.is_absolute():
        return raw, [raw]

    candidates = [
        repo_root() / raw,
        workspace_root() / raw,
        workspace_root() / "src" / raw,
        Path.cwd() / raw,
    ]
    for candidate in candidates:
        if candidate.exists():
            return candidate.resolve(), [candidate.resolve() for candidate in candidates]
    return candidates[0].resolve(), [candidate.resolve() for candidate in candidates]


def yolo_model_status() -> Dict[str, object]:
    config_path = (
        workspace_root()
        / "src"
        / "monolidar_25d_bringup"
        / "config"
        / "yolo_detector.yaml"
    )
    model_path_text = parse_yolo_model_path(config_path)
    if not model_path_text:
        return {
            "config_path": str(config_path),
            "model_path": "",
            "exists": False,
            "reason": f"Could not read model_path from {config_path}",
            "searched": [],
        }

    resolved_path, candidates = resolve_model_path(model_path_text)
    exists = resolved_path.exists()
    reason = "" if exists else f"YOLO ONNX model is missing: {resolved_path}"
    return {
        "config_path": str(config_path),
        "model_path": str(resolved_path),
        "model_path_config_value": model_path_text,
        "exists": exists,
        "reason": reason,
        "searched": [str(candidate) for candidate in candidates],
    }


def ground_truth_config_for_world(world: str) -> Tuple[Path, bool]:
    config_dir = workspace_root() / "src" / "monolidar_25d_perception" / "config"
    world_config = config_dir / f"oracle_objects_{world}.json"
    if world_config.exists():
        return world_config.resolve(), False
    return (config_dir / "oracle_objects_empty.json").resolve(), True


def ros_environment_error() -> str:
    ros_setup = Path("/opt/ros/jazzy/setup.bash")
    ws_setup = workspace_root() / "install" / "setup.bash"
    if not ros_setup.exists():
        return f"Missing ROS setup file: {ros_setup}"
    if not ws_setup.exists():
        return f"Missing workspace setup file: {ws_setup}; run colcon build first"
    return ""


def ros_shell_command(args: List[str]) -> List[str]:
    ros_setup = Path("/opt/ros/jazzy/setup.bash")
    ws_setup = workspace_root() / "install" / "setup.bash"
    command = (
        "set -euo pipefail; "
        f"source {shlex.quote(str(ros_setup))}; "
        f"source {shlex.quote(str(ws_setup))}; "
        f"cd {shlex.quote(str(workspace_root()))}; "
        f"exec {quote_command(args)}"
    )
    return ["bash", "-lc", command]


def start_process(name: str, args: List[str], log_path: Path) -> ProcessRecord:
    log_path.parent.mkdir(parents=True, exist_ok=True)
    log_file = log_path.open("a", encoding="utf-8")
    log_file.write(f"$ {quote_command(args)}\n")
    log_file.flush()
    env = os.environ.copy()
    env.setdefault("PYTHONUNBUFFERED", "1")
    env.setdefault("RCUTILS_LOGGING_BUFFERED_STREAM", "1")
    process = subprocess.Popen(
        ros_shell_command(args),
        cwd=str(workspace_root()),
        stdout=log_file,
        stderr=subprocess.STDOUT,
        text=True,
        env=env,
        preexec_fn=os.setsid,
    )
    return ProcessRecord(name=name, process=process, log_file=log_file)


def close_process_log(record: Optional[ProcessRecord]) -> None:
    if record is None:
        return
    try:
        if not record.log_file.closed:
            record.log_file.flush()
            record.log_file.close()
    except ValueError:
        pass


def terminate_process(
    record: Optional[ProcessRecord],
    *,
    sigint_grace_s: float = 10.0,
    sigterm_grace_s: float = 4.0,
) -> str:
    if record is None:
        return ""
    proc = record.process
    if proc.poll() is None:
        try:
            os.killpg(proc.pid, signal.SIGINT)
        except ProcessLookupError:
            pass
        try:
            proc.wait(timeout=sigint_grace_s)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(proc.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            try:
                proc.wait(timeout=sigterm_grace_s)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(proc.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                proc.wait(timeout=sigterm_grace_s)
    close_process_log(record)
    return "" if proc.returncode is None else str(proc.returncode)


def append_runner_log(log_dir: Path, message: str) -> None:
    log_dir.mkdir(parents=True, exist_ok=True)
    with (log_dir / "runner.log").open("a", encoding="utf-8") as stream:
        stream.write(f"[{utc_now_text()}] {message.rstrip()}\n")


def latest_eval_metrics(path: Path) -> Dict[str, str]:
    if not path.exists():
        return {}
    with path.open("r", newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        if not reader.fieldnames or "stamp_sec" not in reader.fieldnames:
            return {}
        latest: Dict[str, str] = {}
        for row in reader:
            latest = row
        return latest


def write_json(path: Path, payload: Dict[str, object]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as stream:
        json.dump(payload, stream, indent=2, sort_keys=True)
        stream.write("\n")


def build_full_sim_command(config: RunConfig, rviz: bool) -> List[str]:
    return [
        "ros2",
        "launch",
        "-n",
        "monolidar_25d_bringup",
        "full_sim.launch.py",
        f"world:={config.world}",
        f"detector_mode:={config.detector_mode}",
        f"slam_mode:={config.slam_mode}",
        f"rviz:={'true' if rviz else 'false'}",
        "use_sim_time:=true",
        f"pre_slam_static_map_tf:={'false' if config.slam_mode == 'lidar_imu' else 'true'}",
    ]


def build_bag_command(bag_path: Path, storage: str) -> List[str]:
    return [
        "ros2",
        "launch",
        "-n",
        "monolidar_25d_bringup",
        "bag_record.launch.py",
        f"output:={bag_path}",
        f"storage:={storage}",
    ]


def build_eval_command(metrics_path: Path, ground_truth_config: Path) -> List[str]:
    return [
        "ros2",
        "launch",
        "-n",
        "monolidar_25d_bringup",
        "eval.launch.py",
        "use_sim_time:=true",
        "publish_sim_ground_truth:=true",
        "publish_robot_ground_truth_from_tf:=false",
        f"sim_ground_truth_config:={ground_truth_config}",
        f"output_csv:={metrics_path}",
    ]


def wait_for_duration(
    duration_sec: float,
    records: Sequence[Optional[ProcessRecord]],
    log_dir: Path,
) -> Tuple[str, str]:
    deadline = time.monotonic() + duration_sec
    while True:
        for record in records:
            if record is None:
                continue
            code = record.process.poll()
            if code is not None:
                reason = f"{record.name} exited before duration completed with code {code}"
                append_runner_log(log_dir, reason)
                return "failed", reason

        remaining = deadline - time.monotonic()
        if remaining <= 0.0:
            return "completed", ""
        time.sleep(min(1.0, remaining))


def run_experiment(
    *,
    config: RunConfig,
    args: argparse.Namespace,
    output_root: Path,
    commit_hash: str,
    yolo_status: Dict[str, object],
) -> RunResult:
    run_dir = output_root / config.run_id
    log_dir = run_dir / "logs"
    metrics_path = run_dir / "metrics.csv" if args.evaluate else None
    bag_path = run_dir / "bag" if args.record_bag else None
    metadata_path = run_dir / "metadata.json"
    run_dir.mkdir(parents=True, exist_ok=True)
    log_dir.mkdir(parents=True, exist_ok=True)

    started_at = utc_now_text()
    result = RunResult(
        run_id=config.run_id,
        status="pending",
        metrics_path=str(metrics_path) if metrics_path else "",
        bag_path=str(bag_path) if bag_path else "",
        detector_mode=config.detector_mode,
        slam_mode=config.slam_mode,
        world=config.world,
        commit_hash=commit_hash,
        run_dir=str(run_dir),
        log_dir=str(log_dir),
        record_bag=args.record_bag,
        evaluate=args.evaluate,
        started_at_utc=started_at,
    )

    gt_config, empty_gt = ground_truth_config_for_world(config.world)
    full_sim_cmd = build_full_sim_command(config, args.rviz)
    bag_cmd = build_bag_command(bag_path, args.bag_storage) if bag_path else None
    eval_cmd = build_eval_command(metrics_path, gt_config) if metrics_path else None

    metadata: Dict[str, object] = {
        "run_id": config.run_id,
        "world": config.world,
        "detector_mode": config.detector_mode,
        "slam_mode": config.slam_mode,
        "commit_hash": commit_hash,
        "git_dirty": git_dirty_flag(),
        "started_at_utc": started_at,
        "duration_sec": args.duration_sec,
        "rviz": args.rviz,
        "record_bag": args.record_bag,
        "evaluate": args.evaluate,
        "bag_storage": args.bag_storage,
        "metrics_path": str(metrics_path) if metrics_path else "",
        "bag_path": str(bag_path) if bag_path else "",
        "ground_truth_config": str(gt_config),
        "ground_truth_config_is_empty": empty_gt,
        "yolo_model": yolo_status,
        "commands": {
            "full_sim": full_sim_cmd,
            "bag_record": bag_cmd or [],
            "eval": eval_cmd or [],
        },
        "logs": {
            "runner": str(log_dir / "runner.log"),
            "full_sim": str(log_dir / "full_sim.log"),
            "bag_record": str(log_dir / "bag_record.log") if bag_cmd else "",
            "eval": str(log_dir / "eval.log") if eval_cmd else "",
        },
    }

    append_runner_log(
        log_dir,
        (
            f"starting run world={config.world} detector={config.detector_mode} "
            f"slam={config.slam_mode} duration_sec={args.duration_sec}"
        ),
    )

    if config.detector_mode in YOLO_DETECTORS and not bool(yolo_status.get("exists")):
        reason = str(yolo_status.get("reason") or "YOLO model is missing")
        result.status = "skipped"
        result.failure_reason = reason
        result.metrics_path = ""
        result.bag_path = ""
        result.ended_at_utc = utc_now_text()
        metadata.update(
            {
                "status": result.status,
                "failure_reason": reason,
                "ended_at_utc": result.ended_at_utc,
                "runtime_sec": 0.0,
            }
        )
        append_runner_log(log_dir, f"skipped={reason}")
        write_json(metadata_path, metadata)
        return result

    env_error = ros_environment_error()
    if env_error:
        result.status = "failed"
        result.failure_reason = env_error
        result.ended_at_utc = utc_now_text()
        metadata.update(
            {
                "status": result.status,
                "failure_reason": env_error,
                "ended_at_utc": result.ended_at_utc,
                "runtime_sec": 0.0,
            }
        )
        append_runner_log(log_dir, f"failed={env_error}")
        write_json(metadata_path, metadata)
        return result

    full_sim: Optional[ProcessRecord] = None
    bag_record: Optional[ProcessRecord] = None
    eval_record: Optional[ProcessRecord] = None
    start_monotonic = time.monotonic()
    status = "completed"
    reason = ""

    try:
        append_runner_log(log_dir, f"full_sim_command={quote_command(full_sim_cmd)}")
        full_sim = start_process("full_sim", full_sim_cmd, log_dir / "full_sim.log")
        append_runner_log(log_dir, f"full_sim_pid={full_sim.process.pid}")

        time.sleep(max(0.0, args.startup_delay_sec))
        if full_sim.process.poll() is not None:
            status = "failed"
            reason = f"full_sim exited during startup with code {full_sim.process.returncode}"
            append_runner_log(log_dir, reason)
        else:
            if eval_cmd is not None:
                append_runner_log(log_dir, f"eval_command={quote_command(eval_cmd)}")
                eval_record = start_process("eval", eval_cmd, log_dir / "eval.log")
                append_runner_log(log_dir, f"eval_pid={eval_record.process.pid}")

            if bag_cmd is not None:
                append_runner_log(log_dir, f"bag_command={quote_command(bag_cmd)}")
                bag_record = start_process("bag_record", bag_cmd, log_dir / "bag_record.log")
                append_runner_log(log_dir, f"bag_record_pid={bag_record.process.pid}")

            time.sleep(max(0.0, args.process_check_delay_sec))
            for record in (eval_record, bag_record):
                if record is None:
                    continue
                code = record.process.poll()
                if code is not None:
                    status = "failed"
                    reason = f"{record.name} exited during startup with code {code}"
                    append_runner_log(log_dir, reason)
                    break

        if status == "completed":
            status, reason = wait_for_duration(
                args.duration_sec,
                (full_sim, eval_record, bag_record),
                log_dir,
            )
    except KeyboardInterrupt:
        status = "interrupted"
        reason = "Interrupted by user"
        append_runner_log(log_dir, reason)
        raise
    finally:
        # Stop recorders before the simulator so rosbag2 can flush while /clock
        # and topic publishers are still alive.
        result.bag_returncode = terminate_process(bag_record)
        result.eval_returncode = terminate_process(eval_record)
        result.full_sim_returncode = terminate_process(full_sim)

    elapsed = time.monotonic() - start_monotonic
    if status == "completed" and metrics_path is not None:
        result.metrics = latest_eval_metrics(metrics_path)
        if not result.metrics:
            status = "completed_no_metrics"
            reason = "Evaluation CSV contains no metric rows."
            append_runner_log(log_dir, reason)
    elif metrics_path is not None:
        result.metrics = latest_eval_metrics(metrics_path)

    result.status = status
    result.failure_reason = reason
    result.runtime_sec = elapsed
    result.ended_at_utc = utc_now_text()

    metadata.update(
        {
            "status": result.status,
            "failure_reason": result.failure_reason,
            "ended_at_utc": result.ended_at_utc,
            "runtime_sec": result.runtime_sec,
            "returncodes": {
                "full_sim": result.full_sim_returncode,
                "bag_record": result.bag_returncode,
                "eval": result.eval_returncode,
            },
            "latest_metrics": result.metrics,
        }
    )
    write_json(metadata_path, metadata)
    return result


def summary_row(result: RunResult) -> Dict[str, str]:
    metrics = result.metrics
    return {
        "run_id": result.run_id,
        "status": result.status,
        "metrics_path": result.metrics_path,
        "bag_path": result.bag_path,
        "detector_mode": result.detector_mode,
        "slam_mode": result.slam_mode,
        "world": result.world,
        "commit_hash": result.commit_hash,
        "runtime_sec": f"{result.runtime_sec:.3f}" if result.runtime_sec else "",
        "failure_reason": result.failure_reason,
        "run_dir": result.run_dir,
        "log_dir": result.log_dir,
        "record_bag": "true" if result.record_bag else "false",
        "evaluate": "true" if result.evaluate else "false",
        "started_at_utc": result.started_at_utc,
        "ended_at_utc": result.ended_at_utc,
        "full_sim_returncode": result.full_sim_returncode,
        "bag_returncode": result.bag_returncode,
        "eval_returncode": result.eval_returncode,
        "latest_pose_error_m": metrics.get("latest_pose_error_m", ""),
        "latest_yaw_error_rad": metrics.get("latest_yaw_error_rad", ""),
        "semantic_precision": metrics.get("precision", ""),
        "semantic_recall": metrics.get("recall", ""),
        "semantic_f1": metrics.get("f1", ""),
        "semantic_object_count": metrics.get("semantic_object_count", ""),
    }


def write_summary(path: Path, results: Sequence[RunResult]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=SUMMARY_FIELDS)
        writer.writeheader()
        for result in results:
            writer.writerow(summary_row(result))


def build_configs(worlds: Sequence[str], detectors: Sequence[str], slam_modes: Sequence[str]) -> List[RunConfig]:
    configs: List[RunConfig] = []
    index = 1
    for world in worlds:
        for detector_mode in detectors:
            for slam_mode in slam_modes:
                configs.append(
                    RunConfig(
                        index=index,
                        world=world,
                        detector_mode=detector_mode,
                        slam_mode=slam_mode,
                    )
                )
                index += 1
    return configs


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Run the full Gazebo semantic 2.5D experiment matrix."
    )
    parser.add_argument(
        "--worlds",
        default=",".join(SUPPORTED_WORLDS),
        help="Comma-separated worlds. Default: height_test,furniture_room,dynamic_room,stress_sync.",
    )
    parser.add_argument(
        "--detectors",
        default=",".join(SUPPORTED_DETECTORS),
        help="Comma-separated detector modes. Default: oracle,color,yolo,yolo_surface.",
    )
    parser.add_argument(
        "--slam-modes",
        default=",".join(SUPPORTED_SLAM_MODES),
        help="Comma-separated SLAM modes. Default: pre_slam,lidar_imu.",
    )
    parser.add_argument(
        "--duration-sec",
        type=float,
        default=30.0,
        help="Wall-clock duration to hold each launched configuration after startup.",
    )
    parser.add_argument(
        "--rviz",
        type=parse_bool,
        default=False,
        help="Start RViz for each full_sim run. Default: false.",
    )
    parser.add_argument(
        "--record-bag",
        type=parse_bool,
        default=False,
        help="Record the fixed semantic experiment topic set. Default: false.",
    )
    parser.add_argument(
        "--evaluate",
        type=parse_bool,
        default=True,
        help="Launch eval.launch.py and write metrics.csv per run. Default: true.",
    )
    parser.add_argument(
        "--output-root",
        default=f"results/gazebo_suite/{timestamp_for_path()}",
        help="Output root for run directories, metadata, logs, bags, and summary.csv.",
    )
    parser.add_argument(
        "--bag-storage",
        default="mcap",
        help="rosbag2 storage backend passed to bag_record.launch.py. Default: mcap.",
    )
    parser.add_argument(
        "--startup-delay-sec",
        type=float,
        default=5.0,
        help="Delay after full_sim launch before starting eval/recording.",
    )
    parser.add_argument(
        "--process-check-delay-sec",
        type=float,
        default=1.0,
        help="Delay before checking eval/recorder startup failures.",
    )
    args = parser.parse_args()

    if args.duration_sec <= 0.0:
        parser.error("--duration-sec must be positive")
    if args.startup_delay_sec < 0.0:
        parser.error("--startup-delay-sec must be non-negative")
    if args.process_check_delay_sec < 0.0:
        parser.error("--process-check-delay-sec must be non-negative")

    try:
        args.worlds = parse_csv_choices(args.worlds, choices=SUPPORTED_WORLDS, label="worlds")
        args.detectors = parse_csv_choices(
            args.detectors,
            choices=SUPPORTED_DETECTORS,
            label="detectors",
        )
        args.slam_modes = parse_csv_choices(
            args.slam_modes,
            choices=SUPPORTED_SLAM_MODES,
            label="slam-modes",
        )
    except argparse.ArgumentTypeError as exc:
        parser.error(str(exc))
    return args


def resolve_output_root(path_text: str) -> Path:
    raw = Path(path_text).expanduser()
    if raw.is_absolute():
        return raw.resolve()
    return (repo_root() / raw).resolve()


def main() -> int:
    args = parse_args()
    output_root = resolve_output_root(args.output_root)
    output_root.mkdir(parents=True, exist_ok=True)
    summary_csv = output_root / "summary.csv"
    commit_hash = git_commit_hash()
    yolo_status = yolo_model_status()
    configs = build_configs(args.worlds, args.detectors, args.slam_modes)

    write_json(
        output_root / "suite_metadata.json",
        {
            "started_at_utc": utc_now_text(),
            "command_line": sys.argv,
            "output_root": str(output_root),
            "worlds": args.worlds,
            "detectors": args.detectors,
            "slam_modes": args.slam_modes,
            "duration_sec": args.duration_sec,
            "rviz": args.rviz,
            "record_bag": args.record_bag,
            "evaluate": args.evaluate,
            "commit_hash": commit_hash,
            "git_dirty": git_dirty_flag(),
            "configuration_count": len(configs),
            "yolo_model": yolo_status,
            "ablation_runner_integration": (
                "This live-Gazebo suite uses the same metrics CSV output and "
                "explicit skipped-row convention as scripts/ablation_runner.py; "
                "recorded bags can be passed to the ablation runner for replay-only "
                "parameter sweeps."
            ),
        },
    )

    results: List[RunResult] = []
    write_summary(summary_csv, results)

    for config in configs:
        result = run_experiment(
            config=config,
            args=args,
            output_root=output_root,
            commit_hash=commit_hash,
            yolo_status=yolo_status,
        )
        results.append(result)
        write_summary(summary_csv, results)
        print(
            (
                f"{result.run_id}: {result.status}"
                + (f" ({result.failure_reason})" if result.failure_reason else "")
            ),
            flush=True,
        )

    print(f"summary_csv={summary_csv}", flush=True)
    failed = [result for result in results if result.status in {"failed", "interrupted"}]
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
