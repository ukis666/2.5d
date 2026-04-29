#!/usr/bin/env python3

"""Run semantic 2.5D ablations on one rosbag.

The runner deliberately writes explicit skipped rows for ablations that are
defined but not implemented yet. It never synthesizes evaluation metrics.
"""

from __future__ import annotations

import argparse
import csv
import os
import re
import shlex
import signal
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, Iterable, List, MutableMapping, Optional

import yaml


SUMMARY_FIELDS = [
    "config",
    "config_id",
    "config_name",
    "status",
    "metrics_path",
    "metrics_csv",
    "skip_reason",
    "log_dir",
    "elapsed_wall_s",
    "bag_returncode",
    "slam_returncode",
    "pipeline_returncode",
    "eval_returncode",
    "latest_pose_error_m",
    "latest_yaw_error_rad",
    "rmse_pos_m",
    "rmse_yaw_rad",
    "object_xy_error_m",
    "rmse_object_error_m",
    "height_error_m",
    "rmse_height_error_m",
    "semantic_precision",
    "semantic_recall",
    "semantic_f1",
    "semantic_objects_available",
    "semantic_observations_available",
    "gt_objects_available",
    "gt_robot_available",
    "memory_object_count",
    "repeated_observation_spatial_std_m",
    "repeated_observation_height_std_m",
    "semantic_objects_lag_s",
    "semantic_objects_rate_hz",
    "semantic_observations_rate_hz",
    "fusion_sync_count",
    "fusion_sync_q_t_latest",
    "fusion_sync_q_t_mean",
    "fusion_sync_q_t_min",
    "fusion_sync_time_offset_s",
    "artificial_detection_delay_s",
]

DEFAULT_EXCLUDE_TOPICS = [
    "/semantic_observations",
    "/semantic_objects",
    "/semantic_markers",
    "/semantic_25d_points",
    "/semantic_25d_markers",
    "/map_25d_baseline_points",
    "/map_25d_baseline_markers",
    "/metrics",
    "/debug/selected_lidar_sector",
    "/debug/semantic_fusion_markers",
    "/debug/semantic_association",
    "/debug/semantic_memory_stats",
    "/debug/semantic_fusion_sync",
    "/debug/semantic_fusion_rejections",
    "/debug/raw_scan_points",
    "/debug/deskewed_scan",
    "/debug/imu_yaw_prior",
    "/debug/scan_matching_cost",
    "/debug/hessian_condition",
    "/debug/color_detector_image",
    "/debug/oracle_detection_markers",
]


@dataclass
class RunResult:
    config_id: str
    config_name: str
    status: str
    skip_reason: str
    metrics_csv: Path
    log_dir: Path
    elapsed_wall_s: float = 0.0
    bag_returncode: str = ""
    slam_returncode: str = ""
    pipeline_returncode: str = ""
    eval_returncode: str = ""
    metrics: Optional[Dict[str, str]] = None


def repo_root() -> Path:
    return Path(__file__).resolve().parents[1]


def workspace_root() -> Path:
    return repo_root() / "ros2_ws"


def load_yaml(path: Path) -> Dict[str, Any]:
    with path.open("r", encoding="utf-8") as stream:
        data = yaml.safe_load(stream) or {}
    if not isinstance(data, dict):
        raise ValueError(f"{path} must contain a YAML mapping")
    return data


def deep_merge(base: MutableMapping[str, Any], overlay: MutableMapping[str, Any]) -> MutableMapping[str, Any]:
    for key, value in overlay.items():
        if (
            isinstance(value, dict)
            and isinstance(base.get(key), dict)
        ):
            deep_merge(base[key], value)
        else:
            base[key] = value
    return base


def runner_params(config: Dict[str, Any]) -> Dict[str, Any]:
    node = config.get("ablation_runner", {})
    if not isinstance(node, dict):
        return {}
    params = node.get("ros__parameters", {})
    return params if isinstance(params, dict) else {}


def safe_name(value: str) -> str:
    cleaned = re.sub(r"[^A-Za-z0-9_.-]+", "_", value.strip())
    return cleaned.strip("._") or "unnamed"


def bool_param(value: Any, default: bool = False) -> bool:
    if isinstance(value, bool):
        return value
    if value is None:
        return default
    return str(value).strip().lower() in {"1", "true", "yes", "on"}


def resolve_existing_path(path_text: str, *, kind: str) -> Path:
    raw = Path(path_text).expanduser()
    candidates = []
    if raw.is_absolute():
        candidates.append(raw)
    else:
        candidates.extend([
            Path.cwd() / raw,
            repo_root() / raw,
            workspace_root() / raw,
            workspace_root() / "src" / raw,
        ])

    for candidate in candidates:
        if candidate.exists():
            return candidate.resolve()

    tried = "\n  ".join(str(candidate) for candidate in candidates)
    raise FileNotFoundError(f"Could not find {kind} '{path_text}'. Tried:\n  {tried}")


def optional_path_candidates(path_text: str) -> List[Path]:
    if not path_text:
        return []

    if path_text.startswith("package://"):
        package_relative = path_text[len("package://") :]
        package_name, separator, relative = package_relative.partition("/")
        if not package_name or not separator:
            return []
        candidates = [
            workspace_root() / "src" / package_name / relative,
            workspace_root() / "install" / package_name / "share" / package_name / relative,
        ]
        return unique_paths(candidates)

    raw = Path(path_text).expanduser()
    if raw.is_absolute():
        return [raw]
    candidates = [
        Path.cwd() / raw,
        repo_root() / raw,
        workspace_root() / raw,
        workspace_root() / "src" / raw,
    ]
    return unique_paths(candidates)


def unique_paths(paths: Iterable[Path]) -> List[Path]:
    seen = set()
    unique: List[Path] = []
    for path in paths:
        key = str(path)
        if key in seen:
            continue
        seen.add(key)
        unique.append(path)
    return unique


def resolve_optional_existing_path(path_text: str) -> Optional[Path]:
    for candidate in optional_path_candidates(path_text):
        if candidate.exists():
            return candidate.resolve()
    return None


def config_files(configs_path: Path) -> List[Path]:
    if configs_path.is_file():
        return [configs_path]
    files = sorted(configs_path.glob("*.yaml"), key=natural_sort_key)
    if not files:
        raise FileNotFoundError(f"No *.yaml ablation configs found in {configs_path}")
    return files


def natural_sort_key(path: Path) -> List[Any]:
    parts: List[Any] = []
    for chunk in re.split(r"(\d+)", path.name):
        parts.append(int(chunk) if chunk.isdigit() else chunk)
    return parts


def bag_name_from_path(path: Path) -> str:
    if path.is_dir():
        return safe_name(path.name)
    return safe_name(path.stem)


def default_config_paths() -> List[Path]:
    bringup = workspace_root() / "src" / "monolidar_25d_bringup" / "config"
    return [
        bringup / "lidar_imu_slam.yaml",
        bringup / "semantic_fusion.yaml",
        bringup / "semantic_memory.yaml",
        bringup / "yolo_detector.yaml",
        bringup / "eval.yaml",
    ]


def merged_config(ablation_path: Path, output_path: Path) -> Dict[str, Any]:
    merged: Dict[str, Any] = {}
    for default_path in default_config_paths():
        deep_merge(merged, load_yaml(default_path))
    deep_merge(merged, load_yaml(ablation_path))
    with output_path.open("w", encoding="utf-8") as stream:
        yaml.safe_dump(merged, stream, sort_keys=False)
    return merged


def write_status_metrics(path: Path, status: str, config_id: str, config_name: str, reason: str = "") -> None:
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=["status", "config_id", "config_name", "reason"])
        writer.writeheader()
        writer.writerow({
            "status": status,
            "config_id": config_id,
            "config_name": config_name,
            "reason": reason,
        })


def node_params(config: Dict[str, Any], node_name: str) -> Dict[str, Any]:
    node = config.get(node_name, {})
    if not isinstance(node, dict):
        return {}
    params = node.get("ros__parameters", {})
    return params if isinstance(params, dict) else {}


def detector_requires_yolo_model(params: Dict[str, Any]) -> bool:
    detector_mode = str(params.get("detector_mode", "none")).strip().lower()
    return detector_mode in {"yolo", "yolo_surface"} or bool_param(
        params.get("requires_yolo_model"), False)


def direct_observation_mode_requested(params: Dict[str, Any]) -> bool:
    output_mode = str(params.get("output_mode", "")).strip().lower()
    return output_mode in {"direct_observation", "direct_observations"} or bool_param(
        params.get("requires_direct_observation_mode"), False)


def capability_skip_reason(params: Dict[str, Any], config: Dict[str, Any]) -> str:
    if direct_observation_mode_requested(params):
        return (
            "Direct-observation evaluation is not implemented in this runner; "
            "the current evaluation path expects /semantic_objects from spatial memory."
        )

    if detector_requires_yolo_model(params):
        yolo_params = node_params(config, "yolo_detector_node")
        model_path = str(
            params.get("yolo_model_path", yolo_params.get("model_path", "")) or ""
        ).strip()
        if not model_path:
            return "YOLO detector requested but no model_path is configured."
        if resolve_optional_existing_path(model_path) is None:
            searched = "; ".join(str(candidate) for candidate in optional_path_candidates(model_path))
            return f"YOLO model required but missing: {model_path}. Searched: {searched}"

    return ""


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


def quote_command(args: Iterable[str]) -> str:
    return " ".join(shlex.quote(str(arg)) for arg in args)


def ros_shell_command(args: List[str]) -> List[str]:
    ros_setup = Path("/opt/ros/jazzy/setup.bash")
    ws_setup = workspace_root() / "install" / "setup.bash"
    command = (
        "set -euo pipefail; "
        f"source {shlex.quote(str(ros_setup))}; "
        f"if [ ! -f {shlex.quote(str(ws_setup))} ]; then "
        f"echo 'Missing workspace setup: {ws_setup}' >&2; exit 2; "
        "fi; "
        f"source {shlex.quote(str(ws_setup))}; "
        f"cd {shlex.quote(str(workspace_root()))}; "
        f"exec {quote_command(args)}"
    )
    return ["bash", "-lc", command]


def start_process(name: str, args: List[str], log_path: Path) -> subprocess.Popen:
    log_path.parent.mkdir(parents=True, exist_ok=True)
    log = log_path.open("a", encoding="utf-8")
    log.write(f"$ {quote_command(args)}\n")
    log.flush()
    proc = subprocess.Popen(
        ros_shell_command(args),
        cwd=str(workspace_root()),
        stdout=log,
        stderr=subprocess.STDOUT,
        text=True,
        preexec_fn=os.setsid,
    )
    setattr(proc, "_ablation_log", log)
    setattr(proc, "_ablation_name", name)
    return proc


def close_process_log(proc: subprocess.Popen) -> None:
    log = getattr(proc, "_ablation_log", None)
    if log is not None:
        try:
            if not log.closed:
                log.flush()
                log.close()
        except ValueError:
            pass


def terminate_process(proc: Optional[subprocess.Popen], *, sigint_grace_s: float = 8.0) -> str:
    if proc is None:
        return ""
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
                proc.wait(timeout=4.0)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(proc.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                proc.wait(timeout=4.0)
    code = proc.returncode
    close_process_log(proc)
    return "" if code is None else str(code)


def append_runner_log(log_dir: Path, message: str) -> None:
    log_dir.mkdir(parents=True, exist_ok=True)
    with (log_dir / "runner.log").open("a", encoding="utf-8") as stream:
        stream.write(message.rstrip() + "\n")


def exclude_topics(params: Dict[str, Any]) -> List[str]:
    topics = list(DEFAULT_EXCLUDE_TOPICS)
    if bool_param(params.get("exclude_recorded_detections"), False):
        topics.append("/detections")
    if bool_param(params.get("enable_slam"), False) or bool_param(params.get("exclude_recorded_odom"), False):
        topics.extend(["/odom", "/map"])
    extra = params.get("extra_exclude_topics", [])
    if isinstance(extra, list):
        topics.extend(str(topic) for topic in extra)
    return sorted(set(topics))


def run_config(
    *,
    ablation_path: Path,
    bag_path: Path,
    result_dir: Path,
    args: argparse.Namespace,
) -> RunResult:
    config_data = load_yaml(ablation_path)
    params = runner_params(config_data)
    config_id = str(params.get("config_id", ablation_path.stem.split("_", 1)[0]))
    config_name = safe_name(str(params.get("config_name", ablation_path.stem)))
    output_dir = result_dir / config_name
    log_dir = output_dir / "logs"
    metrics_csv = output_dir / "metrics.csv"
    output_dir.mkdir(parents=True, exist_ok=True)
    log_dir.mkdir(parents=True, exist_ok=True)

    resolved_config = output_dir / "resolved_params.yaml"
    resolved_data = merged_config(ablation_path, resolved_config)
    append_runner_log(log_dir, f"config_file={ablation_path}")
    append_runner_log(log_dir, f"resolved_params={resolved_config}")

    enabled = bool_param(params.get("enabled"), True)
    skip_reason = str(params.get("skip_reason", "") if params.get("skip_reason") is not None else "")
    if not enabled:
        reason = skip_reason or "Config is disabled."
        write_status_metrics(metrics_csv, "skipped", config_id, config_name, reason)
        append_runner_log(log_dir, f"skipped={reason}")
        return RunResult(config_id, config_name, "skipped", reason, metrics_csv, log_dir)

    capability_reason = capability_skip_reason(params, resolved_data)
    if capability_reason:
        write_status_metrics(metrics_csv, "skipped", config_id, config_name, capability_reason)
        append_runner_log(log_dir, f"skipped={capability_reason}")
        return RunResult(config_id, config_name, "skipped", capability_reason, metrics_csv, log_dir)

    if args.dry_run:
        write_status_metrics(metrics_csv, "dry_run", config_id, config_name, "dry run; no ROS processes started")
        append_runner_log(log_dir, "dry_run=true")
        return RunResult(config_id, config_name, "dry_run", "", metrics_csv, log_dir)

    detector_mode = str(params.get("detector_mode", "none"))
    enable_memory = "true" if bool_param(params.get("enable_memory"), True) else "false"
    enable_slam = bool_param(params.get("enable_slam"), False)
    world = str(params.get("world", args.world))

    start_time = time.monotonic()
    bag_proc: Optional[subprocess.Popen] = None
    slam_proc: Optional[subprocess.Popen] = None
    pipeline_proc: Optional[subprocess.Popen] = None
    eval_proc: Optional[subprocess.Popen] = None
    status = "completed"
    reason = ""
    bag_rc = ""
    slam_rc = ""
    pipeline_rc = ""
    eval_rc = ""

    try:
        bag_cmd = [
            "ros2",
            "bag",
            "play",
            str(bag_path),
            "--clock",
            "--delay",
            f"{args.start_delay_s:.3f}",
            "--disable-keyboard-controls",
        ]
        topics_to_exclude = exclude_topics(params)
        if topics_to_exclude:
            bag_cmd.extend(["--exclude-topics", *topics_to_exclude])

        slam_cmd = [
            "ros2",
            "run",
            "monolidar_25d_slam",
            "lidar_imu_slam_node",
            "--ros-args",
            "--params-file",
            str(resolved_config),
            "-p",
            "use_sim_time:=true",
        ]

        pipeline_cmd = [
            "ros2",
            "launch",
            "-n",
            "monolidar_25d_bringup",
            "semantic_pipeline.launch.py",
            "use_sim_time:=true",
            f"detector_mode:={detector_mode}",
            f"world:={world}",
            f"semantic_fusion_config:={resolved_config}",
            f"semantic_memory_config:={resolved_config}",
            f"yolo_detector_config:={resolved_config}",
            f"enable_memory:={enable_memory}",
        ]

        eval_cmd = [
            "ros2",
            "launch",
            "-n",
            "monolidar_25d_bringup",
            "eval.launch.py",
            "use_sim_time:=true",
            f"eval_config:={resolved_config}",
            f"output_csv:={metrics_csv}",
        ]

        append_runner_log(log_dir, f"bag_command={quote_command(bag_cmd)}")
        if enable_slam:
            append_runner_log(log_dir, f"slam_command={quote_command(slam_cmd)}")
        append_runner_log(log_dir, f"pipeline_command={quote_command(pipeline_cmd)}")
        append_runner_log(log_dir, f"eval_command={quote_command(eval_cmd)}")

        bag_proc = start_process("bag", bag_cmd, log_dir / "bag_play.log")
        time.sleep(min(0.5, max(0.0, args.start_delay_s * 0.25)))
        if enable_slam:
            slam_proc = start_process("slam", slam_cmd, log_dir / "slam.log")
        pipeline_proc = start_process("pipeline", pipeline_cmd, log_dir / "semantic_pipeline.log")
        eval_proc = start_process("eval", eval_cmd, log_dir / "evaluation.log")

        time.sleep(args.startup_check_s)
        early_failures = []
        for name, proc in (
            ("bag", bag_proc),
            ("slam", slam_proc),
            ("pipeline", pipeline_proc),
            ("eval", eval_proc),
        ):
            if proc is None:
                continue
            code = proc.poll()
            if code is not None and name != "bag":
                early_failures.append(f"{name} exited early with code {code}")
        if early_failures:
            status = "failed"
            reason = "; ".join(early_failures)
            append_runner_log(log_dir, reason)
            bag_rc = terminate_process(bag_proc)
            bag_proc = None
        else:
            try:
                if args.timeout_s > 0.0:
                    bag_proc.wait(timeout=args.timeout_s)
                else:
                    bag_proc.wait()
            except subprocess.TimeoutExpired:
                status = "timeout"
                reason = f"Bag playback exceeded timeout_s={args.timeout_s:.1f}"
                append_runner_log(log_dir, reason)
                bag_rc = terminate_process(bag_proc)
                bag_proc = None

            if bag_proc is not None:
                bag_rc = "" if bag_proc.returncode is None else str(bag_proc.returncode)
                if status == "completed" and bag_proc.returncode not in (0, None):
                    status = "failed"
                    reason = f"ros2 bag play exited with code {bag_proc.returncode}"
                    append_runner_log(log_dir, reason)

            time.sleep(args.settle_s)
            if status == "completed":
                late_failures = []
                for name, proc in (("slam", slam_proc), ("pipeline", pipeline_proc), ("eval", eval_proc)):
                    if proc is None:
                        continue
                    code = proc.poll() if proc is not None else None
                    if code not in (None, 0):
                        late_failures.append(f"{name} exited before shutdown with code {code}")
                if late_failures:
                    status = "failed"
                    reason = "; ".join(late_failures)
                    append_runner_log(log_dir, reason)
    finally:
        slam_rc = terminate_process(slam_proc)
        pipeline_rc = terminate_process(pipeline_proc)
        eval_rc = terminate_process(eval_proc)
        if bag_proc is not None and bag_proc.poll() is None:
            bag_rc = terminate_process(bag_proc)
        elif bag_proc is not None:
            close_process_log(bag_proc)

    elapsed = time.monotonic() - start_time
    metrics = latest_eval_metrics(metrics_csv)
    if status == "completed" and not metrics:
        status = "completed_no_metrics"
        reason = "Evaluation CSV contains no metric rows."
        append_runner_log(log_dir, reason)

    return RunResult(
        config_id,
        config_name,
        status,
        reason,
        metrics_csv,
        log_dir,
        elapsed_wall_s=elapsed,
        bag_returncode=bag_rc,
        slam_returncode=slam_rc,
        pipeline_returncode=pipeline_rc,
        eval_returncode=eval_rc,
        metrics=metrics,
    )


def summary_row(result: RunResult) -> Dict[str, str]:
    metrics = result.metrics or {}
    return {
        "config": result.config_name,
        "config_id": result.config_id,
        "config_name": result.config_name,
        "status": result.status,
        "metrics_path": str(result.metrics_csv),
        "metrics_csv": str(result.metrics_csv),
        "skip_reason": result.skip_reason,
        "log_dir": str(result.log_dir),
        "elapsed_wall_s": f"{result.elapsed_wall_s:.3f}" if result.elapsed_wall_s else "",
        "bag_returncode": result.bag_returncode,
        "slam_returncode": result.slam_returncode,
        "pipeline_returncode": result.pipeline_returncode,
        "eval_returncode": result.eval_returncode,
        "latest_pose_error_m": metrics.get("latest_pose_error_m", ""),
        "latest_yaw_error_rad": metrics.get("latest_yaw_error_rad", ""),
        "rmse_pos_m": metrics.get("rmse_pos_m", ""),
        "rmse_yaw_rad": metrics.get("rmse_yaw_rad", ""),
        "object_xy_error_m": metrics.get("mean_object_error_m", ""),
        "rmse_object_error_m": metrics.get("rmse_object_error_m", ""),
        "height_error_m": metrics.get("mean_height_error_m", ""),
        "rmse_height_error_m": metrics.get("rmse_height_error_m", ""),
        "semantic_precision": metrics.get("precision", ""),
        "semantic_recall": metrics.get("recall", ""),
        "semantic_f1": metrics.get("f1", ""),
        "semantic_objects_available": metrics.get("semantic_objects_available", ""),
        "semantic_observations_available": metrics.get("semantic_observations_available", ""),
        "gt_objects_available": metrics.get("gt_objects_available", ""),
        "gt_robot_available": metrics.get("gt_robot_available", ""),
        "memory_object_count": metrics.get("semantic_object_count", ""),
        "repeated_observation_spatial_std_m": metrics.get("mean_observation_spatial_std_m", ""),
        "repeated_observation_height_std_m": metrics.get("mean_observation_height_std_m", ""),
        "semantic_objects_lag_s": metrics.get("semantic_objects_lag_s", ""),
        "semantic_objects_rate_hz": metrics.get("semantic_objects_rate_hz", ""),
        "semantic_observations_rate_hz": metrics.get("semantic_observations_rate_hz", ""),
        "fusion_sync_count": metrics.get("fusion_sync_count", ""),
        "fusion_sync_q_t_latest": metrics.get("fusion_sync_q_t_latest", ""),
        "fusion_sync_q_t_mean": metrics.get("fusion_sync_q_t_mean", ""),
        "fusion_sync_q_t_min": metrics.get("fusion_sync_q_t_min", ""),
        "fusion_sync_time_offset_s": metrics.get("fusion_sync_time_offset_s", ""),
        "artificial_detection_delay_s": metrics.get("artificial_detection_delay_s", ""),
    }


def write_summary(path: Path, results: List[RunResult]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=SUMMARY_FIELDS)
        writer.writeheader()
        for result in results:
            writer.writerow(summary_row(result))


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Run semantic 2.5D ablation configs over the same rosbag."
    )
    parser.add_argument("--bag", required=True, help="Rosbag path. Relative paths also resolve under ros2_ws/.")
    parser.add_argument(
        "--configs",
        default="monolidar_25d_bringup/config/ablation",
        help="A config YAML or directory. Package-relative paths resolve under ros2_ws/src/.",
    )
    parser.add_argument(
        "--results-dir",
        default=str(repo_root() / "results" / "ablation"),
        help="Root output directory for ablation results.",
    )
    parser.add_argument("--world", default="height_test", help="World name passed to detector configs when needed.")
    parser.add_argument("--timeout-s", type=float, default=600.0, help="Maximum wall time per config. <=0 disables.")
    parser.add_argument("--start-delay-s", type=float, default=2.0, help="ros2 bag play delay before publishing.")
    parser.add_argument("--startup-check-s", type=float, default=1.0, help="Early process failure check delay.")
    parser.add_argument("--settle-s", type=float, default=2.0, help="Metric settling time after bag playback ends.")
    parser.add_argument("--dry-run", action="store_true", help="Resolve configs and write summary without launching ROS.")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    try:
        bag_path = resolve_existing_path(args.bag, kind="bag")
        configs_path = resolve_existing_path(args.configs, kind="configs")
    except FileNotFoundError as exc:
        print(str(exc), file=sys.stderr)
        return 2

    results_root = Path(args.results_dir).expanduser()
    if not results_root.is_absolute():
        results_root = (Path.cwd() / results_root).resolve()
    bag_result_dir = results_root / bag_name_from_path(bag_path)
    summary_csv = bag_result_dir / "summary.csv"

    results: List[RunResult] = []
    for ablation_path in config_files(configs_path):
        result = run_config(
            ablation_path=ablation_path,
            bag_path=bag_path,
            result_dir=bag_result_dir,
            args=args,
        )
        results.append(result)
        write_summary(summary_csv, results)
        print(f"{result.config_name}: {result.status}")

    print(f"summary_csv={summary_csv}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
