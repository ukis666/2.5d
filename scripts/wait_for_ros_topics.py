#!/usr/bin/env python3
"""Wait for ROS 2 topics and optionally require one message from each.

This helper intentionally uses the ROS 2 CLI so it can check arbitrary message
types without linking against project packages directly. Source the ROS 2 and
workspace setup files before running it.
"""

from __future__ import annotations

import argparse
import subprocess
import sys
import time
from typing import Iterable


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Wait for ROS 2 topic discovery and optional first messages."
    )
    parser.add_argument(
        "--topic",
        action="append",
        default=[],
        help="Topic that must exist. May be repeated.",
    )
    parser.add_argument(
        "--message-topic",
        action="append",
        default=[],
        help="Topic that must produce one message. May be repeated.",
    )
    parser.add_argument(
        "--timeout-sec",
        type=float,
        default=30.0,
        help="Wall-clock timeout for topic discovery.",
    )
    parser.add_argument(
        "--message-timeout-sec",
        type=float,
        default=5.0,
        help="Per-topic timeout for waiting on one message.",
    )
    parser.add_argument(
        "--poll-sec",
        type=float,
        default=0.5,
        help="Topic discovery polling interval.",
    )
    parser.add_argument(
        "--print-messages",
        action="store_true",
        help="Print the truncated message payload captured from ros2 topic echo.",
    )
    return parser.parse_args()


def unique_in_order(values: Iterable[str]) -> list[str]:
    result: list[str] = []
    seen: set[str] = set()
    for value in values:
        if value not in seen:
            result.append(value)
            seen.add(value)
    return result


def ros2_topic_list() -> set[str]:
    completed = subprocess.run(
        ["ros2", "topic", "list"],
        check=False,
        capture_output=True,
        text=True,
        timeout=8.0,
    )
    if completed.returncode != 0:
        stderr = completed.stderr.strip()
        raise RuntimeError(f"ros2 topic list failed: {stderr or completed.returncode}")
    return {line.strip() for line in completed.stdout.splitlines() if line.strip()}


def wait_for_topics(topics: list[str], timeout_sec: float, poll_sec: float) -> bool:
    if not topics:
        return True

    deadline = time.monotonic() + timeout_sec
    missing = set(topics)
    last_error = ""

    while time.monotonic() <= deadline:
        try:
            available = ros2_topic_list()
            missing = {topic for topic in topics if topic not in available}
            if not missing:
                for topic in topics:
                    print(f"[ok] topic exists: {topic}", flush=True)
                return True
        except (OSError, RuntimeError, subprocess.TimeoutExpired) as exc:
            last_error = str(exc)

        missing_label = ", ".join(sorted(missing))
        if missing_label:
            print(f"[wait] missing topics: {missing_label}", flush=True)
        elif last_error:
            print(f"[wait] topic discovery error: {last_error}", flush=True)
        time.sleep(max(0.1, poll_sec))

    for topic in topics:
        status = "missing" if topic in missing else "ok"
        print(f"[{status}] topic exists: {topic}", flush=True)
    if last_error:
        print(f"[error] last topic discovery error: {last_error}", flush=True)
    return False


def wait_for_message(topic: str, timeout_sec: float, print_message: bool) -> bool:
    command = [
        "ros2",
        "topic",
        "echo",
        "--once",
        "--timeout",
        f"{timeout_sec:.3f}",
        "--qos-reliability",
        "best_available",
        "--qos-durability",
        "best_available",
        "--truncate-length",
        "80",
        "--no-arr",
        topic,
    ]
    completed = subprocess.run(
        command,
        check=False,
        capture_output=True,
        text=True,
        timeout=timeout_sec + 10.0,
    )
    if completed.returncode == 0:
        print(f"[ok] message received: {topic}", flush=True)
        if print_message:
            print(completed.stdout.rstrip(), flush=True)
        return True

    stderr = completed.stderr.strip()
    stdout = completed.stdout.strip()
    detail = stderr or stdout or f"exit code {completed.returncode}"
    print(f"[missing] message received: {topic} ({detail})", flush=True)
    return False


def main() -> int:
    args = parse_args()
    topics = unique_in_order(args.topic + args.message_topic)
    message_topics = unique_in_order(args.message_topic)

    if not topics:
        print("[error] no --topic or --message-topic arguments supplied", file=sys.stderr)
        return 2

    topics_ok = wait_for_topics(topics, args.timeout_sec, args.poll_sec)
    if not topics_ok:
        return 1

    messages_ok = True
    for topic in message_topics:
        if not wait_for_message(topic, args.message_timeout_sec, args.print_messages):
            messages_ok = False

    return 0 if messages_ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
