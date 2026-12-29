#!/usr/bin/env python3
"""JAKA humanoid cloud adapter: send a 30-step arm chunk on each new observation.

The adapter acts as the cloud side of the R2C link.  It reads three recorded
poses (group 1, group 2, group 3), keeps only the 14 left/right arm joints, and
loops:

    group1 -> group2 -> group3 -> group1 -> ...

Head/waist joints are intentionally not sent; the hardware adapter also keeps
body control disabled unless ``hardware.config.body_control_enabled`` is true.

The R2C client keeps ``runtime.publish_hz: 15`` and consumes one queued action
step per loop tick.  A chunk of 30 action steps therefore takes 2 seconds
(30 steps / 15 Hz) to consume.  Publication is event-driven, not on a fixed
timer: a new observation triggers one chunk, and the next chunk waits for the
previous target to be observed within ``--tolerance`` rad and then for a fresh
observation event.  This backpressure prevents observations that arrive faster
than chunk consumption from filling the robot-side queue.  Within each chunk
the 14 arm joints are linearly interpolated from the latest observed pose to
the next recorded pose; the last point is exactly that recorded pose.

Usage (on the robot host, from the repository root)::

    .venv/bin/python packages/cloudrobo-r2c/examples/jaka_humanoid/cloud_adapter.py \
        --r2c-publish-hz 15 --chunk-size 30 \
        --pose-files jaka_pose_group1.json jaka_pose_group2.json jaka_group3_joints.json
"""

from __future__ import annotations

import argparse
import json
import logging
import math
import threading
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence

logger = logging.getLogger(__name__)

ADAPTER_NAME = "JakaHumanoidCloudAdapter"
DEFAULT_PROJECT_ID = "r2c"
DEFAULT_DEVICE_ID = "local"
DEFAULT_CLIENT_ID = "jaka-humanoid-cloud-adapter"

JOINT_NAMES: List[str] = [
    "left_arm_j1",
    "left_arm_j2",
    "left_arm_j3",
    "left_arm_j4",
    "left_arm_j5",
    "left_arm_j6",
    "left_arm_j7",
    "right_arm_j1",
    "right_arm_j2",
    "right_arm_j3",
    "right_arm_j4",
    "right_arm_j5",
    "right_arm_j6",
    "right_arm_j7",
]

DEFAULT_POSE_FILES = (
    "jaka_pose_group1.json",
    "jaka_pose_group2.json",
    "jaka_group3_joints.json",
)
DEFAULT_R2C_PUBLISH_HZ = 15.0
DEFAULT_CHUNK_SIZE = 30
DEFAULT_MAX_JOINT_SPEED_RAD_S = 0.3
DEFAULT_TOLERANCE_RAD = 0.01
DEFAULT_REACH_TIMEOUT_S = 15.0


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "JAKA humanoid cloud adapter: loop through recorded joint poses, "
            "sending one 30-step chunk per new observation event (r2c loop 15 Hz)"
        )
    )
    parser.add_argument("--project-id", default=DEFAULT_PROJECT_ID)
    parser.add_argument("--device-id", default=DEFAULT_DEVICE_ID)
    parser.add_argument("--client-id", default=DEFAULT_CLIENT_ID)
    parser.add_argument(
        "--endpoint",
        default=None,
        help="optional Zenoh endpoint (default: ClientConfig's default endpoint)",
    )
    parser.add_argument(
        "--pose-files",
        nargs="+",
        default=list(DEFAULT_POSE_FILES),
        help="three or more recorded pose JSON files to visit in order, looping",
    )
    parser.add_argument(
        "--r2c-publish-hz",
        type=float,
        default=DEFAULT_R2C_PUBLISH_HZ,
        help="robot-side R2C loop rate in Hz (default 15); must match runtime.publish_hz",
    )
    parser.add_argument(
        "--chunk-size",
        type=int,
        default=DEFAULT_CHUNK_SIZE,
        help="action steps per chunk (default 30)",
    )
    parser.add_argument(
        "--max-joint-speed",
        type=float,
        default=DEFAULT_MAX_JOINT_SPEED_RAD_S,
        help=(
            "max average joint speed allowed to reach the next recorded pose in "
            "one chunk in rad/s (default 0.3)"
        ),
    )
    parser.add_argument(
        "--tolerance",
        type=float,
        default=DEFAULT_TOLERANCE_RAD,
        help="max absolute joint error in rad considered reached (default 0.01)",
    )
    parser.add_argument(
        "--reach-timeout",
        type=float,
        default=DEFAULT_REACH_TIMEOUT_S,
        help="seconds to wait for feedback after a chunk before aborting (default 15)",
    )
    parser.add_argument(
        "--max-cycles",
        type=int,
        default=0,
        help="stop after this many complete pose cycles (0 = loop forever)",
    )
    return parser.parse_args()


def _load_pose_file(path: str) -> List[float]:
    """Load the left/right arm joints from one recorded pose."""
    doc = json.loads(Path(path).read_text(encoding="utf-8-sig"))
    joint_states = doc.get("joint_states")
    if not isinstance(joint_states, dict):
        raise ValueError(f"{path}: missing joint_states object")
    names = [str(name) for name in joint_states.get("names", [])]
    raw_positions = joint_states.get("position", [])
    if len(names) != len(raw_positions):
        raise ValueError(f"{path}: joint names/positions length mismatch")
    by_name = dict(zip(names, raw_positions))
    missing = [name for name in JOINT_NAMES if name not in by_name]
    if missing:
        raise ValueError(f"{path}: missing arm joints: {missing}")
    positions = [float(by_name[name]) for name in JOINT_NAMES]
    if not all(math.isfinite(value) for value in positions):
        raise ValueError(f"{path}: joint positions contain non-finite values")
    if not all(abs(value) < 10.0 for value in positions):
        raise ValueError(f"{path}: joint positions look implausible")
    return positions


def _joint_vector(observation: Any) -> List[float]:
    """Extract joint feedback in JOINT_NAMES order from an R2C observation."""
    names = [str(name) for name in observation.joint_states.names]
    positions = [float(value) for value in observation.joint_states.position]
    if len(names) != len(positions):
        raise ValueError(
            f"joint name/value length mismatch: {len(names)} vs {len(positions)}"
        )
    by_name = dict(zip(names, positions))
    missing = [name for name in JOINT_NAMES if name not in by_name]
    if missing:
        raise ValueError(f"observation missing joints: {missing}")
    return [by_name[name] for name in JOINT_NAMES]


def _max_abs_diff(left: Sequence[float], right: Sequence[float]) -> float:
    if len(left) != len(right):
        raise ValueError(f"joint vector length mismatch: {len(left)} vs {len(right)}")
    return max(abs(float(a) - float(b)) for a, b in zip(left, right))


def _interpolate_joint_chunk(
    start: Sequence[float],
    target: Sequence[float],
    chunk_size: int,
) -> List[List[float]]:
    """Return ``chunk_size`` linear joint points ending exactly at ``target``."""
    if chunk_size < 1:
        raise ValueError("chunk_size must be positive")
    initial = [float(value) for value in start]
    goal = [float(value) for value in target]
    if len(initial) != len(JOINT_NAMES) or len(goal) != len(JOINT_NAMES):
        raise ValueError(f"joint vectors must contain {len(JOINT_NAMES)} values")
    steps: List[List[float]] = []
    for index in range(1, chunk_size + 1):
        fraction = index / chunk_size
        point = [
            value + (goal_value - value) * fraction
            for value, goal_value in zip(initial, goal)
        ]
        steps.append(point)
    steps[-1] = list(goal)
    return steps


def _build_joint_action(steps: Sequence[Sequence[float]]) -> Any:
    from cloudrobo_r2c.common.models import Actions

    payload: Dict[str, Any] = {
        "timestamp": int(time.time() * 1000),
        "chunk_size": len(steps),
        "joint_states": {
            "names": list(JOINT_NAMES),
            "position": [list(point) for point in steps],
            "velocity": [],
            "torque": [],
        },
        "localization": {"odom_pose": [], "map_pose": []},
    }
    return Actions.from_dict(payload)


def run(args: argparse.Namespace) -> int:
    from cloudrobo_r2c import ClientConfig, R2CClient

    if args.r2c_publish_hz <= 0.0:
        raise ValueError("--r2c-publish-hz must be positive")
    if args.chunk_size <= 0:
        raise ValueError("--chunk-size must be positive")
    if args.max_joint_speed <= 0.0:
        raise ValueError("--max-joint-speed must be positive")
    if args.tolerance <= 0.0:
        raise ValueError("--tolerance must be positive")
    if args.reach_timeout <= 0.0:
        raise ValueError("--reach-timeout must be positive")
    if args.max_cycles < 0:
        raise ValueError("--max-cycles must be >= 0")
    if len(args.pose_files) < 2:
        raise ValueError("--pose-files must contain at least two poses")

    chunk_duration = args.chunk_size / args.r2c_publish_hz

    poses = [_load_pose_file(path) for path in args.pose_files]
    pose_labels = [Path(path).stem for path in args.pose_files]

    config_kwargs: Dict[str, Any] = {
        "project_id": args.project_id,
        "device_id": args.device_id,
        "client_id": args.client_id,
    }
    if args.endpoint:
        config_kwargs.update(
            {
                "endpoint_role": "connect",
                "endpoints": [args.endpoint],
                "mode": "peer",
            }
        )
    config = ClientConfig(**config_kwargs)
    client = R2CClient.connect(config)
    logger.info(
        "[%s] connected project=%s device=%s client=%s",
        ADAPTER_NAME,
        args.project_id,
        args.device_id,
        args.client_id,
    )
    logger.info(
        "[%s] r2c_publish_hz=%.3f chunk_size=%d chunk_duration=%.3fs "
        "trigger=new_observation max_joint_speed=%.3f rad/s tolerance=%.4f rad "
        "reach_timeout=%.1fs targets=%s",
        ADAPTER_NAME,
        args.r2c_publish_hz,
        args.chunk_size,
        chunk_duration,
        args.max_joint_speed,
        args.tolerance,
        args.reach_timeout,
        pose_labels,
    )

    state_lock = threading.Lock()
    latest_joints: List[float] | None = None
    observation_count = 0

    def on_observation(observation: Any) -> None:
        nonlocal latest_joints, observation_count
        try:
            joints = _joint_vector(observation)
        except Exception as exc:
            logger.warning("[%s] invalid joint observation: %s", ADAPTER_NAME, exc)
            return
        with state_lock:
            latest_joints = joints
            observation_count += 1

    client.subscribe_observations(
        on_observation, target_device_id=args.device_id, decode_images=False
    )
    logger.info("[%s] subscribed observations; waiting for first frame", ADAPTER_NAME)

    target_index = 0
    completed_cycles = 0
    failure: Optional[str] = None
    exit_code = 0
    required_obs_count = 1
    event_wait_started = time.monotonic()

    try:
        while True:
            with state_lock:
                observed = list(latest_joints) if latest_joints is not None else None
                obs_count = observation_count
            if observed is None or obs_count < required_obs_count:
                if time.monotonic() - event_wait_started > args.reach_timeout:
                    if required_obs_count <= 1:
                        failure = "timeout waiting for the first joint observation"
                    else:
                        failure = (
                            "timeout waiting for a new observation event after "
                            f"obs#{required_obs_count - 1}"
                        )
                    exit_code = 1
                    break
                time.sleep(0.01)
                continue

            target = poses[target_index]
            target_label = pose_labels[target_index]
            start_error = _max_abs_diff(observed, target)
            required_speed = start_error / chunk_duration
            if required_speed > args.max_joint_speed + 1e-9:
                failure = (
                    f"target={target_label} needs average joint speed "
                    f"{required_speed:.4f} rad/s over {chunk_duration:.3f}s, "
                    f"exceeding --max-joint-speed={args.max_joint_speed:.3f} rad/s"
                )
                logger.error("[%s] %s", ADAPTER_NAME, failure)
                exit_code = 1
                break

            steps = _interpolate_joint_chunk(observed, target, args.chunk_size)
            action = _build_joint_action(steps)
            publish_started = time.monotonic()
            client.publish_actions(action)
            logger.info(
                "[%s] published chunk=%d target=%s (last action=%s) "
                "start_error=%.4f rad required_speed=%.4f rad/s obs#%d joints=%d names=%s",
                ADAPTER_NAME,
                len(steps),
                target_label,
                target_label,
                start_error,
                required_speed,
                obs_count,
                len(JOINT_NAMES),
                ",".join(JOINT_NAMES),
            )

            deadline = publish_started + args.reach_timeout
            observed_error = start_error
            while True:
                with state_lock:
                    observed = list(latest_joints) if latest_joints is not None else None
                    obs_count = observation_count
                if observed is not None:
                    observed_error = _max_abs_diff(observed, target)
                    if observed_error <= args.tolerance:
                        logger.info(
                            "[%s] reached target=%s max_error=%.4f rad after %.3fs; "
                            "next=%s",
                            ADAPTER_NAME,
                            target_label,
                            observed_error,
                            time.monotonic() - publish_started,
                            pose_labels[(target_index + 1) % len(poses)],
                        )
                        break
                if time.monotonic() >= deadline:
                    failure = (
                        f"timeout waiting for target={target_label} to be reached "
                        f"(max observed error {observed_error:.4f} rad)"
                    )
                    logger.error("[%s] %s", ADAPTER_NAME, failure)
                    exit_code = 1
                    break
                time.sleep(0.01)
            if failure:
                break

            # The next chunk is triggered only by a fresh observation after the
            # previous target was observed.  This is event-driven and keeps at
            # most one 30-step chunk in flight even if observations arrive
            # faster than the R2C loop can consume it.
            required_obs_count = obs_count + 1
            event_wait_started = time.monotonic()

            if target_index == len(poses) - 1:
                completed_cycles += 1
                logger.info(
                    "[%s] completed pose cycle %d", ADAPTER_NAME, completed_cycles
                )
                if args.max_cycles and completed_cycles >= args.max_cycles:
                    logger.info(
                        "[%s] reached --max-cycles=%d; stopping at %s",
                        ADAPTER_NAME,
                        args.max_cycles,
                        target_label,
                    )
                    break
            target_index = (target_index + 1) % len(poses)
    except KeyboardInterrupt:
        logger.info("[%s] interrupted; stopping publication", ADAPTER_NAME)
    finally:
        client.close()

    if failure:
        logger.error("[%s] failed: %s", ADAPTER_NAME, failure)
    return exit_code


def main() -> None:
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
    )
    raise SystemExit(run(_parse_args()))


if __name__ == "__main__":
    main()
