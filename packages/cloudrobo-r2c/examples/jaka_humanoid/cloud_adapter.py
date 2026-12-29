#!/usr/bin/env python3
"""JAKA humanoid cloud adapter: record current EEF pose and verify small moves.

This example acts as the cloud side of the R2C link.  On the first observation
it records the current left/right end-effector poses (the "current" pose), then
drives a short, closed-loop sequence:

    current/open -> forward/close -> current/open -> backward/close -> current/open

"Forward/backward" is a small offset along the robot base X axis.  The sequence
is observation-driven: each state advances only after the previous final target
has been observed (or after a bounded timeout), and every command is interpolated
from the latest observed left/right EEF pose toward that state's final target
under linear and angular speed limits.  The final target always returns to the
recorded pose with both grippers open.

Usage (on the robot host):
    .venv/bin/python packages/cloudrobo-r2c/examples/jaka_humanoid/cloud_adapter.py \
        --project-id r2c --device-id local
"""

from __future__ import annotations

import argparse
import json
import logging
import math
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

logger = logging.getLogger(__name__)

ADAPTER_NAME = "JakaHumanoidCloudAdapter"
DEFAULT_PROJECT_ID = "r2c"
DEFAULT_DEVICE_ID = "local"
DEFAULT_CLIENT_ID = "jaka-humanoid-cloud-adapter"

EEF_NAMES = ("left_ee", "right_ee")
GRIPPER_NAMES = ("left_gripper", "right_gripper")
DEFAULT_DELTA_M = 0.01
DEFAULT_OPEN = 80.0
DEFAULT_CLOSE = 0.0
GRIPPER_MAX_MM = 80.0
DEFAULT_LINEAR_SPEED_M_S = 0.05
DEFAULT_ANGULAR_SPEED_RAD_S = 0.3
DEFAULT_PUBLISH_INTERVAL_S = 0.5
POSITION_TOLERANCE_M = 0.004
GRIPPER_TOLERANCE = 5.0
STEP_TIMEOUT_S = 20.0


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="JAKA humanoid cloud adapter: record current EEF pose and verify +/-X moves with gripper open/close"
    )
    parser.add_argument("--project-id", default=DEFAULT_PROJECT_ID)
    parser.add_argument("--device-id", default=DEFAULT_DEVICE_ID)
    parser.add_argument("--client-id", default=DEFAULT_CLIENT_ID)
    parser.add_argument("--endpoint", default="tcp/127.0.0.1:7447")
    parser.add_argument("--delta-m", type=float, default=DEFAULT_DELTA_M, help="X offset in metres")
    parser.add_argument("--open", type=float, default=DEFAULT_OPEN, help="gripper open value in mm (0..80)")
    parser.add_argument("--close", type=float, default=DEFAULT_CLOSE, help="gripper close value in mm (0..80)")
    parser.add_argument("--linear-speed", type=float, default=DEFAULT_LINEAR_SPEED_M_S, help="max translation speed in m/s")
    parser.add_argument("--angular-speed", type=float, default=DEFAULT_ANGULAR_SPEED_RAD_S, help="max rotation speed in rad/s")
    parser.add_argument("--publish-interval", type=float, default=DEFAULT_PUBLISH_INTERVAL_S, help="seconds between interpolated commands")
    parser.add_argument("--step-timeout", type=float, default=STEP_TIMEOUT_S)
    parser.add_argument(
        "--snapshot",
        default="jaka_humanoid_current_pose.json",
        help="write the recorded current pose here (empty string disables)",
    )
    return parser.parse_args()


def _eef_by_name(observation: Any) -> Dict[str, List[float]]:
    names = list(observation.end_effector_poses.names)
    poses = observation.end_effector_poses.pose
    result = {str(name): [float(v) for v in pose] for name, pose in zip(names, poses)}
    missing = [name for name in EEF_NAMES if name not in result]
    if missing:
        raise ValueError(f"observation missing end-effector poses: {missing}")
    return result


def _grippers_by_name(observation: Any) -> Dict[str, float]:
    names = list(observation.end_effector_states.names)
    values = observation.end_effector_states.position
    result = {str(name): float(v) for name, v in zip(names, values)}
    missing = [name for name in GRIPPER_NAMES if name not in result]
    if missing:
        raise ValueError(f"observation missing gripper states: {missing}")
    return result


def _build_action(
    poses: Dict[str, Sequence[float]],
    grippers: Dict[str, float],
    *,
    chunk_size: int = 1,
) -> Any:
    from cloudrobo_r2c.common.models import Actions

    now_ms = int(time.time() * 1000)
    payload: Dict[str, Any] = {
        "timestamp": now_ms,
        "chunk_size": chunk_size,
        "joint_states": {"names": [], "position": [], "velocity": [], "torque": []},
        "end_effector_poses": {
            name: {"pose": [list(poses[name]) for _ in range(chunk_size)]}
            for name in EEF_NAMES
        },
        "end_effector_states": {
            "names": list(GRIPPER_NAMES),
            "position": [
                [float(grippers[name]) for name in GRIPPER_NAMES]
                for _ in range(chunk_size)
            ],
        },
        "localization": {"odom_pose": [], "map_pose": []},
    }
    return Actions.from_dict(payload)


def _pose_reached(
    observed: Dict[str, List[float]],
    target: Dict[str, Sequence[float]],
) -> bool:
    for name in EEF_NAMES:
        actual = observed[name]
        expected = target[name]
        if len(actual) < 3 or len(expected) < 3:
            return False
        distance = sum((float(a) - float(e)) ** 2 for a, e in zip(actual[:3], expected[:3])) ** 0.5
        if distance > POSITION_TOLERANCE_M:
            return False
    return True


def _grippers_reached(
    observed: Dict[str, float],
    target: float,
) -> bool:
    return all(abs(float(observed[name]) - float(target)) <= GRIPPER_TOLERANCE for name in GRIPPER_NAMES)


def _offset_pose(pose: Sequence[float], delta: float) -> List[float]:
    out = [float(v) for v in pose]
    out[0] += float(delta)
    return out


def _quat_normalize(quat: Sequence[float]) -> List[float]:
    values = [float(v) for v in quat]
    norm = sum(v * v for v in values) ** 0.5
    if norm <= 1e-12:
        return [0.0, 0.0, 0.0, 1.0]
    return [v / norm for v in values]


def _quat_slerp(start: Sequence[float], end: Sequence[float], fraction: float) -> List[float]:
    q0 = _quat_normalize(start)
    q1 = _quat_normalize(end)
    dot = sum(a * b for a, b in zip(q0, q1))
    if dot < 0.0:
        q1 = [-v for v in q1]
        dot = -dot
    dot = max(-1.0, min(1.0, dot))
    if dot > 0.9995:
        blended = [a + fraction * (b - a) for a, b in zip(q0, q1)]
        return _quat_normalize(blended)
    theta = math.acos(dot)
    sin_theta = math.sin(theta)
    scale0 = math.sin((1.0 - fraction) * theta) / sin_theta
    scale1 = math.sin(fraction * theta) / sin_theta
    return [scale0 * a + scale1 * b for a, b in zip(q0, q1)]


def _interpolate_pose(
    current: Sequence[float],
    target: Sequence[float],
    *,
    max_linear_step: float,
    max_angular_step: float,
) -> List[float]:
    """Return one rate-limited pose step from ``current`` toward ``target``."""
    if len(current) < 7 or len(target) < 7:
        raise ValueError("pose interpolation requires 7D xyz-quat poses")
    linear_delta = [float(b) - float(a) for a, b in zip(current[:3], target[:3])]
    linear_distance = sum(v * v for v in linear_delta) ** 0.5
    linear_fraction = 1.0 if linear_distance <= 1e-12 else min(1.0, max_linear_step / linear_distance)

    q0 = _quat_normalize(current[3:7])
    q1 = _quat_normalize(target[3:7])
    dot = abs(sum(a * b for a, b in zip(q0, q1)))
    angle = 2.0 * math.acos(max(-1.0, min(1.0, dot)))
    angular_fraction = 1.0 if angle <= 1e-12 else min(1.0, max_angular_step / angle)
    fraction = min(linear_fraction, angular_fraction)
    position = [float(a) + fraction * float(d) for a, d in zip(current[:3], linear_delta)]
    quat = _quat_slerp(current[3:7], target[3:7], fraction)
    return position + quat


def run(args: argparse.Namespace) -> int:
    from cloudrobo_r2c import ClientConfig, R2CClient

    if args.delta_m <= 0.0:
        raise ValueError("--delta-m must be positive")
    if args.linear_speed <= 0.0 or args.angular_speed <= 0.0:
        raise ValueError("--linear-speed and --angular-speed must be positive")
    if args.publish_interval <= 0.0:
        raise ValueError("--publish-interval must be positive")
    clipped_open = max(0.0, min(GRIPPER_MAX_MM, args.open))
    clipped_close = max(0.0, min(GRIPPER_MAX_MM, args.close))
    if clipped_open != args.open or clipped_close != args.close:
        logger.warning(
            "[%s] clipping gripper values to 0..%.0f mm (open=%.2f, close=%.2f)",
            ADAPTER_NAME,
            GRIPPER_MAX_MM,
            clipped_open,
            clipped_close,
        )
    args.open = clipped_open
    args.close = clipped_close

    config = ClientConfig(
        project_id=args.project_id,
        device_id=args.device_id,
        client_id=args.client_id,
        endpoint_role="connect",
        endpoints=[args.endpoint],
        mode="peer",
    )
    client = R2CClient.connect(config)
    logger.info(
        "[%s] connected project=%s device=%s client=%s",
        ADAPTER_NAME,
        args.project_id,
        args.device_id,
        args.client_id,
    )

    baseline: Optional[Dict[str, List[float]]] = None
    latest_poses: Optional[Dict[str, List[float]]] = None
    sequence: List[Tuple[str, Dict[str, List[float]], float]] = []
    state_index = 0
    last_publish = 0.0
    state_started = time.monotonic()
    done = False
    failed: Optional[str] = None

    def publish_current_target() -> None:
        nonlocal last_publish
        if not sequence:
            return
        label, target_pose, gripper = sequence[state_index]
        source_pose = latest_poses if latest_poses is not None else target_pose
        max_linear_step = args.linear_speed * args.publish_interval
        max_angular_step = args.angular_speed * args.publish_interval
        command_pose = {
            name: _interpolate_pose(
                source_pose[name],
                target_pose[name],
                max_linear_step=max_linear_step,
                max_angular_step=max_angular_step,
            )
            for name in EEF_NAMES
        }
        action = _build_action(
            command_pose,
            {name: gripper for name in GRIPPER_NAMES},
        )
        client.publish_actions(action)
        last_publish = time.monotonic()
        logger.info(
            "[%s] publish interpolated state=%d/%d label=%s gripper=%.2f "
            "command_left=%s command_right=%s target_left=%s target_right=%s",
            ADAPTER_NAME,
            state_index + 1,
            len(sequence),
            label,
            gripper,
            [round(v, 4) for v in command_pose["left_ee"][:3]],
            [round(v, 4) for v in command_pose["right_ee"][:3]],
            [round(v, 4) for v in target_pose["left_ee"][:3]],
            [round(v, 4) for v in target_pose["right_ee"][:3]],
        )

    def on_observation(observation: Any) -> None:
        nonlocal baseline, latest_poses, sequence, state_index, state_started, done, failed
        if done:
            return
        try:
            observed_poses = _eef_by_name(observation)
            observed_grippers = _grippers_by_name(observation)
        except Exception as exc:
            logger.warning("[%s] observation missing fields: %s", ADAPTER_NAME, exc)
            return
        latest_poses = {name: list(observed_poses[name]) for name in EEF_NAMES}

        if baseline is None:
            baseline = {name: list(observed_poses[name]) for name in EEF_NAMES}
            current = baseline
            forward = {name: _offset_pose(current[name], args.delta_m) for name in EEF_NAMES}
            backward = {name: _offset_pose(current[name], -args.delta_m) for name in EEF_NAMES}
            sequence = [
                ("current", current, args.open),
                ("forward", forward, args.close),
                ("current", current, args.open),
                ("backward", backward, args.close),
                ("current", current, args.open),
            ]
            logger.info(
                "[%s] recorded current pose: left=%s right=%s grippers=%s",
                ADAPTER_NAME,
                [round(v, 6) for v in current["left_ee"]],
                [round(v, 6) for v in current["right_ee"]],
                observed_grippers,
            )
            if args.snapshot:
                snapshot = {
                    "recorded_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
                    "eef": current,
                    "grippers": observed_grippers,
                }
                try:
                    with open(args.snapshot, "w", encoding="utf-8") as fh:
                        json.dump(snapshot, fh, ensure_ascii=False, indent=2)
                    logger.info("[%s] wrote pose snapshot: %s", ADAPTER_NAME, args.snapshot)
                except Exception as exc:
                    logger.warning("[%s] snapshot write failed: %s", ADAPTER_NAME, exc)
            state_started = time.monotonic()
            publish_current_target()
            return

        label, target_pose, target_gripper = sequence[state_index]
        if _pose_reached(observed_poses, target_pose) and _grippers_reached(observed_grippers, target_gripper):
            logger.info(
                "[%s] reached state=%d/%d label=%s gripper=%.2f",
                ADAPTER_NAME,
                state_index + 1,
                len(sequence),
                label,
                target_gripper,
            )
            state_index += 1
            if state_index >= len(sequence):
                done = True
                logger.info("[%s] verification sequence complete; final pose is current/open", ADAPTER_NAME)
                return
            state_started = time.monotonic()
            publish_current_target()
            return

        now = time.monotonic()
        if now - state_started > args.step_timeout:
            failed = f"timeout at state {state_index + 1}/{len(sequence)} ({label})"
            logger.error("[%s] %s", ADAPTER_NAME, failed)
            # Best-effort recovery: return to the recorded current pose, open.
            if sequence:
                try:
                    recovery = _build_action(
                        sequence[0][1],
                        {name: args.open for name in GRIPPER_NAMES},
                    )
                    client.publish_actions(recovery)
                except Exception:
                    logger.warning("[%s] recovery publish failed", ADAPTER_NAME, exc_info=True)
            done = True
            return
        if now - last_publish >= args.publish_interval:
            publish_current_target()

    client.subscribe_observations(on_observation, target_device_id=args.device_id, decode_images=False)
    logger.info("[%s] subscribed observations; waiting for first frame", ADAPTER_NAME)
    try:
        deadline = time.monotonic() + args.step_timeout * (5 + 1)
        while not done and time.monotonic() < deadline:
            time.sleep(0.1)
    except KeyboardInterrupt:
        logger.info("[%s] interrupted; returning to current/open", ADAPTER_NAME)
        if sequence:
            try:
                client.publish_actions(
                    _build_action(sequence[0][1], {name: args.open for name in GRIPPER_NAMES})
                )
                time.sleep(1.0)
            except Exception:
                logger.warning("[%s] recovery publish failed", ADAPTER_NAME, exc_info=True)
    finally:
        client.close()
    if failed:
        logger.error("[%s] failed: %s", ADAPTER_NAME, failed)
        return 1
    return 0


def main() -> None:
    logging.basicConfig(level=logging.INFO, format="%(asctime)s [%(levelname)s] %(name)s: %(message)s")
    raise SystemExit(run(_parse_args()))


if __name__ == "__main__":
    main()
