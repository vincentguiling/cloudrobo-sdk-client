#!/usr/bin/env python3
"""JAKA Kargo (k10_R) R2C hardware adapter on top of the a5090 hardware bridge.

Topology (everything runs on the robot host inside one ROS 2 domain)::

    robohub Driver (jaka_rlt_driver_node)     owns the JAKA SDK / EDG servo stream
        /left_arm/joint_states  /right_arm/joint_states      JointState, rad, joint_1..joint_7
        /left_arm/cur_tcp_pose  /right_arm/cur_tcp_pose      JointState, [x, y, z (mm), qw, qx, qy, qz]
        ^ /rlt_driver/{left,right}_joint_command
    hil_bridge (policy_only)                  arbitration + freshness gate + servo bootstrap
        /rlt/jaka/policy_command              JointState, 16 values, stamped from the ROS clock
        /jaka/control_owner                   std_msgs/String, latched: policy | human | fault | initializing
    jaka_kargo_adapter (this module)          R2C edge hardware adapter

The adapter never talks to the JAKA SDK itself.  ``send_action`` queues one 16-dimension
target on ``/rlt/jaka/policy_command``:

    [left_joint_1 .. left_joint_7, left_gripper, right_joint_1 .. right_joint_7, right_gripper]

``hil_bridge`` forwards a command only while the control owner is ``policy`` and only
if its header stamp is strictly newer than the previous command, not in the future
(<= now + 20 ms) and not older than the control lease (0.30 s).  The stamp is therefore
taken from the ROS clock right before publishing and kept strictly monotonic.

Smoothing is done by the robohub Driver (``jaka_rlt_driver_node``), not here: its policy
joint buffer runs at ``interpolation_frequency`` (500 Hz, see the launch file) and, for
timestamps beyond the newest keyframe, extrapolates linearly from the last two keyframes
for at most ``interpolation_max_extrapolation_time`` seconds.  The bridge only accepts
stamps within 20 ms of the clock, so the adapter publishes one keyframe per cloud step
(15 Hz) stamped "now" and lets the Driver's servo tick continue the motion between
keyframes.
That requires the Driver to be started with ``interpolation_max_extrapolation_time``
larger than one cloud step (see ``launch/jaka_kargo_rlt_driver.launch.py``, default
0.1 s); with the Driver default of 0.0 the buffer holds the newest target between steps.

Two guards keep the Driver's linear extrapolation well behaved:
* after ``hold_after_s`` without a new action the adapter publishes one hold frame with
  the last commanded target, so the Driver slope becomes zero instead of extrapolating
  past the end of a motion;
* a keyframe is never published less than half a cloud step after the previous one;
  actions that arrive too close together are coalesced and published by the pacing
  thread once the minimum interval has elapsed.

Observations mirror the conventions of the former ``jaka_humanoid`` adapter so the
``configurable`` translator mappings stay the same: joint positions in rad, end-effector
poses as ``[x, y, z (m), qx, qy, qz, qw]``, images as BGR ``uint8`` arrays that are
undistorted here (``camera_intrinsics`` reports ``model: already_rectified``).
"""

from __future__ import annotations

import logging
import math
import sys
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Mapping, Optional, Sequence, Tuple

import numpy as np
from cloudrobo_r2c.core.interfaces import ICameraFrameSource, IRobotHardwareAdapter

logger = logging.getLogger(__name__)

ADAPTER_NAME = "JakaKargoAdapter"

ARM_JOINT_COUNT = 7
ACTION_DIM = 16
LEFT_JOINT_NAMES: Tuple[str, ...] = tuple(f"left_arm_j{i}" for i in range(1, ARM_JOINT_COUNT + 1))
RIGHT_JOINT_NAMES: Tuple[str, ...] = tuple(f"right_arm_j{i}" for i in range(1, ARM_JOINT_COUNT + 1))
JOINT_NAMES: Tuple[str, ...] = LEFT_JOINT_NAMES + RIGHT_JOINT_NAMES
ACTION_NAMES: Tuple[str, ...] = (
    tuple(f"left_joint_{i}" for i in range(1, ARM_JOINT_COUNT + 1))
    + ("left_gripper",)
    + tuple(f"right_joint_{i}" for i in range(1, ARM_JOINT_COUNT + 1))
    + ("right_gripper",)
)
LEFT_GRIPPER_INDEX = ARM_JOINT_COUNT
RIGHT_GRIPPER_INDEX = ACTION_DIM - 1
END_EFFECTOR_NAMES: Tuple[str, ...] = ("left_ee", "right_ee")

# The bridge rejects stamps further than 20 ms in the future and older than its 0.30 s lease.
BRIDGE_MAX_FUTURE_S = 0.020
BRIDGE_LEASE_S = 0.30

DEFAULT_TOPICS: Dict[str, str] = {
    "left_joint_states": "/left_arm/joint_states",
    "right_joint_states": "/right_arm/joint_states",
    "left_tcp_pose": "/left_arm/cur_tcp_pose",
    "right_tcp_pose": "/right_arm/cur_tcp_pose",
    "control_owner": "/jaka/control_owner",
    "policy_command": "/rlt/jaka/policy_command",
}

DEFAULT_FEEDBACK_TIMEOUT_S = 1.0
DEFAULT_CONNECT_TIMEOUT_S = 5.0
DEFAULT_CAMERA_FIRST_FRAME_TIMEOUT_S = 3.0
WARN_THROTTLE_S = 5.0

# One keyframe per cloud step; the robohub Driver's policy buffer interpolates
# and extrapolates between them (see the module docstring).
DEFAULT_ACTION_RATE_HZ = 15.0
# Publish a hold frame (last target repeated) after this much idle time so the Driver's
# extrapolation slope drops to zero.  Must stay above one cloud step (66.7 ms at 15 Hz)
# with margin for scheduling jitter, and below 2 steps so a pause is caught quickly.
DEFAULT_HOLD_AFTER_S = 0.075
MIN_HOLD_AFTER_S = 0.02
MAX_HOLD_AFTER_S = 1.0
# Keyframes closer together than this fraction of a cloud step are coalesced, which
# bounds the slope the Driver can extrapolate from two closely spaced keyframes.
MIN_FRAME_INTERVAL_FACTOR = 0.5
PUBLISH_CHECK_PERIOD_S = 0.005
# Driver's policy buffer tick (``interpolation_frequency`` parameter of jaka_rlt_driver_node),
# as started by launch/jaka_kargo_rlt_driver.launch.py.  Logged only.
DEFAULT_DRIVER_INTERPOLATION_HZ = 500.0


def _parse_float_in_range(value: Any, label: str, default: float, minimum: float, maximum: float) -> float:
    if value is None:
        return default
    try:
        number = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{label} must be a number, got {value!r}") from exc
    if not math.isfinite(number) or not minimum <= number <= maximum:
        raise ValueError(f"{label} must be within [{minimum:g}, {maximum:g}], got {value!r}")
    return number


def _parse_bool(value: Any, label: str, default: bool = False) -> bool:
    if value is None:
        return default
    if isinstance(value, bool):
        return value
    if isinstance(value, (int, float)):
        return bool(value)
    if isinstance(value, str):
        normalized = value.strip().lower()
        if normalized in ("1", "true", "yes", "on", "y"):
            return True
        if normalized in ("0", "false", "no", "off", "n"):
            return False
    raise ValueError(f"{label} must be a boolean, got {value!r}")


def _parse_positive_float(value: Any, label: str, default: float) -> float:
    if value is None:
        return default
    try:
        number = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{label} must be a positive number, got {value!r}") from exc
    if not math.isfinite(number) or number <= 0.0:
        raise ValueError(f"{label} must be a positive number, got {value!r}")
    return number


def _parse_topics(raw: Any) -> Dict[str, str]:
    topics = dict(DEFAULT_TOPICS)
    if raw is None:
        return topics
    if not isinstance(raw, Mapping):
        raise ValueError("topics must be a mapping of topic key -> ROS 2 topic name")
    for key, value in raw.items():
        if key not in DEFAULT_TOPICS:
            raise ValueError(f"unknown topic key {key!r}; expected one of {sorted(DEFAULT_TOPICS)}")
        if not isinstance(value, str) or not value.strip():
            raise ValueError(f"topics.{key} must be a non-empty ROS 2 topic name")
        topics[key] = value.strip()
    return topics


def _tcp_to_pose(values: Sequence[float]) -> List[float]:
    """Driver TCP ``[x, y, z (mm), qw, qx, qy, qz]`` -> R2C ``[x, y, z (m), qx, qy, qz, qw]``."""
    x, y, z, qw, qx, qy, qz = (float(value) for value in values[:7])
    return [x / 1000.0, y / 1000.0, z / 1000.0, qx, qy, qz, qw]


def _joint_target(command: Mapping[str, Any], key: str) -> Optional[List[float]]:
    raw = command.get(key)
    if raw is None:
        return None
    try:
        values = [float(value) for value in raw]
    except (TypeError, ValueError):
        return None
    if len(values) != ARM_JOINT_COUNT or not all(math.isfinite(value) for value in values):
        return None
    return values


def _gripper_target(value: Any) -> float:
    if value is None:
        return 0.0
    try:
        number = float(value)
    except (TypeError, ValueError):
        return 0.0
    return number if math.isfinite(number) else 0.0


def _build_policy_command(command: Mapping[str, Any], enable_gripper: bool) -> Optional[Tuple[float, ...]]:
    """Build the 16-value bridge action or ``None`` when the command is not usable."""
    left = _joint_target(command, "left_joints")
    right = _joint_target(command, "right_joints")
    if left is None or right is None:
        return None
    left_gripper = _gripper_target(command.get("left_gripper")) if enable_gripper else 0.0
    right_gripper = _gripper_target(command.get("right_gripper")) if enable_gripper else 0.0
    return tuple(left) + (left_gripper,) + tuple(right) + (right_gripper,)


def _compose_stamp(now_ns: int, last_stamp_ns: int) -> int:
    """Strictly increasing stamp inside the bridge acceptance window; raises when impossible."""
    stamp_ns = now_ns if now_ns > last_stamp_ns else last_stamp_ns + 1
    if stamp_ns > now_ns + int(BRIDGE_MAX_FUTURE_S * 1e9):
        raise RuntimeError(
            f"ROS clock went backwards by more than {BRIDGE_MAX_FUTURE_S * 1e3:.0f} ms; "
            "cannot allocate a policy command stamp the bridge would accept"
        )
    return stamp_ns


# --------------------------------------------------------------------------------------
# Cameras (undistortion happens here so the cloud only sees rectified images)
# --------------------------------------------------------------------------------------

_CAMERA_CALIBRATION_MODELS: Dict[str, Tuple[int, ...]] = {
    "rational_polynomial": (8,),
    "inverse_brown_conrady": (4, 5, 8),
    "brown_conrady": (4, 5, 8),
    "plumb_bob": (4, 5, 8),
}
_CAMERA_INTRINSICS_KEYS = {"head": "high", "left": "left_wrist", "right": "right_wrist"}
_CAMERA_LABELS = tuple(_CAMERA_INTRINSICS_KEYS)


@dataclass(frozen=True)
class _CameraSpec:
    name: str
    serial: str
    source: Any
    width: int
    height: int
    fps: int
    k: np.ndarray
    distortion: np.ndarray
    model: str


def _positive_int(raw: Any, label: str) -> int:
    if isinstance(raw, bool):
        raise ValueError(f"{label} must be a positive integer, got {raw!r}")
    try:
        number = int(raw)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{label} must be a positive integer, got {raw!r}") from exc
    if number <= 0:
        raise ValueError(f"{label} must be a positive integer, got {raw!r}")
    return number


def _parse_camera_spec(name: str, raw: Any) -> _CameraSpec:
    if not isinstance(raw, Mapping):
        raise ValueError(f"cameras.{name} must be a mapping")
    width = _positive_int(raw.get("width"), f"cameras.{name}.width")
    height = _positive_int(raw.get("height"), f"cameras.{name}.height")
    fps = _positive_int(raw.get("fps"), f"cameras.{name}.fps")
    serial = str(raw.get("serial") or "").strip()
    source = raw.get("source")
    if source is not None and not isinstance(source, (int, str)):
        raise ValueError(f"cameras.{name}.source must be an OpenCV index or path")
    if source is not None and str(source).strip() == "":
        source = None
    if not serial and source is None:
        raise ValueError(f"cameras.{name} needs either 'source' or 'serial'")

    calibration = raw.get("calibration")
    if not isinstance(calibration, Mapping):
        raise ValueError(f"cameras.{name}.calibration must be a mapping")
    try:
        k = np.asarray(calibration.get("K"), dtype=np.float64).reshape(3, 3)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"cameras.{name}.calibration.K must be a 3x3 matrix") from exc
    if not np.all(np.isfinite(k)):
        raise ValueError(f"cameras.{name}.calibration.K contains non-finite values")

    model = str(calibration.get("model") or "plumb_bob").strip()
    if model not in _CAMERA_CALIBRATION_MODELS:
        raise ValueError(
            f"cameras.{name}.calibration.model must be one of {sorted(_CAMERA_CALIBRATION_MODELS)}, got {model!r}"
        )
    expected_sizes = _CAMERA_CALIBRATION_MODELS[model]
    try:
        distortion = np.asarray(calibration.get("distortion") or [], dtype=np.float64).reshape(-1)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"cameras.{name}.calibration.distortion must be a flat sequence") from exc
    if distortion.size not in expected_sizes or not np.all(np.isfinite(distortion)):
        raise ValueError(
            f"cameras.{name}.calibration.distortion must hold one of {expected_sizes} finite values "
            f"for model {model!r}, got {distortion.size}"
        )
    return _CameraSpec(
        name=name,
        serial=serial,
        source=source,
        width=width,
        height=height,
        fps=fps,
        k=k,
        distortion=distortion,
        model=model,
    )


def _parse_cameras(raw: Any) -> Dict[str, _CameraSpec]:
    if not isinstance(raw, Mapping) or not raw:
        raise ValueError("cameras must be a non-empty mapping when camera_enabled is true")
    specs: Dict[str, _CameraSpec] = {}
    for name, value in raw.items():
        if name not in _CAMERA_INTRINSICS_KEYS:
            raise ValueError(f"unknown camera {name!r}; expected one of {list(_CAMERA_INTRINSICS_KEYS)}")
        specs[name] = _parse_camera_spec(name, value)
    return specs


def _camera_intrinsics_from_specs(specs: Mapping[str, _CameraSpec]) -> Dict[str, Any]:
    intrinsics: Dict[str, Any] = {}
    for name, spec in specs.items():
        key = _CAMERA_INTRINSICS_KEYS[name]
        intrinsics[key] = {
            "K": spec.k.copy(),
            "hw": np.asarray([spec.height, spec.width], dtype=np.int32),
            "model": "already_rectified",
            "distortion": np.zeros(0, dtype=np.float64),
            "provenance": f"jaka_kargo {name} camera ({spec.model}); rectified by the edge adapter",
        }
    return intrinsics


def _resolve_camera_source(spec: _CameraSpec, *, by_id_dir: Optional[Path] = None) -> Any:
    """Resolve an explicit index/path, or a Linux serial under ``/dev/v4l/by-id``."""
    if spec.source is not None and str(spec.source).strip() != "":
        if isinstance(spec.source, int):
            return spec.source
        text = str(spec.source).strip()
        try:
            return int(text)
        except ValueError:
            return text
    if not spec.serial:
        raise ValueError(f"camera {spec.name!r} requires 'source' or 'serial'")
    if not sys.platform.startswith("linux"):
        raise RuntimeError(
            f"camera {spec.name!r}: automatic serial lookup is only supported on Linux; "
            f"set cameras.{spec.name}.source explicitly (serial {spec.serial!r})"
        )
    directory = by_id_dir if by_id_dir is not None else Path("/dev/v4l/by-id")
    matches = sorted(directory.glob(f"*{spec.serial}*")) if directory.is_dir() else []
    if not matches:
        raise RuntimeError(
            f"camera {spec.name!r}: no /dev/v4l/by-id entry matches serial {spec.serial!r}; "
            "set cameras.<name>.source explicitly"
        )
    # Multi-interface devices expose video-index0 (capture) and video-index1 (metadata).
    preferred = [candidate for candidate in matches if "video-index0" in candidate.name] or matches
    return str(preferred[0].resolve())


def _load_cv2() -> Any:
    try:
        import cv2  # runtime dependency on the robot host only
    except ImportError as exc:
        raise RuntimeError(
            "camera_enabled is true but OpenCV (cv2) is not importable; install opencv-python "
            "or the apt package python3-opencv on the robot host"
        ) from exc
    return cv2


class _OpenCVCamera:
    """Single USB camera producing undistorted BGR frames in a background thread."""

    def __init__(self, spec: _CameraSpec) -> None:
        self._spec = spec
        self._cv2 = _load_cv2()
        self._cap: Any = None
        self._map1: Any = None
        self._map2: Any = None
        self._thread: Optional[threading.Thread] = None
        self._stop_event = threading.Event()
        self._lock = threading.Lock()
        self._latest_frame: Optional[np.ndarray] = None
        self._latest_timestamp = 0.0
        self._last_error_log = 0.0
        self.source = _resolve_camera_source(spec)

    @property
    def name(self) -> str:
        return self._spec.name

    def start(self) -> None:
        cv2 = self._cv2
        self._cap = cv2.VideoCapture(self.source)
        if not self._cap.isOpened():
            raise RuntimeError(f"camera {self.name!r}: cannot open {self.source!r}")
        self._cap.set(cv2.CAP_PROP_FRAME_WIDTH, self._spec.width)
        self._cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self._spec.height)
        self._cap.set(cv2.CAP_PROP_FPS, self._spec.fps)
        self._map1, self._map2 = cv2.initUndistortRectifyMap(
            self._spec.k, self._spec.distortion, None, self._spec.k, (self._spec.width, self._spec.height), cv2.CV_16SC2
        )
        self._thread = threading.Thread(target=self._capture_loop, name=f"JakaKargoCamera-{self.name}", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop_event.set()
        thread, self._thread = self._thread, None
        if thread is not None and thread.is_alive():
            thread.join(timeout=2.0)
        cap, self._cap = self._cap, None
        if cap is not None:
            cap.release()

    def _rectify_frame(self, frame: np.ndarray) -> np.ndarray:
        cv2 = self._cv2
        if frame.shape[1] != self._spec.width or frame.shape[0] != self._spec.height:
            frame = cv2.resize(frame, (self._spec.width, self._spec.height), interpolation=cv2.INTER_AREA)
        return cv2.remap(frame, self._map1, self._map2, interpolation=cv2.INTER_LINEAR)

    def wait_first_frame(self, timeout: float = DEFAULT_CAMERA_FIRST_FRAME_TIMEOUT_S) -> bool:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.get_latest_timestamp() > 0.0:
                return True
            time.sleep(0.01)
        return False

    def get_latest_frame(self) -> Optional[np.ndarray]:
        with self._lock:
            return None if self._latest_frame is None else self._latest_frame.copy()

    def get_latest_timestamp(self) -> float:
        with self._lock:
            return self._latest_timestamp

    def _capture_loop(self) -> None:
        while not self._stop_event.is_set():
            cap = self._cap
            if cap is None:
                return
            ok, frame = cap.read()
            if not ok or frame is None:
                self._log_capture_error("no frame")
                time.sleep(0.05)
                continue
            rectified = self._rectify_frame(frame)
            with self._lock:
                self._latest_frame = rectified
                self._latest_timestamp = time.monotonic()

    def _log_capture_error(self, reason: str) -> None:
        now = time.monotonic()
        if now - self._last_error_log >= WARN_THROTTLE_S:
            self._last_error_log = now
            logger.warning("[%s] camera %r (%s): %s", ADAPTER_NAME, self.name, self.source, reason)


# --------------------------------------------------------------------------------------
# Adapter
# --------------------------------------------------------------------------------------


@dataclass(frozen=True)
class JakaKargoAdapterConfig:
    dry_run: bool = True
    feedback_timeout_s: float = DEFAULT_FEEDBACK_TIMEOUT_S
    connect_timeout_s: float = DEFAULT_CONNECT_TIMEOUT_S
    camera_first_frame_timeout_s: float = DEFAULT_CAMERA_FIRST_FRAME_TIMEOUT_S
    enable_gripper: bool = False
    camera_enabled: bool = False
    cameras: Dict[str, _CameraSpec] = field(default_factory=dict)
    topics: Dict[str, str] = field(default_factory=lambda: dict(DEFAULT_TOPICS))
    action_rate_hz: float = DEFAULT_ACTION_RATE_HZ
    hold_after_s: float = DEFAULT_HOLD_AFTER_S

    @property
    def action_step_s(self) -> float:
        return 1.0 / self.action_rate_hz

    @property
    def min_frame_interval_s(self) -> float:
        return self.action_step_s * MIN_FRAME_INTERVAL_FACTOR


def _parse_config(config: Mapping[str, Any]) -> JakaKargoAdapterConfig:
    if config is None:
        config = {}
    if not isinstance(config, Mapping):
        raise ValueError("jaka_kargo adapter config must be a mapping")
    camera_enabled = _parse_bool(config.get("camera_enabled"), "camera_enabled")
    cameras = _parse_cameras(config.get("cameras")) if camera_enabled else {}
    action_rate_hz = _parse_positive_float(config.get("action_rate_hz"), "action_rate_hz", DEFAULT_ACTION_RATE_HZ)
    hold_after_s = _parse_float_in_range(
        config.get("hold_after_s"), "hold_after_s", DEFAULT_HOLD_AFTER_S, MIN_HOLD_AFTER_S, MAX_HOLD_AFTER_S
    )
    if hold_after_s <= 1.0 / action_rate_hz:
        # A hold frame equal to the last target would otherwise be published between two
        # regular cloud steps and reset the Driver's extrapolation slope every step.
        raise ValueError(
            f"hold_after_s must be greater than one action step ({1.0 / action_rate_hz:.4f} s "
            f"at action_rate_hz={action_rate_hz:g}), got {hold_after_s!r}"
        )
    return JakaKargoAdapterConfig(
        dry_run=_parse_bool(config.get("dry_run"), "dry_run", default=True),
        feedback_timeout_s=_parse_positive_float(
            config.get("feedback_timeout_s"), "feedback_timeout_s", DEFAULT_FEEDBACK_TIMEOUT_S
        ),
        connect_timeout_s=_parse_positive_float(
            config.get("connect_timeout_s"), "connect_timeout_s", DEFAULT_CONNECT_TIMEOUT_S
        ),
        camera_first_frame_timeout_s=_parse_positive_float(
            config.get("camera_first_frame_timeout_s"),
            "camera_first_frame_timeout_s",
            DEFAULT_CAMERA_FIRST_FRAME_TIMEOUT_S,
        ),
        enable_gripper=_parse_bool(config.get("enable_gripper"), "enable_gripper"),
        camera_enabled=camera_enabled,
        cameras=cameras,
        topics=_parse_topics(config.get("topics")),
        action_rate_hz=action_rate_hz,
        hold_after_s=hold_after_s,
    )


_ROS2: Optional[Dict[str, Any]] = None


def _load_ros2() -> Dict[str, Any]:
    """Import rclpy lazily so the module stays importable on hosts without ROS 2."""
    global _ROS2
    if _ROS2 is not None:
        return _ROS2
    try:
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
        from sensor_msgs.msg import JointState
        from std_msgs.msg import String
    except ImportError as exc:
        raise RuntimeError(
            "jaka_kargo adapter needs a sourced ROS 2 environment (rclpy, sensor_msgs, std_msgs). "
            "Source /opt/ros/humble/setup.bash and the k10_R install/setup.bash before starting "
            "the r2c client."
        ) from exc
    _ROS2 = {
        "rclpy": rclpy,
        "SingleThreadedExecutor": SingleThreadedExecutor,
        "QoSProfile": QoSProfile,
        "QoSReliabilityPolicy": QoSReliabilityPolicy,
        "QoSDurabilityPolicy": QoSDurabilityPolicy,
        "JointState": JointState,
        "String": String,
    }
    return _ROS2


class JakaKargoHardwareAdapter(IRobotHardwareAdapter, ICameraFrameSource):
    """R2C hardware adapter that drives the k10_R stack through ``hil_bridge``."""

    def __init__(self, config: Mapping[str, Any]) -> None:
        self._config = _parse_config(config)
        self._lock = threading.RLock()
        self._node: Any = None
        self._executor: Any = None
        self._rclpy: Any = None
        self._spin_thread: Optional[threading.Thread] = None
        self._owns_rclpy = False
        self._policy_publisher: Any = None
        self._joints: Dict[str, Optional[Tuple[Tuple[float, ...], float]]] = {"left": None, "right": None}
        self._tcp: Dict[str, Optional[Tuple[Tuple[float, ...], float]]] = {"left": None, "right": None}
        self._control_owner: Optional[str] = None
        self._last_stamp_ns = 0
        self._send_count = 0
        self._warn_times: Dict[str, float] = {}
        self._cameras: Dict[str, _OpenCVCamera] = {}
        self._camera_intrinsics: Dict[str, Any] = {}
        self._connected = False
        # Keyframe pacing state: ``send_action`` hands one target per cloud step to the
        # bridge; ``_pending_targets`` holds an action that arrived too soon after the
        # previous keyframe and is published by the pacing thread once the minimum
        # interval has elapsed.  ``_commanded`` is the last target published.
        self._clock = time.monotonic
        self._publish_mutex = threading.Lock()
        self._pending_targets: Optional[Tuple[float, ...]] = None
        self._commanded: Optional[Tuple[float, ...]] = None
        self._last_action_time = 0.0
        self._last_publish_time = 0.0
        self._hold_sent = False
        self._hold_frames = 0
        self._publish_thread: Optional[threading.Thread] = None
        self._publish_stop = threading.Event()

    # -- lifecycle -------------------------------------------------------------------

    def connect(self) -> None:
        if self._connected:
            return
        ros = _load_ros2()
        rclpy = ros["rclpy"]
        self._owns_rclpy = not rclpy.ok()
        if self._owns_rclpy:
            rclpy.init(args=None)
        try:
            self._rclpy = rclpy
            node = rclpy.create_node("jaka_kargo_adapter")
            self._node = node
            topics = self._config.topics
            self._policy_publisher = node.create_publisher(ros["JointState"], topics["policy_command"], 10)
            node.create_subscription(
                ros["JointState"], topics["left_joint_states"], lambda msg: self._on_joint_states("left", msg), 10
            )
            node.create_subscription(
                ros["JointState"], topics["right_joint_states"], lambda msg: self._on_joint_states("right", msg), 10
            )
            node.create_subscription(
                ros["JointState"], topics["left_tcp_pose"], lambda msg: self._on_tcp_pose("left", msg), 10
            )
            node.create_subscription(
                ros["JointState"], topics["right_tcp_pose"], lambda msg: self._on_tcp_pose("right", msg), 10
            )
            latched = ros["QoSProfile"](
                depth=1,
                reliability=ros["QoSReliabilityPolicy"].RELIABLE,
                durability=ros["QoSDurabilityPolicy"].TRANSIENT_LOCAL,
            )
            node.create_subscription(ros["String"], topics["control_owner"], self._on_control_owner, latched)

            executor = ros["SingleThreadedExecutor"]()
            executor.add_node(node)
            self._executor = executor
            self._spin_thread = threading.Thread(target=self._spin_loop, name="jaka-kargo-ros2", daemon=True)
            self._spin_thread.start()

            if self._config.camera_enabled:
                self._start_cameras()

            deadline = time.monotonic() + self._config.connect_timeout_s
            while time.monotonic() < deadline:
                with self._lock:
                    ready = self._joints["left"] is not None and self._joints["right"] is not None
                if ready:
                    break
                time.sleep(0.02)
            else:
                raise RuntimeError(
                    "no arm joint feedback within connect_timeout_s="
                    f"{self._config.connect_timeout_s:.1f}s on "
                    f"{self._config.topics['left_joint_states']} / {self._config.topics['right_joint_states']}; "
                    "check that the robohub driver and hil_bridge run in the same ROS domain/RMW "
                    "(ROS_DOMAIN_ID, RMW_IMPLEMENTATION, CYCLONEDDS_URI)"
                )
            self._connected = True
            if not self._config.dry_run:
                self._start_pacing()
            logger.info(
                "[%s] connected: joints=%s/%s tcp=%s/%s policy_command=%s owner=%s dry_run=%s cameras=%s "
                "publishing=%s",
                ADAPTER_NAME,
                topics["left_joint_states"],
                topics["right_joint_states"],
                topics["left_tcp_pose"],
                topics["right_tcp_pose"],
                topics["policy_command"],
                self._control_owner or "unknown",
                self._config.dry_run,
                sorted(self._cameras) or "disabled",
                self._describe_publishing(),
            )
        except Exception:
            self._teardown()
            raise

    def _describe_publishing(self) -> str:
        if self._config.dry_run:
            return "idle (dry_run)"
        return (
            f"{self._config.action_rate_hz:g} Hz keyframes to the bridge "
            f"(Driver {DEFAULT_DRIVER_INTERPOLATION_HZ:g} Hz interpolation), "
            f"hold frame after {self._config.hold_after_s * 1e3:.0f} ms idle"
        )

    def _start_pacing(self) -> None:
        if self._publish_thread is not None:
            return
        self._publish_stop.clear()
        with self._lock:
            self._pending_targets = None
            self._commanded = None
            self._last_action_time = 0.0
            self._last_publish_time = 0.0
            self._hold_sent = False
            self._hold_frames = 0
        thread = threading.Thread(target=self._pacing_loop, name="jaka-kargo-pacing", daemon=True)
        self._publish_thread = thread
        thread.start()

    def _stop_pacing(self) -> None:
        thread, self._publish_thread = self._publish_thread, None
        self._publish_stop.set()
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=2.0)
        with self._lock:
            self._pending_targets = None

    def disconnect(self) -> None:
        self._teardown()
        logger.info("[%s] disconnected", ADAPTER_NAME)

    def is_connected(self) -> bool:
        return self._connected

    def _teardown(self) -> None:
        self._connected = False
        self._stop_pacing()
        for camera in self._cameras.values():
            try:
                camera.stop()
            except Exception:  # pragma: no cover - defensive
                logger.debug("[%s] camera %r stop failed", ADAPTER_NAME, camera.name, exc_info=True)
        self._cameras.clear()
        self._camera_intrinsics = {}
        executor, self._executor = self._executor, None
        node, self._node = self._node, None
        self._policy_publisher = None
        if executor is not None:
            try:
                executor.shutdown()
            except Exception:  # pragma: no cover - defensive
                logger.debug("[%s] executor shutdown failed", ADAPTER_NAME, exc_info=True)
        if node is not None:
            try:
                node.destroy_node()
            except Exception:  # pragma: no cover - defensive
                logger.debug("[%s] node destroy failed", ADAPTER_NAME, exc_info=True)
        thread, self._spin_thread = self._spin_thread, None
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=2.0)
        rclpy, self._rclpy = self._rclpy, None
        if rclpy is not None and self._owns_rclpy and rclpy.ok():
            try:
                rclpy.shutdown()
            except Exception:  # pragma: no cover - defensive
                logger.debug("[%s] rclpy shutdown failed", ADAPTER_NAME, exc_info=True)
        self._owns_rclpy = False

    def _spin_loop(self) -> None:
        executor = self._executor
        if executor is None:
            return
        try:
            executor.spin()
        except Exception:
            if self._connected:
                logger.exception("[%s] ROS 2 executor stopped unexpectedly", ADAPTER_NAME)

    # -- cameras ---------------------------------------------------------------------

    def _start_cameras(self) -> None:
        for name, spec in self._config.cameras.items():
            camera = _OpenCVCamera(spec)
            camera.start()
            self._cameras[name] = camera
            if not camera.wait_first_frame(self._config.camera_first_frame_timeout_s):
                raise RuntimeError(
                    f"camera {name!r} ({camera.source}) delivered no frame within "
                    f"{self._config.camera_first_frame_timeout_s:.1f}s"
                )
        self._camera_intrinsics = _camera_intrinsics_from_specs(self._config.cameras)
        logger.info(
            "[%s] cameras online: %s",
            ADAPTER_NAME,
            {name: camera.source for name, camera in self._cameras.items()},
        )

    def get_latest_frame(self, camera_id: str) -> Optional[np.ndarray]:
        camera = self._cameras.get(camera_id)
        return None if camera is None else camera.get_latest_frame()

    def get_latest_timestamp(self, camera_id: str) -> float:
        camera = self._cameras.get(camera_id)
        return 0.0 if camera is None else camera.get_latest_timestamp()

    # -- ROS callbacks ---------------------------------------------------------------

    def _on_joint_states(self, side: str, msg: Any) -> None:
        positions = tuple(float(value) for value in msg.position)
        if len(positions) != ARM_JOINT_COUNT or not all(math.isfinite(value) for value in positions):
            self._warn_throttled(
                f"joints-{side}", "ignoring malformed %s arm joint feedback (%d values)", side, len(positions)
            )
            return
        with self._lock:
            self._joints[side] = (positions, time.monotonic())

    def _on_tcp_pose(self, side: str, msg: Any) -> None:
        values = tuple(float(value) for value in msg.position)
        if len(values) != 7 or not all(math.isfinite(value) for value in values):
            self._warn_throttled(f"tcp-{side}", "ignoring malformed %s arm tcp feedback (%d values)", side, len(values))
            return
        with self._lock:
            self._tcp[side] = (values, time.monotonic())

    def _on_control_owner(self, msg: Any) -> None:
        with self._lock:
            self._control_owner = str(msg.data)

    def _warn_throttled(self, key: str, message: str, *args: Any) -> None:
        now = time.monotonic()
        with self._lock:
            last = self._warn_times.get(key, 0.0)
            if now - last < WARN_THROTTLE_S:
                return
            self._warn_times[key] = now
        logger.warning("[%s] " + message, ADAPTER_NAME, *args)

    # -- observation -----------------------------------------------------------------

    def get_observation(self) -> Mapping[str, Any]:
        now = time.monotonic()
        timeout = self._config.feedback_timeout_s
        with self._lock:
            left = self._joints["left"]
            right = self._joints["right"]
            left_tcp = self._tcp["left"]
            right_tcp = self._tcp["right"]
            intrinsics = {key: dict(value) for key, value in self._camera_intrinsics.items()}
        observation: Dict[str, Any] = {}
        if left is not None and right is not None and now - left[1] <= timeout and now - right[1] <= timeout:
            observation["joint_states"] = {
                "names": list(JOINT_NAMES),
                "position": list(left[0]) + list(right[0]),
            }
        if (
            left_tcp is not None
            and right_tcp is not None
            and now - left_tcp[1] <= timeout
            and now - right_tcp[1] <= timeout
        ):
            observation["end_effector_poses"] = {
                "names": list(END_EFFECTOR_NAMES),
                "pose": [_tcp_to_pose(left_tcp[0]), _tcp_to_pose(right_tcp[0])],
            }
        if intrinsics:
            observation["camera_intrinsics"] = intrinsics
        for name, camera in self._cameras.items():
            timestamp = camera.get_latest_timestamp()
            if timestamp <= 0.0 or now - timestamp > timeout:
                continue
            frame = camera.get_latest_frame()
            if frame is not None:
                observation[name] = frame
        return observation

    # -- actions ---------------------------------------------------------------------

    def send_action(self, command: Mapping[str, Any]) -> None:
        if not isinstance(command, Mapping):
            self._warn_throttled("action", "ignoring action: expected a mapping, got %s", type(command).__name__)
            return
        targets = _build_policy_command(command, self._config.enable_gripper)
        if targets is None:
            self._warn_throttled(
                "action",
                "ignoring action without finite %d-dim left_joints/right_joints (keys: %s)",
                ARM_JOINT_COUNT,
                sorted(str(key) for key in command),
            )
            return
        if self._config.dry_run:
            self._log_dry_run(targets)
            return
        if not self._connected or self._policy_publisher is None or self._node is None:
            raise RuntimeError("jaka_kargo adapter is not connected; call connect() first")
        with self._lock:
            self._send_count += 1
            count = self._send_count
            # One keyframe per cloud step: the robohub Driver's policy buffer
            # interpolates/extrapolates from the last two keyframes.  An action that
            # arrives too soon after the previous keyframe is coalesced by ``_flush``.
            self._pending_targets = targets
            self._last_action_time = self._clock()
            self._hold_sent = False
        published = self._flush()
        if published is not None:
            self._log_published(count, published)
        elif count <= 3:
            logger.info(
                "[%s] action step #%d queued for the next keyframe slot (owner=%s)",
                ADAPTER_NAME,
                count,
                self._control_owner,
            )

    def _log_published(self, count: int, frame: Tuple[Tuple[float, ...], bool]) -> None:
        targets, hold = frame
        if hold:
            with self._lock:
                hold_frames = self._hold_frames
            logger.info(
                "[%s] published hold frame #%d at %s (owner=%s)",
                ADAPTER_NAME,
                hold_frames,
                [round(value, 4) for value in targets],
                self._control_owner,
            )
            return
        if count <= 3 or count % 100 == 0:
            logger.info("[%s] published policy command #%d (owner=%s)", ADAPTER_NAME, count, self._control_owner)

    def _flush(self) -> Optional[Tuple[Tuple[float, ...], bool]]:
        """Publish the pending keyframe, or a hold frame when idle; return (targets, hold)."""
        with self._publish_mutex:
            publisher = self._policy_publisher
            node = self._node
            if not self._connected or publisher is None or node is None:
                return None
            now = self._clock()
            with self._lock:
                selected = self._next_targets_locked(now)
                if selected is None:
                    return None
                targets, hold = selected
                stamp_ns = _compose_stamp(int(node.get_clock().now().nanoseconds), self._last_stamp_ns)
                self._last_stamp_ns = stamp_ns
                self._commanded = targets
                self._last_publish_time = now
            self._publish_targets(publisher, stamp_ns, targets)
            return targets, hold

    def _next_targets_locked(self, now: float) -> Optional[Tuple[Tuple[float, ...], bool]]:
        """Pick what the next keyframe should carry, or ``None`` when nothing is due."""
        pending = self._pending_targets
        if pending is not None:
            if now - self._last_publish_time < self._config.min_frame_interval_s:
                return None
            self._pending_targets = None
            return pending, False
        commanded = self._commanded
        if (
            commanded is not None
            and not self._hold_sent
            and self._last_action_time > 0.0
            and now - self._last_action_time >= self._config.hold_after_s
            and now - self._last_publish_time >= self._config.hold_after_s
        ):
            # Zero slope for the Driver's extrapolation: repeat the last target once.
            self._hold_sent = True
            self._hold_frames += 1
            return commanded, True
        return None

    def _publish_targets(self, publisher: Any, stamp_ns: int, targets: Tuple[float, ...]) -> None:
        message = _load_ros2()["JointState"]()
        message.header.stamp.sec = stamp_ns // 1_000_000_000
        message.header.stamp.nanosec = stamp_ns % 1_000_000_000
        message.name = list(ACTION_NAMES)
        message.position = [float(value) for value in targets]
        publisher.publish(message)

    def _pacing_loop(self) -> None:
        stop = self._publish_stop
        while not stop.wait(PUBLISH_CHECK_PERIOD_S):
            try:
                published = self._flush()
                if published is not None:
                    with self._lock:
                        count = self._send_count
                    self._log_published(count, published)
            except Exception as exc:
                if self._connected:
                    self._warn_throttled("pacing", "keyframe publish failed: %s", exc)

    def _log_dry_run(self, targets: Tuple[float, ...]) -> None:
        with self._lock:
            self._send_count += 1
            count = self._send_count
        if count <= 3 or count % 30 == 0:
            logger.info("[%s] dry_run: would publish %s", ADAPTER_NAME, [round(value, 4) for value in targets])

    # -- diagnostics -----------------------------------------------------------------

    @property
    def control_owner(self) -> Optional[str]:
        with self._lock:
            return self._control_owner


def create_jaka_kargo_adapter(config: Optional[Mapping[str, Any]] = None) -> JakaKargoHardwareAdapter:
    """Entry point used by ``hardware.class_path`` and ``r2c_sdk.adapters``."""
    return JakaKargoHardwareAdapter(config or {})


class JakaKargoMockAdapter(IRobotHardwareAdapter, ICameraFrameSource):
    """ROS-free stand-in that echoes commanded joint positions back as observations."""

    def __init__(self, config: Mapping[str, Any]) -> None:
        if config is None:
            config = {}
        if not isinstance(config, Mapping):
            raise ValueError("jaka_kargo mock adapter config must be a mapping")
        self._dry_run = _parse_bool(config.get("dry_run"), "dry_run", default=True)
        self._cameras_enabled = _parse_bool(config.get("camera_enabled"), "camera_enabled")
        width = _positive_int(config.get("camera_width", 320), "camera_width")
        height = _positive_int(config.get("camera_height", 240), "camera_height")
        self._lock = threading.Lock()
        self._connected = False
        self._position = np.zeros(len(JOINT_NAMES), dtype=np.float64)
        self._camera_frames: Dict[str, np.ndarray] = {}
        self._camera_timestamps: Dict[str, float] = {}
        self._camera_intrinsics: Dict[str, Any] = {}
        if self._cameras_enabled:
            k = np.array(
                [[float(width), 0.0, width / 2.0], [0.0, float(height), height / 2.0], [0.0, 0.0, 1.0]],
                dtype=np.float64,
            )
            for label, key in _CAMERA_INTRINSICS_KEYS.items():
                self._camera_frames[label] = np.zeros((height, width, 3), dtype=np.uint8)
                self._camera_timestamps[label] = 0.0
                self._camera_intrinsics[key] = {
                    "K": k.copy(),
                    "hw": np.asarray([height, width], dtype=np.int32),
                    "model": "already_rectified",
                    "distortion": np.zeros(0, dtype=np.float64),
                    "provenance": f"jaka_kargo mock {label} camera",
                }

    def connect(self) -> None:
        self._connected = True
        logger.info("[%s] mock adapter connected (no ROS, no hardware)", ADAPTER_NAME)

    def disconnect(self) -> None:
        self._connected = False

    def is_connected(self) -> bool:
        return self._connected

    def send_action(self, command: Mapping[str, Any]) -> None:
        if self._dry_run:
            targets = _build_policy_command(command, enable_gripper=False)
            if targets is not None:
                logger.info("[%s] mock dry_run: would publish %s", ADAPTER_NAME, [round(v, 4) for v in targets])
            return
        targets = _build_policy_command(command, enable_gripper=False)
        if targets is None:
            return
        with self._lock:
            self._position = np.asarray(
                targets[:ARM_JOINT_COUNT] + targets[ARM_JOINT_COUNT + 1 : ACTION_DIM - 1], dtype=np.float64
            )

    def get_observation(self) -> Mapping[str, Any]:
        now = time.monotonic()
        with self._lock:
            position = self._position.copy()
            observation: Dict[str, Any] = {
                "joint_states": {"names": list(JOINT_NAMES), "position": position.tolist()},
                "end_effector_poses": {
                    "names": list(END_EFFECTOR_NAMES),
                    "pose": [[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0], [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]],
                },
            }
            if self._camera_intrinsics:
                observation["camera_intrinsics"] = {key: dict(value) for key, value in self._camera_intrinsics.items()}
                for label, frame in self._camera_frames.items():
                    self._camera_timestamps[label] = now
                    observation[label] = frame.copy()
        return observation

    def get_latest_frame(self, camera_id: str) -> Optional[np.ndarray]:
        with self._lock:
            frame = self._camera_frames.get(camera_id)
            return None if frame is None else frame.copy()

    def get_latest_timestamp(self, camera_id: str) -> float:
        with self._lock:
            return self._camera_timestamps.get(camera_id, 0.0)


def create_jaka_kargo_mock_adapter(config: Optional[Mapping[str, Any]] = None) -> JakaKargoMockAdapter:
    """ROS-free stand-in used by ``config/robot_mock_config.yaml`` for software checks."""
    return JakaKargoMockAdapter(config or {})
