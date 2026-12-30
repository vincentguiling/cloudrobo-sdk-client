"""JAKA K1/Kargo humanoid R2C adapter (observation and downstream control).

The adapter wraps the SDK V2.3.4_DUAL Python module (``jkrc``).  ``connect()``
does a plain login and never powers on or enables the robot; EDG servo mode is
entered lazily when the first downstream action arrives.  The observation
getters used at connect and per observation are:

* ``get_robot_joint_position()`` — left/right 6- or 7-DoF arm joint positions (rad).
  When the Python binding reports fewer than 7 joints, the adapter reads the
  same logged-in handle through the SDK's C API
  ``get_robot_joint_position(JKHD*, DualJointValue*)`` to recover all 7+7.
* ``get_ext_status(-1)`` — K1 humanoid's 6 external axes (4 body + 2 head) or
  Kargo's 4 body axes (``pos_fdb``); body axis 0 is converted from mm to m,
  the remaining axes from deg to rad
* ``kine_forward_with_robot(JKHD*, robot_id, JointValue*, CartesianPose*)`` —
  left/right TCP poses used to populate ``end_effector_poses`` as 7-D poses in
  metres/quaternion.  The Python ``kine_forward`` binding accepts only 6-D
  joints, so the adapter calls the C API through the already logged-in handle
  (with a Python fallback for 6-DoF controllers).  If the controller does not
  answer FK, the joint observation is still published.
* HL (慧灵) gripper opening feedback over Modbus-RTU serial.  The feedback
  poller reads ``ready`` (register 0x0040) and opening (float at 0x0042,
  real opening 0..80 mm); downstream ``left_gripper``/``right_gripper`` actions
  take the real target opening in millimetres (clipped to 0..80) and write it to
  register 0x0002.

Cameras configured under ``hardware.config.cameras`` are captured with
OpenCV and rectified in the adapter before publication.  Camera capture is
off by default: ``hardware.config.camera_enabled`` must be explicitly set to
true before ``connect()`` opens any camera or uploads camera frames/intrinsics;
this lets the controller be used without claiming the exclusive camera
devices.  Each camera declares its calibration ``K``, distortion
``model``/``distortion`` and output size; the uploaded intrinsics metadata
therefore always uses ``model="already_rectified"`` and an empty distortion
array, while the local undistortion still uses the supplied calibration.

Grippers configured under ``hardware.config.grippers`` are likewise off by
default (each entry needs ``enabled: true`` and a ``port``).  A background
read-only poller per gripper avoids serial timeouts slowing observation and
publishes one ``end_effector_states`` entry per gripper as ``<name>_gripper``.

Downstream actions are applied by a rate-limited 125 Hz EDG servo stream:
``left_joints``/``right_joints`` drive arm joints in radians (6- or 7-DoF),
``left_eef``/``right_eef`` drive 6-D xyzrpy or 7-D xyz+quaternion end-effector
poses (metres/radians), ``body_joints``/``head_joints`` drive external axes
(metres/radians), and ``left_gripper``/``right_gripper`` set the HL gripper
opening in millimetres (0..80, clipped).  Alerts, events and ``state/current``
streams remain out of scope.
"""

from __future__ import annotations

import ctypes
import importlib
import logging
import math
import os
import platform
import struct
import sys
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Mapping, Optional, Sequence, Tuple

import numpy as np
from cloudrobo_r2c.core.interfaces import IRobotHardwareAdapter

logger = logging.getLogger(__name__)

# K1 reports 7-DoF arms; the Kargo controller on hand reports 6-DoF arms.
ARM_JOINT_COUNTS = (6, 7)
N_ARM_JOINTS = max(ARM_JOINT_COUNTS)
N_BODY_AXES = 4
N_HEAD_AXES = 2
N_EXT_AXES = N_BODY_AXES + N_HEAD_AXES

LEFT_ARM_JOINT_NAMES: Tuple[str, ...] = tuple(f"left_arm_j{i}" for i in range(1, N_ARM_JOINTS + 1))
RIGHT_ARM_JOINT_NAMES: Tuple[str, ...] = tuple(
    f"right_arm_j{i}" for i in range(1, N_ARM_JOINTS + 1)
)
BODY_JOINT_NAMES: Tuple[str, ...] = ("body_j1", "body_j2", "body_j3", "body_j4")
HEAD_JOINT_NAMES: Tuple[str, ...] = ("head_j1", "head_j2")
EXT_JOINT_NAMES: Tuple[str, ...] = BODY_JOINT_NAMES + HEAD_JOINT_NAMES
JAKA_HUMANOID_JOINT_NAMES: Tuple[str, ...] = (
    LEFT_ARM_JOINT_NAMES + RIGHT_ARM_JOINT_NAMES + EXT_JOINT_NAMES
)
EEF_POSE_NAMES: Tuple[str, ...] = ("left_ee", "right_ee")

# External-axis feedback units: body_j1 is prismatic (mm), body_j2..j4 and the
# two head axes are revolute (deg).  The R2C observation contract uses SI units
# (m / rad).
EXT_AXIS_SCALES: Tuple[float, ...] = (
    0.001,
    math.pi / 180.0,
    math.pi / 180.0,
    math.pi / 180.0,
    math.pi / 180.0,
    math.pi / 180.0,
)

# Downstream control limits.  The SDK EDG servo interface is a streaming
# setpoint interface, so every cycle is rate-limited from the previous command;
# a large model output therefore cannot produce a jump.
CONTROL_LOOP_HZ = 125.0
CONTROL_PERIOD_S = 1.0 / CONTROL_LOOP_HZ
# Cloud action chunks are consumed at the 15 Hz R2C publish rate.  Velocity
# planning must use that horizon, not one 125 Hz tick: otherwise each tiny
# 1/15 s waypoint is chased as a fast ramp and then stopped, producing visible
# 15 Hz start/stop jitter even though the positions are correct.
CONTROL_WAYPOINT_PERIOD_S = 1.0 / 15.0
CONTROL_MOVE_MODE_ABS = 0
CONTROL_EXT_ALL = -1
# 30-step / 2 s chunks (15 Hz consumption) need up to 0.253 rad/s for the
# recorded three poses; 0.3 rad/s leaves a small margin while staying well
# inside the tracking-error guard.
MAX_JOINT_SPEED_RAD_S = 0.3
MAX_JOINT_ACCEL_RAD_S2 = 2.0
MAX_EEF_LINEAR_SPEED_M_S = 0.2
MAX_EEF_ANGULAR_SPEED_RAD_S = 0.5
MAX_EXT_LINEAR_SPEED_M_S = 0.1
MAX_EXT_ANGULAR_SPEED_RAD_S = 0.5
CONTROL_READY_TIMEOUT_S = 5.0
# Servo enable/disable can transiently fail while the controller is leaving
# the previous EDG state.  Never drop an arm from the shutdown retry list until
# the SDK confirms it is disabled.
SERVO_DISABLE_ATTEMPTS = 3
SERVO_DISABLE_RETRY_DELAY_S = 0.05
# Keep one EDG servo step per 125 Hz control tick.  Real-robot testing showed
# that step_num=8 at 125 Hz makes the controller replay/queue targets and the
# arm oscillates back and forth.  step_num=1 is the only stable setting on this
# controller; residual jitter must be addressed without increasing step_num.
CONTROL_JOINT_STEP_NUM = 1
CONTROL_EEF_STEP_NUM = 1
MAX_FEEDBACK_AGE_S = 0.25
MAX_JOINT_TRACKING_ERROR_RAD = 0.2
# Static K1 joint ranges from the reference dual-arm driver (degrees -> rad).
_JOINT_POSITION_MIN_RAD = tuple(
    math.radians(v) for v in (-360.0, -105.0, -360.0, -145.0, -360.0, -103.0, -360.0)
)
_JOINT_POSITION_MAX_RAD = tuple(
    math.radians(v) for v in (360.0, 105.0, 360.0, 30.0, 360.0, 103.0, 360.0)
)

_ARM_JOINT_ACTION_KEYS: Tuple[Tuple[str, int], ...] = (
    ("left_joints", 0),
    ("left_joints_6", 0),
    ("right_joints", 1),
    ("right_joints_6", 1),
)
_EEF_ACTION_KEYS: Tuple[Tuple[str, int], ...] = (
    ("left_eef", 0),
    ("left_eef_quat", 0),
    ("right_eef", 1),
    ("right_eef_quat", 1),
)
_GRIPPER_ACTION_KEYS: Tuple[Tuple[str, str], ...] = (
    ("left_gripper", "left"),
    ("right_gripper", "right"),
)

_MOCK_JOINT_POSITIONS: Tuple[float, ...] = (
    0.0,
    0.2,
    0.0,
    0.0,
    0.0,
    0.0,
    0.0,
    0.0,
    -0.2,
    0.0,
    0.0,
    0.0,
    0.0,
    0.0,
    0.3,
    0.0,
    0.0,
    0.0,
    0.0,
    0.0,
)
_MOCK_EEF_POSES: Tuple[Tuple[float, ...], ...] = (
    (0.25, 0.20, 0.85, 0.0, 0.0, 0.0, 1.0),
    (0.25, -0.20, 0.85, 0.0, 0.0, 0.0, 1.0),
)


def _is_sequence(value: Any) -> bool:
    return isinstance(value, (list, tuple))


def _ret_code(result: Any) -> int:
    """Extract the SDK return code from ``(ret, ...)`` / a bare int."""
    if _is_sequence(result):
        if not result:
            raise RuntimeError("JAKA SDK returned an empty result")
        try:
            return int(result[0])
        except (TypeError, ValueError) as exc:
            raise RuntimeError(f"JAKA SDK returned a non-integer status: {result!r}") from exc
    try:
        return int(result)
    except (TypeError, ValueError) as exc:
        raise RuntimeError(f"JAKA SDK returned an invalid status: {result!r}") from exc


def _as_vector(value: Any, size: int, label: str) -> Optional[List[float]]:
    """Normalise SDK joint/pose containers to a float list of at least *size*."""
    if value is None:
        return None
    if isinstance(value, Mapping):
        for key in ("jVal", "joint_pos", "position", "pos", "data"):
            if key in value:
                return _as_vector(value[key], size, label)
        return None
    if isinstance(value, (str, bytes)):
        return None
    if _is_sequence(value):
        try:
            values = [float(v) for v in value]
        except (TypeError, ValueError):
            return None
        return values if len(values) >= size else None
    for attr in ("jVal", "joint_pos", "position", "pos", "data"):
        nested = getattr(value, attr, None)
        if nested is not None:
            return _as_vector(nested, size, label)
    return None


def _as_xyz(value: Any, label: str) -> Optional[List[float]]:
    if value is None:
        return None
    if isinstance(value, Mapping):
        if all(key in value for key in ("x", "y", "z")):
            return [float(value["x"]), float(value["y"]), float(value["z"])]
        for key in ("tran", "rpy", "translation", "euler"):
            if key in value:
                return _as_xyz(value[key], label)
        return None
    if _is_sequence(value):
        if len(value) < 3:
            return None
        return [float(value[0]), float(value[1]), float(value[2])]
    if all(hasattr(value, key) for key in ("x", "y", "z")):
        return [float(value.x), float(value.y), float(value.z)]
    return None


def _arm_joint_names(count: int) -> Tuple[str, ...]:
    """Return ordered left/right arm joint names for *count* joints per arm."""
    return tuple(f"left_arm_j{i}" for i in range(1, count + 1)) + tuple(
        f"right_arm_j{i}" for i in range(1, count + 1)
    )


def _parse_dual_joint_result(result: Any) -> Tuple[List[float], List[float]]:
    """Parse ``get_robot_joint_position()`` into (left, right) joint lists."""
    ret = _ret_code(result)
    if ret != 0:
        raise RuntimeError(f"JAKA get_robot_joint_position failed: ret={ret}")

    left_raw: Any
    right_raw: Any
    if _is_sequence(result) and len(result) >= 3:
        left_raw, right_raw = result[1], result[2]
    elif _is_sequence(result) and len(result) == 2:
        payload = result[1]
        if isinstance(payload, Mapping):
            left_raw = payload.get("left_joint_pos", payload.get("left"))
            right_raw = payload.get("right_joint_pos", payload.get("right"))
        elif _is_sequence(payload) and len(payload) == 2:
            left_raw, right_raw = payload[0], payload[1]
        else:
            raise RuntimeError(
                f"JAKA get_robot_joint_position returned an unexpected payload: {result!r}"
            )
    else:
        raise RuntimeError(
            f"JAKA get_robot_joint_position returned an unexpected result: {result!r}"
        )

    left = _as_vector(left_raw, min(ARM_JOINT_COUNTS), "left joints")
    right = _as_vector(right_raw, min(ARM_JOINT_COUNTS), "right joints")
    if (
        left is None
        or right is None
        or len(left) != len(right)
        or len(left) not in ARM_JOINT_COUNTS
    ):
        raise RuntimeError(
            f"JAKA get_robot_joint_position did not return two equal-length "
            f"{ARM_JOINT_COUNTS[0]}- or {ARM_JOINT_COUNTS[1]}-joint arms: {result!r}"
        )
    return left, right


def _c_arm_joints_for_controller(
    python_left: Sequence[float],
    python_right: Sequence[float],
    c_left: Sequence[float],
    c_right: Sequence[float],
) -> Optional[Tuple[List[float], List[float]]]:
    """Resolve C-API joint feedback to the arm's real joint count.

    The C ``DualJointValue`` always carries seven doubles per arm, even on the
    6-DoF Kargo controller where the last slot is unused padding (zero).  The
    Python binding and ``kine_forward`` expect six values on that controller,
    so trim the padding when the binding reports six joints and the extra slot
    is zero.  A non-zero seventh joint (or a binding that already reports seven)
    keeps the full K1-compatible 7-DoF payload.
    """
    if len(c_left) != len(c_right):
        return None
    arm_count = len(c_left)
    if arm_count not in ARM_JOINT_COUNTS:
        return None
    if (
        arm_count == N_ARM_JOINTS
        and len(python_left) == min(ARM_JOINT_COUNTS)
        and len(python_right) == min(ARM_JOINT_COUNTS)
        and abs(c_left[-1]) <= 1e-9
        and abs(c_right[-1]) <= 1e-9
    ):
        arm_count = min(ARM_JOINT_COUNTS)
    return list(c_left[:arm_count]), list(c_right[:arm_count])


def _extract_pos_fdb(status: Any) -> Optional[float]:
    if isinstance(status, Mapping):
        for key in ("pos_fdb", "position", "pos"):
            if key in status:
                try:
                    return float(status[key])
                except (TypeError, ValueError):
                    return None
        return None
    for attr in ("pos_fdb", "position", "pos"):
        value = getattr(status, attr, None)
        if value is not None:
            try:
                return float(value)
            except (TypeError, ValueError):
                return None
    return None


def _parse_ext_status_result(result: Any) -> List[float]:
    """Parse ``get_ext_status(-1)`` into SI-unit external axis positions.

    K1 humanoid reports 6 axes (4 body + 2 head); Kargo reports 4 body axes.
    An axis count below 4 means the feedback is incomplete, so it raises.
    """
    ret = _ret_code(result)
    if ret != 0:
        raise RuntimeError(f"JAKA get_ext_status failed: ret={ret}")

    statuses: Any
    if _is_sequence(result) and len(result) >= 3 and isinstance(result[1], int):
        # Defensive support for an explicit (ret, count, statuses) layout.
        statuses = result[2]
    elif _is_sequence(result) and len(result) >= 2:
        statuses = result[1]
    else:
        raise RuntimeError(f"JAKA get_ext_status returned an unexpected result: {result!r}")

    if isinstance(statuses, Mapping):
        statuses = statuses.get("status", statuses.get("statuses"))
    elif not _is_sequence(statuses):
        statuses = getattr(statuses, "status", None)
    count = len(statuses) if _is_sequence(statuses) else 0
    if count < N_BODY_AXES:
        raise RuntimeError(
            f"JAKA get_ext_status returned {count or 'no'} external axes; "
            f"expected at least {N_BODY_AXES} body axes (Kargo) or "
            f"{N_EXT_AXES} axes (K1 humanoid)"
        )
    count = min(count, N_EXT_AXES)

    values: List[float] = []
    for index in range(count):
        raw = _extract_pos_fdb(statuses[index])
        if raw is None:
            raise RuntimeError(f"JAKA external axis {index} has no pos_fdb: {statuses[index]!r}")
        values.append(raw * EXT_AXIS_SCALES[index])
    return values


def _rpy_to_quaternion(roll: float, pitch: float, yaw: float) -> Tuple[float, ...]:
    """Convert JAKA RPY (``rotx * roty * rotz``) to ``(qx, qy, qz, qw)``."""
    half_roll, half_pitch, half_yaw = roll * 0.5, pitch * 0.5, yaw * 0.5
    cr, sr = math.cos(half_roll), math.sin(half_roll)
    cp, sp = math.cos(half_pitch), math.sin(half_pitch)
    cy, sy = math.cos(half_yaw), math.sin(half_yaw)
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    qw = cr * cp * cy + sr * sp * sy
    return qx, qy, qz, qw


def _parse_tcp_pose_result(result: Any) -> Optional[List[float]]:
    """Parse one ``kine_forward`` result into a 7-D metre/quaternion pose."""
    if result is None or _ret_code(result) != 0:
        return None
    if not _is_sequence(result) or len(result) < 2:
        return None
    data = result[1]
    xyz: Optional[List[float]] = None
    rpy: Optional[List[float]] = None
    if isinstance(data, Mapping) or (hasattr(data, "tran") and hasattr(data, "rpy")):
        tran = data.get("tran") if isinstance(data, Mapping) else getattr(data, "tran")
        angles = data.get("rpy") if isinstance(data, Mapping) else getattr(data, "rpy")
        xyz = _as_xyz(tran, "tran")
        rpy = _as_xyz(angles, "rpy")
    if xyz is None or rpy is None:
        flat = _as_vector(data, 6, "tcp pose")
        if flat is not None:
            xyz, rpy = flat[:3], flat[3:6]
    if xyz is None or rpy is None:
        return None
    qx, qy, qz, qw = _rpy_to_quaternion(rpy[0], rpy[1], rpy[2])
    return [
        xyz[0] * 0.001,
        xyz[1] * 0.001,
        xyz[2] * 0.001,
        float(qx),
        float(qy),
        float(qz),
        float(qw),
    ]


def _platform_lib_dir_name() -> Optional[str]:
    """Return the SDK ``lib/<name>`` folder matching this interpreter."""
    bits = struct.calcsize("P") * 8
    if sys.platform.startswith("win"):
        return f"WINDOWS_MSVC_V142_{'x64' if bits == 64 else 'x86'}"
    machine = platform.machine().lower()
    if machine in ("x86_64", "amd64"):
        return "linux_x86_64"
    if machine in ("aarch64", "arm64"):
        return "linux_aarch64"
    if machine in ("i386", "i686", "x86"):
        return "linux_i686"
    return None


def _has_jkrc_module(directory: Path) -> bool:
    try:
        if not directory.is_dir():
            return False
        return any(directory.glob("jkrc*.so")) or any(directory.glob("jkrc*.pyd"))
    except OSError:
        return False


def _sdk_python_candidates(sdk_root: str) -> List[Path]:
    """Order candidate module directories; prefer the current platform/arch."""
    root = Path(sdk_root).expanduser()
    preferred: List[Path] = []
    platform_dir = _platform_lib_dir_name()
    if platform_dir:
        preferred.append(root / "lib" / platform_dir / "python3")
    preferred.extend([root / "python3", root])
    candidates = preferred
    if root.is_dir():
        # Other arch directories still exist in a complete SDK; use them only
        # as a last resort so imports on the matching platform are tried first.
        candidates = preferred + sorted(root.glob("lib/*/python3"))
    unique: List[Path] = []
    for candidate in candidates:
        if candidate not in unique:
            unique.append(candidate)
    return unique


def _resolve_sdk_python_dir(sdk_root: str) -> Optional[Path]:
    """Find the preferred directory containing ``jkrc.so`` / ``jkrc.pyd``."""
    if not sdk_root:
        return None
    for candidate in _sdk_python_candidates(sdk_root):
        if _has_jkrc_module(candidate):
            return candidate
    root = Path(sdk_root).expanduser()
    return root if root.is_dir() else None


def _load_jkrc(sdk_root: str = "") -> Any:
    """Lazily import the SDK's Python binding, using ``sdk_root`` if configured."""
    candidates = [d for d in _sdk_python_candidates(sdk_root) if _has_jkrc_module(d)]
    if sdk_root:
        errors: List[str] = []
        for candidate in candidates:
            candidate_str = str(candidate)
            if candidate_str not in sys.path:
                sys.path.insert(0, candidate_str)
            try:
                importlib.invalidate_caches()
                return importlib.import_module("jkrc")
            except Exception as exc:
                errors.append(f"{candidate_str}: {exc}")
        location = ", ".join(str(c) for c in candidates) if candidates else sdk_root
        detail = "; ".join(errors) if errors else "no jkrc*.so / jkrc*.pyd found"
        raise RuntimeError(
            f"cannot import JAKA Dual SDK Python module 'jkrc' from {location!r}: {detail}"
        )
    try:
        return importlib.import_module("jkrc")
    except Exception as exc:
        raise RuntimeError(
            f"cannot import JAKA Dual SDK Python module 'jkrc' from PYTHONPATH: {exc}"
        ) from exc


class _CJointValue(ctypes.Structure):
    """``JointValue`` from jktypes.h (always 7 doubles, even for 6-DoF arms)."""

    _fields_ = [("jVal", ctypes.c_double * 7)]


class _CDualJointValue(ctypes.Structure):
    _fields_ = [
        ("left_joint_pos", _CJointValue),
        ("right_joint_pos", _CJointValue),
    ]


class _CCartesianTran(ctypes.Structure):
    _fields_ = [("x", ctypes.c_double), ("y", ctypes.c_double), ("z", ctypes.c_double)]


class _CRpy(ctypes.Structure):
    _fields_ = [("rx", ctypes.c_double), ("ry", ctypes.c_double), ("rz", ctypes.c_double)]


class _CCartesianPose(ctypes.Structure):
    _fields_ = [("tran", _CCartesianTran), ("rpy", _CRpy)]


def _resolve_jaka_shared_library(sdk_root: str) -> Optional[Path]:
    """Locate the C shared library that accompanies jkrc for this platform."""
    if not sdk_root:
        return None
    platform_dir = _platform_lib_dir_name()
    if not platform_dir:
        return None
    root = Path(sdk_root).expanduser() / "lib" / platform_dir
    if sys.platform.startswith("win"):
        candidates = [root / "shared" / "jakaAPI.dll", root / "python3" / "jakaAPI.dll"]
    else:
        candidates = [root / "shared" / "libjakaAPI.so", root / "python3" / "libjakaAPI.so"]
    for candidate in candidates:
        if candidate.exists():
            return candidate
    return None


class _JakaDualJointReader:
    """Read-only joint and FK feedback through the SDK's C API.

    The Python binding reports fewer than seven values per arm on some builds,
    and its ``kine_forward`` accepts only six joints.  The C entry points use
    the *already logged in* handle, so this reader never creates a second
    connection and never calls any control API.
    """

    def __init__(self, sdk_root: str) -> None:
        library = _resolve_jaka_shared_library(sdk_root)
        if library is None:
            raise RuntimeError(f"jakaAPI shared library not found under SDK root {sdk_root!r}")
        self._library_path = str(library)
        self._dll_dir: Any = None
        if sys.platform.startswith("win"):
            if hasattr(os, "add_dll_directory"):
                self._dll_dir = os.add_dll_directory(str(library.parent))
            self._lib = ctypes.WinDLL(self._library_path)
        else:
            self._lib = ctypes.CDLL(self._library_path)
        self._fn = self._lib.get_robot_joint_position
        self._fn.argtypes = [
            ctypes.POINTER(ctypes.c_int),
            ctypes.POINTER(_CDualJointValue),
        ]
        self._fn.restype = ctypes.c_int
        self._fk_fn = getattr(self._lib, "kine_forward_with_robot", None)
        if self._fk_fn is not None:
            self._fk_fn.argtypes = [
                ctypes.POINTER(ctypes.c_int),
                ctypes.c_int,
                ctypes.POINTER(_CJointValue),
                ctypes.POINTER(_CCartesianPose),
            ]
            self._fk_fn.restype = ctypes.c_int
        self._servo_j_fn = getattr(self._lib, "edg_servo_j_with_robot", None)
        if self._servo_j_fn is not None:
            self._servo_j_fn.argtypes = [
                ctypes.POINTER(ctypes.c_int),
                ctypes.c_ubyte,
                ctypes.POINTER(_CJointValue),
                ctypes.c_int,
                ctypes.c_uint,
            ]
            self._servo_j_fn.restype = ctypes.c_int

    def read(self, handle: int) -> Tuple[List[float], List[float]]:
        if not isinstance(handle, int) or handle < 0:
            raise RuntimeError(f"invalid JAKA control handle: {handle!r}")
        dual = _CDualJointValue()
        ret = self._fn(ctypes.byref(ctypes.c_int(handle)), ctypes.byref(dual))
        if ret != 0:
            raise RuntimeError(f"JAKA C API get_robot_joint_position failed: ret={ret}")
        left = [float(v) for v in dual.left_joint_pos.jVal]
        right = [float(v) for v in dual.right_joint_pos.jVal]
        if not all(math.isfinite(v) for v in left + right):
            raise RuntimeError("JAKA C API get_robot_joint_position returned non-finite joints")
        return left, right

    def forward_kinematics(
        self, handle: int, robot_id: int, joints: Sequence[float]
    ) -> List[float]:
        """Return ``[x_mm, y_mm, z_mm, rx_rad, ry_rad, rz_rad]`` for one arm."""
        if not isinstance(handle, int) or handle < 0:
            raise RuntimeError(f"invalid JAKA control handle: {handle!r}")
        if self._fk_fn is None:
            raise RuntimeError("jakaAPI shared library has no kine_forward_with_robot symbol")
        values = list(joints)
        if len(values) not in ARM_JOINT_COUNTS:
            raise RuntimeError(f"JAKA FK expected 6 or 7 joints, got {len(values)}")
        joint = _CJointValue()
        for index, value in enumerate(values):
            joint.jVal[index] = float(value)
        pose = _CCartesianPose()
        ret = self._fk_fn(
            ctypes.byref(ctypes.c_int(handle)),
            int(robot_id),
            ctypes.byref(joint),
            ctypes.byref(pose),
        )
        if ret != 0:
            raise RuntimeError(
                f"JAKA C API kine_forward_with_robot(robot_id={robot_id}) failed: ret={ret}"
            )
        result = [
            float(pose.tran.x),
            float(pose.tran.y),
            float(pose.tran.z),
            float(pose.rpy.rx),
            float(pose.rpy.ry),
            float(pose.rpy.rz),
        ]
        if not all(math.isfinite(v) for v in result):
            raise RuntimeError("JAKA C API kine_forward_with_robot returned a non-finite pose")
        return result

    def servo_joint(
        self,
        handle: int,
        robot_id: int,
        joints: Sequence[float],
        move_mode: int = CONTROL_MOVE_MODE_ABS,
        step_num: int = 1,
    ) -> None:
        """Write one arm's EDG joint target for 7-axis robots via the C API.

        The Python ``edg_servo_j`` binding validates each arm as a 6-element
        vector and therefore rejects the K1's seven joints.  ``edg_servo_j_with_robot``
        takes a 7-slot ``JointValue`` and uses the existing logged-in handle;
        callers still flush the EDG cache with ``edg_send`` / ``edg_send_with_ext``.
        """
        if not isinstance(handle, int) or handle < 0:
            raise RuntimeError(f"invalid JAKA control handle: {handle!r}")
        if self._servo_j_fn is None:
            raise RuntimeError("jakaAPI shared library has no edg_servo_j_with_robot symbol")
        values = [float(v) for v in joints]
        if len(values) not in ARM_JOINT_COUNTS:
            raise RuntimeError(f"JAKA EDG servo expected 6 or 7 joints, got {len(values)}")
        joint = _CJointValue()
        for index, value in enumerate(values):
            joint.jVal[index] = value
        ret = self._servo_j_fn(
            ctypes.byref(ctypes.c_int(handle)),
            int(robot_id),
            ctypes.byref(joint),
            int(move_mode),
            int(step_num),
        )
        if ret != 0:
            raise RuntimeError(
                f"JAKA C API edg_servo_j_with_robot(robot_id={robot_id}) failed: ret={ret}"
            )


# ── camera observation (OpenCV capture + local undistortion) ─────────────
# Calibration models accepted in hardware.config.cameras.<name>.calibration.
# All of them are consumed locally to rectify frames; the uploaded metadata
# always reports model="already_rectified" and an empty distortion array.
_CAMERA_CALIBRATION_MODELS: Dict[str, Tuple[int, ...]] = {
    "rational_polynomial": (8,),
    "inverse_brown_conrady": (4, 5, 8),
    "brown_conrady": (4, 5, 8),
    "plumb_bob": (4, 5, 8),
}
_CAMERA_FIRST_FRAME_TIMEOUT_S = 3.0

_MOCK_CAMERA_SIZES: Dict[str, Tuple[int, int]] = {
    "head": (720, 1280),
    "left": (480, 640),
    "right": (480, 640),
}
_MOCK_CAMERA_COLORS: Dict[str, Tuple[int, int, int]] = {
    "head": (160, 144, 128),
    "left": (96, 144, 96),
    "right": (96, 112, 144),
}
_mock_frame_cache: Dict[str, np.ndarray] = {}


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


def _positive_int(value: Any, label: str) -> int:
    if isinstance(value, bool):
        raise ValueError(f"{label} must be a positive integer, got {value!r}")
    try:
        number = int(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{label} must be a positive integer, got {value!r}") from exc
    if number <= 0:
        raise ValueError(f"{label} must be a positive integer, got {value!r}")
    return number


def _parse_camera_spec(name: str, raw: Any) -> _CameraSpec:
    if not isinstance(raw, Mapping):
        raise ValueError(f"cameras.{name} must be a mapping")
    width = _positive_int(raw.get("width"), f"cameras.{name}.width")
    height = _positive_int(raw.get("height"), f"cameras.{name}.height")
    fps = _positive_int(raw.get("fps", 30), f"cameras.{name}.fps")
    source = raw.get("source")
    serial = str(raw.get("serial") or "").strip()
    if source is None and not serial:
        raise ValueError(f"cameras.{name} requires 'source' or 'serial'")

    calibration = raw.get("calibration")
    if not isinstance(calibration, Mapping):
        raise ValueError(f"cameras.{name}.calibration must be a mapping")
    raw_k = calibration.get("K")
    if raw_k is None:
        raise ValueError(f"cameras.{name}.calibration.K is required")
    try:
        k = np.asarray(raw_k, dtype=np.float64)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"cameras.{name}.calibration.K must be a 3x3 numeric matrix") from exc
    if k.shape != (3, 3) or not np.isfinite(k).all():
        raise ValueError(f"cameras.{name}.calibration.K must be a finite 3x3 matrix")
    model = str(calibration.get("model") or "").strip()
    if model not in _CAMERA_CALIBRATION_MODELS:
        raise ValueError(
            f"cameras.{name}.calibration.model must be one of "
            f"{sorted(_CAMERA_CALIBRATION_MODELS)}, got {model!r}"
        )
    raw_d = calibration.get("distortion")
    if raw_d is None:
        raise ValueError(f"cameras.{name}.calibration.distortion is required")
    try:
        distortion = np.asarray(raw_d, dtype=np.float64)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"cameras.{name}.calibration.distortion must be a numeric list") from exc
    allowed_lengths = _CAMERA_CALIBRATION_MODELS[model]
    if distortion.ndim != 1 or distortion.size not in allowed_lengths:
        raise ValueError(
            f"cameras.{name}.calibration.distortion for model {model!r} must have "
            f"{allowed_lengths} coefficients, got shape {distortion.shape}"
        )
    if not np.isfinite(distortion).all():
        raise ValueError(f"cameras.{name}.calibration.distortion must be finite")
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
    if raw is None:
        return {}
    if not isinstance(raw, Mapping):
        raise ValueError("hardware.config.cameras must be a mapping")
    return {str(name): _parse_camera_spec(str(name), spec) for name, spec in raw.items()}


def _parse_camera_enabled(raw: Any) -> bool:
    if raw is None:
        return False
    if isinstance(raw, bool):
        return raw
    if isinstance(raw, (int, np.integer)) and int(raw) in (0, 1):
        return bool(raw)
    if isinstance(raw, str):
        normalized = raw.strip().lower()
        if normalized in ("1", "true", "yes", "on"):
            return True
        if normalized in ("", "0", "false", "no", "off"):
            return False
    raise ValueError(f"hardware.config.camera_enabled must be a boolean, got {raw!r}")


def _parse_camera_settings(cfg: Mapping[str, Any]) -> Tuple[bool, Dict[str, _CameraSpec]]:
    """Return (enabled, specs); camera config is only parsed when enabled."""
    enabled = _parse_camera_enabled(cfg.get("camera_enabled"))
    if not enabled:
        return False, {}
    specs = _parse_cameras(cfg.get("cameras"))
    if not specs:
        raise ValueError("hardware.config.camera_enabled=true requires hardware.config.cameras")
    return True, specs


def _parse_body_control_enabled(cfg: Mapping[str, Any]) -> bool:
    """Return whether body/head EDG axes may be commanded (default: arms only)."""
    raw = cfg.get("body_control_enabled", False)
    if isinstance(raw, bool):
        return raw
    if isinstance(raw, str):
        normalized = raw.strip().lower()
        if normalized in ("1", "true", "yes", "on"):
            return True
        if normalized in ("", "0", "false", "no", "off"):
            return False
    raise ValueError(f"hardware.config.body_control_enabled must be a boolean, got {raw!r}")


_CAMERA_INTRINSICS_KEYS = {
    "head": "high",
    "left": "left_wrist",
    "right": "right_wrist",
}


def _camera_intrinsics_from_specs(specs: Mapping[str, _CameraSpec]) -> Dict[str, Any]:
    """Build the already_rectified upload metadata from local calibrations."""
    intrinsics: Dict[str, Any] = {}
    for name, spec in specs.items():
        key = _CAMERA_INTRINSICS_KEYS.get(name)
        if key is None:
            logger.warning(
                "jaka_humanoid camera %r has no intrinsics upload key; skipping metadata",
                name,
            )
            continue
        identity = spec.serial or name
        intrinsics[key] = {
            "K": spec.k.tolist(),
            "hw": [spec.height, spec.width],
            "model": "already_rectified",
            "distortion": [],
            "provenance": (f"jaka_humanoid {identity} ({spec.model}); rectified in adapter"),
        }
    return intrinsics


def _resolve_camera_source(
    source: Any,
    serial: str,
    name: str,
    *,
    by_id_dir: Optional[Path] = None,
) -> Any:
    """Resolve an explicit index/path, or a Linux serial under /dev/v4l/by-id."""
    if source is not None and str(source).strip() != "":
        if isinstance(source, int):
            return source
        text = str(source).strip()
        try:
            return int(text)
        except ValueError:
            return text
    if not serial:
        raise ValueError(f"camera {name!r} requires 'source' or 'serial'")
    if not sys.platform.startswith("linux"):
        raise RuntimeError(
            f"camera {name!r}: automatic serial lookup is only supported on Linux; "
            f"set cameras.{name}.source explicitly (serial {serial!r})"
        )
    directory = by_id_dir if by_id_dir is not None else Path("/dev/v4l/by-id")
    matches = sorted(directory.glob(f"*{serial}*")) if directory.is_dir() else []
    if not matches:
        raise RuntimeError(
            f"camera {name!r}: no /dev/v4l/by-id entry matches serial {serial!r}; "
            f"set cameras.{name}.source explicitly"
        )
    preferred = [m for m in matches if "video-index0" in m.name] or matches
    return str(preferred[0].resolve())


def _load_cv2() -> Any:
    try:
        import cv2
    except ImportError as exc:
        raise RuntimeError(
            "jaka_humanoid cameras require OpenCV (cv2); install the r2c client extra"
        ) from exc
    return cv2


def _init_rectification_maps(cv2: Any, spec: _CameraSpec) -> Tuple[Any, Any]:
    map1, map2 = cv2.initUndistortRectifyMap(
        spec.k,
        spec.distortion,
        None,
        spec.k,
        (spec.width, spec.height),
        cv2.CV_16SC2,
    )
    return map1, map2


def _rectify_frame(
    cv2: Any,
    frame: np.ndarray,
    spec: _CameraSpec,
    map1: Any,
    map2: Any,
) -> np.ndarray:
    """Normalise to the calibrated size, then undistort with the local K/D."""
    if frame.shape[0] != spec.height or frame.shape[1] != spec.width:
        frame = cv2.resize(frame, (spec.width, spec.height))
    return cv2.remap(frame, map1, map2, cv2.INTER_LINEAR)


class _OpenCVCamera:
    """Background OpenCV capture with in-adapter distortion correction."""

    def __init__(self, spec: _CameraSpec) -> None:
        self._spec = spec
        self._cv2: Any = None
        self._cap: Any = None
        self._thread: Optional[threading.Thread] = None
        self._stop_event = threading.Event()
        self._frame_lock = threading.Lock()
        self._latest_frame: Optional[np.ndarray] = None
        self._latest_timestamp = 0.0
        self._running = False
        self._last_error_log = 0.0
        self._map1: Any = None
        self._map2: Any = None

    def start(self) -> None:
        if self._running:
            return
        cv2 = _load_cv2()
        source = _resolve_camera_source(self._spec.source, self._spec.serial, self._spec.name)
        cap = cv2.VideoCapture(source)
        if not cap.isOpened():
            try:
                cap.release()
            except Exception:
                logger.debug("camera release after open failure raised", exc_info=True)
            raise RuntimeError(
                f"failed to open camera {self._spec.name!r} "
                f"(source={source!r}, serial={self._spec.serial!r})"
            )
        try:
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, float(self._spec.width))
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, float(self._spec.height))
            cap.set(cv2.CAP_PROP_FPS, float(self._spec.fps))
            map1, map2 = _init_rectification_maps(cv2, self._spec)
        except Exception:
            try:
                cap.release()
            except Exception:
                logger.debug("camera release after setup failure raised", exc_info=True)
            raise

        self._cv2 = cv2
        self._cap = cap
        self._map1 = map1
        self._map2 = map2
        self._stop_event.clear()
        self._running = True
        self._thread = threading.Thread(
            target=self._capture_loop,
            name=f"JakaCamera-{self._spec.name}",
            daemon=True,
        )
        self._thread.start()
        logger.info(
            "jaka_humanoid camera %r started (source=%r, serial=%r, %dx%d@%d, model=%s)",
            self._spec.name,
            source,
            self._spec.serial,
            self._spec.width,
            self._spec.height,
            self._spec.fps,
            self._spec.model,
        )

    def stop(self) -> None:
        self._running = False
        self._stop_event.set()
        thread, self._thread = self._thread, None
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=2.0)
        cap, self._cap = self._cap, None
        if cap is not None:
            try:
                cap.release()
            except Exception:
                logger.warning(
                    "jaka_humanoid camera %r release failed", self._spec.name, exc_info=True
                )
        with self._frame_lock:
            self._latest_frame = None
            self._latest_timestamp = 0.0
        self._cv2 = None
        self._map1 = None
        self._map2 = None

    def wait_first_frame(self, timeout: float = _CAMERA_FIRST_FRAME_TIMEOUT_S) -> bool:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self._latest_frame is not None:
                return True
            if not self._running:
                return False
            time.sleep(0.01)
        return self._latest_frame is not None

    def get_latest_frame(self) -> Optional[np.ndarray]:
        with self._frame_lock:
            if self._latest_frame is None:
                return None
            return self._latest_frame.copy()

    def get_latest_timestamp(self) -> float:
        with self._frame_lock:
            return self._latest_timestamp

    def _capture_loop(self) -> None:
        cv2 = self._cv2
        cap = self._cap
        while self._running and not self._stop_event.is_set():
            if cap is None:
                break
            try:
                ok, frame = cap.read()
                if not ok or frame is None:
                    self._log_capture_error("read returned no frame")
                    time.sleep(0.05)
                    continue
                frame = _rectify_frame(cv2, frame, self._spec, self._map1, self._map2)
            except Exception as exc:
                self._log_capture_error(str(exc))
                time.sleep(0.05)
                continue
            timestamp = time.monotonic()
            with self._frame_lock:
                self._latest_frame = frame
                self._latest_timestamp = timestamp

    def _log_capture_error(self, detail: str) -> None:
        now = time.monotonic()
        if self._last_error_log == 0.0 or now - self._last_error_log >= 5.0:
            self._last_error_log = now
            logger.warning(
                "jaka_humanoid camera %r capture failed (%s); retrying",
                self._spec.name,
                detail,
            )


def _mock_camera_frames(names: Optional[Sequence[str]] = None) -> Dict[str, np.ndarray]:
    """Deterministic already-rectified frames for the software mock."""
    frames: Dict[str, np.ndarray] = {}
    for name in tuple(names) if names is not None else tuple(_MOCK_CAMERA_SIZES):
        size = _MOCK_CAMERA_SIZES.get(name)
        if size is None:
            continue
        height, width = size
        frame = _mock_frame_cache.get(name)
        if frame is None or frame.shape[:2] != (height, width):
            frame = np.empty((height, width, 3), dtype=np.uint8)
            frame[:] = _MOCK_CAMERA_COLORS[name]
            _mock_frame_cache[name] = frame
        frames[name] = frame
    return frames


@dataclass
class _ControlTargets:
    """Validated downstream target set extracted from one R2C action step."""

    left_joints: Optional[List[float]] = None
    right_joints: Optional[List[float]] = None
    left_eef: Optional[List[float]] = None
    right_eef: Optional[List[float]] = None
    body_joints: Optional[List[float]] = None
    head_joints: Optional[List[float]] = None
    grippers: Dict[str, float] = field(default_factory=dict)
    raw_keys: List[str] = field(default_factory=list)

    def has_motion(self) -> bool:
        return any(
            value is not None
            for value in (
                self.left_joints,
                self.right_joints,
                self.left_eef,
                self.right_eef,
                self.body_joints,
                self.head_joints,
            )
        )


def _finite_floats(value: Any, key: str) -> List[float]:
    if isinstance(value, (str, bytes)) or not hasattr(value, "__iter__"):
        raise ValueError(f"jaka_humanoid action {key!r} must be a list of numbers")
    try:
        floats = [float(v) for v in value]
    except (TypeError, ValueError) as exc:
        raise ValueError(f"jaka_humanoid action {key!r} contains a non-number") from exc
    if not all(math.isfinite(v) for v in floats):
        raise ValueError(f"jaka_humanoid action {key!r} contains a non-finite number")
    return floats


def _format_floats(values: Optional[Sequence[float]], precision: int = 6) -> str:
    if values is None:
        return "None"
    return "[" + ", ".join(f"{float(value):.{precision}f}" for value in values) + "]"


def _quat_to_rpy(quat: Sequence[float]) -> List[float]:
    """Convert x,y,z,w quaternion (any norm) to roll,pitch,yaw radians."""
    x, y, z, w = (float(v) for v in quat)
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm <= 1e-12:
        raise ValueError("jaka_humanoid action quaternion has zero norm")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    sinr = 2.0 * (w * x + y * z)
    cosr = 1.0 - 2.0 * (x * x + y * y)
    sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    return [math.atan2(sinr, cosr), math.asin(sinp), math.atan2(siny, cosy)]


def _rpy_to_quat(rpy: Sequence[float]) -> List[float]:
    roll, pitch, yaw = (float(v) for v in rpy)
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    return [
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    ]


def _pose_action_to_rpy(value: Any, key: str) -> List[float]:
    pose = _finite_floats(value, key)
    if len(pose) == 7:
        return pose[:3] + _quat_to_rpy(pose[3:])
    if len(pose) != 6:
        raise ValueError(f"jaka_humanoid action {key!r} must have 6 (xyzrpy) or 7 (xyzquat) values")
    return pose


def _gripper_action_value(value: Any, key: str) -> float:
    if isinstance(value, (list, tuple)):
        if len(value) != 1:
            raise ValueError(f"jaka_humanoid action {key!r} must be a scalar or one-element list")
        value = value[0]
    try:
        opening = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"jaka_humanoid action {key!r} must be a number") from exc
    if not math.isfinite(opening):
        raise ValueError(f"jaka_humanoid action {key!r} must be finite")
    if not 0.0 <= opening <= _HL_GRIPPER_TRAVEL_MM:
        logger.warning(
            "clamping jaka_humanoid gripper target %r to 0..%.0f mm",
            opening,
            _HL_GRIPPER_TRAVEL_MM,
        )
        opening = max(0.0, min(_HL_GRIPPER_TRAVEL_MM, opening))
    return opening


def _validate_arm_joint_positions(values: Sequence[float], key: str) -> None:
    """Reject arm targets outside the controller's static joint range."""
    if len(values) > len(_JOINT_POSITION_MIN_RAD):
        raise ValueError(
            f"jaka_humanoid action {key!r} has {len(values)} joints; "
            f"static limits only cover {len(_JOINT_POSITION_MIN_RAD)}"
        )
    for index, value in enumerate(values):
        low = _JOINT_POSITION_MIN_RAD[index]
        high = _JOINT_POSITION_MAX_RAD[index]
        # A tiny tolerance avoids rejecting a target exactly on a boundary.
        if value < low - 1e-6 or value > high + 1e-6:
            raise ValueError(
                f"jaka_humanoid action {key!r} joint {index + 1} target {value:.6f} rad "
                f"is outside static limits [{low:.6f}, {high:.6f}] rad"
            )


def _build_control_targets(
    command: Mapping[str, Any],
    arm_counts: Tuple[int, int],
    ext_axes: int,
) -> _ControlTargets:
    """Validate an R2C action step and convert it to SI targets.

    Arm joint groups use radians, EEF poses metres/radians (rpy in the internal
    representation), external axes metres/radians, and grippers real opening in
    millimetres (0..80, clipped).
    """
    targets = _ControlTargets(raw_keys=sorted(str(k) for k in command))
    raw = {str(k): v for k, v in command.items()}
    for robot_id, arm_name in ((0, "left"), (1, "right")):
        candidates = [
            (key, _finite_floats(raw[key], key))
            for key, candidate_id in _ARM_JOINT_ACTION_KEYS
            if candidate_id == robot_id and key in raw
        ]
        if not candidates:
            continue
        expected = arm_counts[robot_id]
        exact = [values for _, values in candidates if len(values) == expected]
        if not exact:
            detail = ", ".join(f"{key}={len(values)}" for key, values in candidates)
            raise ValueError(
                f"jaka_humanoid arm action joint count mismatch ({detail}); "
                f"controller reports {expected}"
            )
        _validate_arm_joint_positions(exact[0], f"{arm_name}_joints")
        setattr(targets, f"{arm_name}_joints", exact[0])

    for key, robot_id in _EEF_ACTION_KEYS:
        if key not in raw:
            continue
        arm_name = "left_eef" if robot_id == 0 else "right_eef"
        pose = _pose_action_to_rpy(raw[key], key)
        existing = getattr(targets, arm_name)
        if existing is not None:
            raise ValueError(
                f"jaka_humanoid action sends more than one pose target for the same arm: {key!r}"
            )
        setattr(targets, arm_name, pose)

    for robot_id, arm_name in ((0, "left"), (1, "right")):
        joint_key = "left_joints" if robot_id == 0 else "right_joints"
        if (
            getattr(targets, f"{arm_name}_joints") is not None
            and getattr(targets, f"{arm_name}_eef") is not None
        ):
            raise ValueError(
                f"jaka_humanoid action cannot send both {joint_key!r} and an end-effector pose "
                f"for {arm_name} in one step"
            )

    if "body_joints" in raw:
        values = _finite_floats(raw["body_joints"], "body_joints")
        if len(values) != N_BODY_AXES:
            raise ValueError(f"jaka_humanoid action 'body_joints' must have {N_BODY_AXES} values")
        targets.body_joints = values
    if "head_joints" in raw:
        if ext_axes < N_EXT_AXES:
            raise ValueError("jaka_humanoid controller has no head axes")
        values = _finite_floats(raw["head_joints"], "head_joints")
        if len(values) != N_HEAD_AXES:
            raise ValueError(f"jaka_humanoid action 'head_joints' must have {N_HEAD_AXES} values")
        targets.head_joints = values

    for key, gripper_name in _GRIPPER_ACTION_KEYS:
        if key in raw:
            targets.grippers[gripper_name] = _gripper_action_value(raw[key], key)

    known = {key for key, _ in _ARM_JOINT_ACTION_KEYS}
    known.update(key for key, _ in _EEF_ACTION_KEYS)
    known.update(key for key, _ in _GRIPPER_ACTION_KEYS)
    known.update({"body_joints", "head_joints"})
    unknown = sorted(set(raw) - known)
    if unknown:
        logger.warning(
            "jaka_humanoid ignoring unsupported action keys: %s",
            ", ".join(unknown),
        )
    return targets


def _clamp_vector_step(
    current: Sequence[float],
    target: Sequence[float],
    max_step: float,
) -> List[float]:
    delta = [target[i] - current[i] for i in range(len(current))]
    norm = math.sqrt(sum(v * v for v in delta))
    if norm <= max_step or norm <= 1e-12:
        return list(target)
    scale = max_step / norm
    return [current[i] + delta[i] * scale for i in range(len(current))]


def _clamp_axis_step(
    current: Sequence[float],
    target: Sequence[float],
    max_steps: Sequence[float],
) -> List[float]:
    out: List[float] = []
    for cur, tgt, max_step in zip(current, target, max_steps):
        delta = tgt - cur
        if delta > max_step:
            delta = max_step
        elif delta < -max_step:
            delta = -max_step
        out.append(cur + delta)
    return out


def _acceleration_limited_joint_step(
    current: Sequence[float],
    target: Sequence[float],
    previous_velocity: Sequence[float],
    *,
    max_speed: float,
    max_acceleration: float,
    period_s: float,
    plan_period_s: Optional[float] = None,
) -> Tuple[List[float], List[float]]:
    """Advance one joint command with speed and acceleration limits.

    ``current`` and ``target`` are absolute joint positions.  ``period_s`` is
    the integration tick, while ``plan_period_s`` is the time over which one
    waypoint should be reached (the cloud chunk consumption interval).  Keeping
    the two horizons separate lets a 125 Hz stream interpolate a 15 Hz target
    without stopping at every waypoint.  The previous command velocity is
    retained so a changing target cannot produce a jump in commanded speed; the
    next waypoint is also clamped to the target interval so it can never
    overshoot.  Returns the new command and its velocity.
    """
    if period_s <= 0.0:
        raise ValueError("period_s must be positive")
    plan_period = period_s if plan_period_s is None else plan_period_s
    if plan_period <= 0.0:
        raise ValueError("plan_period_s must be positive")
    max_delta_v = max_acceleration * period_s
    inv_plan_period = 1.0 / plan_period
    updated: List[float] = []
    velocity: List[float] = []
    for index, (cur, tgt) in enumerate(zip(current, target)):
        prev_v = previous_velocity[index] if index < len(previous_velocity) else 0.0
        desired_v = (tgt - cur) * inv_plan_period
        desired_v = max(-max_speed, min(max_speed, desired_v))
        next_v = max(prev_v - max_delta_v, min(prev_v + max_delta_v, desired_v))
        next_v = max(-max_speed, min(max_speed, next_v))
        candidate = cur + next_v * period_s
        if (tgt >= cur and candidate >= tgt) or (tgt <= cur and candidate <= tgt):
            candidate = tgt
            next_v = 0.0
        updated.append(candidate)
        velocity.append(next_v)
    return updated, velocity


def _check_sdk_result(result: Any, name: str) -> None:
    if result is None:
        return
    code = _ret_code(result)
    if code != 0:
        raise RuntimeError(f"JAKA SDK {name} failed: {result!r}")


def _call_sdk(robot: Any, name: str, *args: Any) -> Any:
    result = getattr(robot, name)(*args)
    _check_sdk_result(result, name)
    return result


_HL_GRIPPER_BAUDRATE = 115200
_HL_GRIPPER_TARGET_REGISTER = 0x0002
_HL_GRIPPER_READY_REGISTER = 0x0040
_HL_GRIPPER_OPENING_REGISTER = 0x0042
_HL_GRIPPER_READY_VALUE = 5
_HL_GRIPPER_TRAVEL_MM = 80.0
_HL_GRIPPER_POLL_INTERVAL_S = 0.05
_HL_GRIPPER_STALE_AFTER_S = 1.0
_HL_GRIPPER_STARTUP_TIMEOUT_S = 2.0
_HL_GRIPPER_ERROR_LOG_INTERVAL_S = 5.0
_MOCK_GRIPPER_OPENINGS: Dict[str, float] = {"left": 42.0, "right": 58.0}


@dataclass(frozen=True)
class _GripperSpec:
    name: str
    port: str


def _parse_gripper_settings(cfg: Mapping[str, Any]) -> Dict[str, _GripperSpec]:
    """Parse ``hardware.config.grippers``; every gripper is opt-in."""
    raw = cfg.get("grippers")
    if raw is None:
        return {}
    if not isinstance(raw, Mapping):
        raise ValueError("hardware.config.grippers must be a mapping")
    specs: Dict[str, _GripperSpec] = {}
    for name, value in raw.items():
        if not isinstance(name, str) or not name.strip():
            raise ValueError(f"hardware.config.grippers has an invalid name: {name!r}")
        if not isinstance(value, Mapping):
            raise ValueError(f"hardware.config.grippers.{name} must be a mapping")
        enabled = value.get("enabled", False)
        if not isinstance(enabled, bool):
            raise ValueError(f"hardware.config.grippers.{name}.enabled must be a boolean")
        if not enabled:
            continue
        port = str(value.get("port") or "").strip()
        if not port:
            raise ValueError(f"hardware.config.grippers.{name}.port is required when enabled")
        specs[name.strip()] = _GripperSpec(name=name.strip(), port=port)
    return specs


def _modbus_crc16(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


class _HLGripper:
    """HL gripper feedback poller and opening command writer (Modbus-RTU, 115200 8N1).

    ``ready`` reads register 0x0040, ``read_opening()`` reads the float at 0x0042
    and returns the real opening in millimetres (0..80).  ``write_opening``
    accepts the real target opening in millimetres (clipped to 0..80) and writes
    it as a float at register 0x0002 using Modbus function 0x10.  The write path
    only sets the opening target; it does not configure motion speed or force.
    """

    def __init__(
        self,
        spec: _GripperSpec,
        *,
        serial_factory: Any = None,
        poll_interval_s: float = _HL_GRIPPER_POLL_INTERVAL_S,
        stale_after_s: float = _HL_GRIPPER_STALE_AFTER_S,
        startup_timeout_s: float = _HL_GRIPPER_STARTUP_TIMEOUT_S,
    ) -> None:
        self._spec = spec
        self._serial_factory = serial_factory
        self._poll_interval_s = poll_interval_s
        self._stale_after_s = stale_after_s
        self._startup_timeout_s = startup_timeout_s
        self._serial: Any = None
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._lock = threading.Lock()
        self._io_lock = threading.Lock()
        self._latest_opening: Optional[float] = None
        self._latest_at = 0.0
        self._last_error_log = 0.0

    def start(self) -> None:
        if self._thread is not None:
            return
        try:
            factory = self._serial_factory
            if factory is None:
                try:
                    import serial
                except ImportError as exc:
                    raise RuntimeError(
                        f"HL gripper {self._spec.name!r} requires pyserial; install pyserial>=3.5"
                    ) from exc
                factory = serial.Serial
            args = {
                "port": self._spec.port,
                "baudrate": _HL_GRIPPER_BAUDRATE,
                "timeout": 0.1,
                "write_timeout": 0.1,
                "exclusive": True,
            }
            try:
                self._serial = factory(**args)
            except TypeError:
                args.pop("exclusive", None)
                self._serial = factory(**args)
            self._wait_ready()
            opening = self._read_opening()
            with self._lock:
                self._latest_opening = opening
                self._latest_at = time.monotonic()
            self._stop_event.clear()
            self._thread = threading.Thread(
                target=self._poll_loop,
                name=f"hl-gripper-{self._spec.name}",
                daemon=True,
            )
            self._thread.start()
        except Exception:
            self.stop()
            raise

    def stop(self) -> None:
        self._stop_event.set()
        thread, self._thread = self._thread, None
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=1.0)
        serial_port, self._serial = self._serial, None
        if serial_port is not None:
            try:
                serial_port.close()
            except Exception:
                logger.warning("failed to close HL gripper %r", self._spec.name, exc_info=True)
        with self._lock:
            self._latest_opening = None
            self._latest_at = 0.0

    def _wait_ready(self) -> None:
        deadline = time.monotonic() + self._startup_timeout_s
        last_error: Optional[BaseException] = None
        while True:
            try:
                if self._read_uint16(_HL_GRIPPER_READY_REGISTER) == _HL_GRIPPER_READY_VALUE:
                    return
            except Exception as exc:
                last_error = exc
            if time.monotonic() >= deadline:
                detail = f"last error: {last_error}" if last_error else "ready register != 5"
                raise RuntimeError(
                    f"HL gripper {self._spec.name!r} on {self._spec.port!r} not ready: {detail}"
                )
            time.sleep(0.05)

    def _read_exact(self, size: int) -> bytes:
        data = bytearray()
        deadline = time.monotonic() + 0.3
        while len(data) < size and time.monotonic() < deadline:
            chunk = self._serial.read(size - len(data))
            if chunk:
                data.extend(chunk)
            else:
                time.sleep(0.005)
        if len(data) != size:
            raise RuntimeError(f"HL gripper {self._spec.name!r} short response: {bytes(data)!r}")
        return bytes(data)

    def _read_registers(self, register: int, count: int) -> bytes:
        with self._io_lock:
            payload = struct.pack(">BBHH", 1, 3, register, count)
            frame = payload + struct.pack("<H", _modbus_crc16(payload))
            self._serial.reset_input_buffer()
            self._serial.write(frame)
            self._serial.flush()
            time.sleep(0.004)
            header = self._read_exact(3)
            address, function, byte_count = struct.unpack(">BBB", header)
            if address != 1 or function != 3:
                raise RuntimeError(
                    f"HL gripper {self._spec.name!r} unexpected response header: {header!r}"
                )
            data = self._read_exact(byte_count)
            crc_bytes = self._read_exact(2)
            expected = struct.pack("<H", _modbus_crc16(header + data))
            if crc_bytes != expected:
                raise RuntimeError(f"HL gripper {self._spec.name!r} bad CRC response")
            if len(data) != count * 2:
                raise RuntimeError(
                    f"HL gripper {self._spec.name!r} expected {count * 2} data bytes, "
                    f"got {len(data)}"
                )
            return data

    def write_opening(self, opening: float) -> None:
        """Write the real opening target in millimetres (clipped to 0..80)."""
        value = float(opening)
        if not math.isfinite(value):
            raise ValueError(f"HL gripper {self._spec.name!r} opening must be finite")
        mm = max(0.0, min(_HL_GRIPPER_TRAVEL_MM, value))
        with self._io_lock:
            if self._serial is None:
                raise RuntimeError(f"HL gripper {self._spec.name!r} is not open")
            payload = struct.pack(">BBHHBf", 1, 0x10, _HL_GRIPPER_TARGET_REGISTER, 2, 4, mm)
            frame = payload + struct.pack("<H", _modbus_crc16(payload))
            self._serial.reset_input_buffer()
            self._serial.write(frame)
            self._serial.flush()
            time.sleep(0.004)
            header = self._read_exact(8)
            address, function, register, count = struct.unpack(">BBHH", header[:6])
            if (address, function, register, count) != (1, 0x10, _HL_GRIPPER_TARGET_REGISTER, 2):
                raise RuntimeError(
                    f"HL gripper {self._spec.name!r} unexpected write response: {header!r}"
                )
            expected = struct.pack("<H", _modbus_crc16(header[:6]))
            if header[6:] != expected:
                raise RuntimeError(f"HL gripper {self._spec.name!r} bad write CRC response")

    def _read_uint16(self, register: int) -> int:
        return int(struct.unpack(">H", self._read_registers(register, 1))[0])

    def _read_opening(self) -> float:
        ready = self._read_uint16(_HL_GRIPPER_READY_REGISTER)
        if ready != _HL_GRIPPER_READY_VALUE:
            raise RuntimeError(f"HL gripper {self._spec.name!r} not ready: ready register={ready}")
        mm = float(struct.unpack(">f", self._read_registers(_HL_GRIPPER_OPENING_REGISTER, 2))[0])
        if not math.isfinite(mm) or not 0.0 <= mm <= _HL_GRIPPER_TRAVEL_MM:
            raise RuntimeError(f"HL gripper {self._spec.name!r} invalid opening: {mm!r} mm")
        return mm

    def latest(self) -> Optional[float]:
        with self._lock:
            if self._latest_opening is None:
                return None
            if time.monotonic() - self._latest_at > self._stale_after_s:
                return None
            return self._latest_opening

    def _poll_loop(self) -> None:
        while not self._stop_event.wait(self._poll_interval_s):
            try:
                opening = self._read_opening()
            except Exception as exc:
                self._log_failure(exc)
                continue
            with self._lock:
                self._latest_opening = opening
                self._latest_at = time.monotonic()

    def _log_failure(self, exc: BaseException) -> None:
        now = time.monotonic()
        if now - self._last_error_log < _HL_GRIPPER_ERROR_LOG_INTERVAL_S:
            return
        self._last_error_log = now
        logger.warning(
            "HL gripper %r reading failed (%s); keeping stale value max %.1fs",
            self._spec.name,
            exc,
            self._stale_after_s,
        )


@dataclass
class _ControlSeed:
    left_joints: List[float]
    right_joints: List[float]
    left_eef: Optional[List[float]]
    right_eef: Optional[List[float]]
    ext: List[float]


class _JakaControlThread(threading.Thread):
    """Rate-limited EDG servo stream driven by the latest R2C targets."""

    def __init__(
        self,
        robot: Any,
        arm_counts: Tuple[int, int],
        ext_axes: int,
        grippers: Mapping[str, Any],
        seed_fn: Any,
        *,
        period_s: float = CONTROL_PERIOD_S,
        waypoint_period_s: float = CONTROL_WAYPOINT_PERIOD_S,
        c_writer: Any = None,
        feedback_fn: Any = None,
        body_control_enabled: bool = True,
    ) -> None:
        super().__init__(name="jaka-humanoid-control", daemon=True)
        self._robot = robot
        self._arm_counts = arm_counts
        self._ext_axes = ext_axes
        self._body_control_enabled = bool(body_control_enabled)
        self._grippers = dict(grippers)
        self._seed_fn = seed_fn
        self._feedback_fn = feedback_fn
        self._period_s = period_s
        self._waypoint_period_s = waypoint_period_s
        self._c_writer = c_writer
        self._stop_event = threading.Event()
        self._ready_event = threading.Event()
        self._target_lock = threading.Lock()
        self._targets = _ControlTargets()
        self._error: Optional[BaseException] = None
        self._seed: Optional[_ControlSeed] = None
        self._feedback_left_joints: Optional[List[float]] = None
        self._feedback_right_joints: Optional[List[float]] = None
        self._feedback_at = 0.0
        self._vel_left_joints: List[float] = []
        self._vel_right_joints: List[float] = []
        self._cmd_left_joints: Optional[List[float]] = None
        self._cmd_right_joints: Optional[List[float]] = None
        self._cmd_left_eef: Optional[List[float]] = None
        self._cmd_right_eef: Optional[List[float]] = None
        self._cmd_ext: Optional[List[float]] = None
        self._goal_left_joints: Optional[List[float]] = None
        self._goal_right_joints: Optional[List[float]] = None
        self._goal_left_eef: Optional[List[float]] = None
        self._goal_right_eef: Optional[List[float]] = None
        self._goal_ext: Optional[List[float]] = None
        self._arm_modes: Dict[int, str] = {}
        self._active_arms: set[int] = set()
        self._ext_active = False
        self._gripper_targets: Dict[str, float] = {}
        self._last_gripper_write: Dict[str, float] = {}
        self._gripper_warned: set[str] = set()
        self._servo_arms: set[int] = set()
        self._servo_ext = False
        self._control_initialized = False
        self._shutdown_lock = threading.Lock()
        self._shutdown_done = False

    @property
    def error(self) -> Optional[BaseException]:
        return self._error

    def wait_ready(self, timeout: float = CONTROL_READY_TIMEOUT_S) -> None:
        if not self._ready_event.wait(timeout):
            raise RuntimeError(f"jaka_humanoid control did not initialize within {timeout:.1f}s")
        if self._error is not None:
            # The control thread may have failed before its servo-disable call
            # succeeded.  Retry shutdown here as well; it is idempotent and
            # keeps any arm whose disable call failed in the retry set.
            self._shutdown()
            raise RuntimeError(f"jaka_humanoid control failed: {self._error}") from self._error

    def submit(self, targets: _ControlTargets) -> None:
        with self._target_lock:
            self._targets = targets

    def stop(self) -> None:
        self._stop_event.set()
        if self.is_alive() and threading.current_thread() is not self:
            self.join(timeout=2.0)
        if not self.is_alive():
            self._shutdown()

    def run(self) -> None:
        try:
            self._seed = self._seed_fn() if self._seed_fn is not None else None
            if self._seed is not None:
                self._feedback_left_joints = list(self._seed.left_joints)
                self._feedback_right_joints = list(self._seed.right_joints)
                self._feedback_at = time.monotonic()
            self._initialize()
            self._control_initialized = True
            self._ready_event.set()
            stats_started = time.perf_counter()
            stats_step_total_s = 0.0
            stats_step_max_s = 0.0
            stats_period_total_s = 0.0
            stats_period_max_s = 0.0
            stats_period_count = 0
            last_loop_at = None
            step_count = 0
            while not self._stop_event.is_set():
                step_started = time.perf_counter()
                self.step_once()
                step_ended = time.perf_counter()
                step_duration = step_ended - step_started
                stats_step_total_s += step_duration
                stats_step_max_s = max(stats_step_max_s, step_duration)
                step_count += 1
                if last_loop_at is not None:
                    period = step_ended - last_loop_at
                    stats_period_total_s += period
                    stats_period_max_s = max(stats_period_max_s, period)
                    stats_period_count += 1
                last_loop_at = step_ended
                if step_ended - stats_started >= 1.0:
                    elapsed = step_ended - stats_started
                    avg_period = (
                        stats_period_total_s / stats_period_count if stats_period_count else 0.0
                    )
                    logger.info(
                        "jaka_humanoid control timing: hz=%.1f step_count=%d "
                        "avg_step_ms=%.2f max_step_ms=%.2f avg_period_ms=%.2f "
                        "max_period_ms=%.2f cmd_left_head=%s fb_left_head=%s "
                        "cmd_right_head=%s fb_right_head=%s",
                        step_count / elapsed if elapsed > 0 else 0.0,
                        step_count,
                        (stats_step_total_s / step_count) * 1000.0 if step_count else 0.0,
                        stats_step_max_s * 1000.0,
                        avg_period * 1000.0,
                        stats_period_max_s * 1000.0,
                        list(self._cmd_left_joints or [])[:3],
                        list(self._feedback_left_joints or [])[:3],
                        list(self._cmd_right_joints or [])[:3],
                        list(self._feedback_right_joints or [])[:3],
                    )
                    stats_started = step_ended
                    stats_step_total_s = 0.0
                    stats_step_max_s = 0.0
                    stats_period_total_s = 0.0
                    stats_period_max_s = 0.0
                    stats_period_count = 0
                    step_count = 0
                self._stop_event.wait(self._period_s)
        except BaseException as exc:
            self._error = exc
            self._ready_event.set()
            logger.error("jaka_humanoid control loop stopped: %s", exc, exc_info=True)
        finally:
            self._shutdown()

    def _read_joint_feedback_strict(self) -> Tuple[List[float], List[float]]:
        """Read fresh arm joints; fall back to the seed only when no reader exists."""
        if self._feedback_fn is not None:
            result = self._feedback_fn()
            if not isinstance(result, tuple) or len(result) != 2:
                raise RuntimeError("joint feedback must return (left, right)")
            left = [float(v) for v in result[0]]
            right = [float(v) for v in result[1]]
            if len(left) != self._arm_counts[0] or len(right) != self._arm_counts[1]:
                raise RuntimeError(
                    "jaka_humanoid joint feedback returned unexpected arm lengths: "
                    f"left={len(left)} right={len(right)} expected={self._arm_counts}"
                )
            return left, right
        if self._seed is not None:
            return list(self._seed.left_joints), list(self._seed.right_joints)
        raise RuntimeError("jaka_humanoid has no joint feedback for startup hold")

    def _write_joint_servo(self, robot_id: int, joints: Sequence[float]) -> None:
        values = [float(v) for v in joints]
        if len(values) == 6:
            _call_sdk(
                self._robot,
                "edg_servo_j",
                values,
                CONTROL_MOVE_MODE_ABS,
                CONTROL_JOINT_STEP_NUM,
                robot_id,
            )
            return
        if len(values) != N_ARM_JOINTS:
            raise RuntimeError(f"jaka_humanoid unexpected arm joint count: {len(values)}")
        if self._c_writer is None:
            raise RuntimeError(
                "jaka_humanoid 7-joint EDG servo requires the jakaAPI "
                "shared library (check hardware.config.sdk_root)"
            )
        handle = getattr(self._robot, "handle", None)
        if not isinstance(handle, int) or handle < 0:
            raise RuntimeError(f"jaka_humanoid SDK robot has no usable control handle: {handle!r}")
        self._c_writer.servo_joint(
            handle,
            robot_id,
            values,
            CONTROL_MOVE_MODE_ABS,
            CONTROL_JOINT_STEP_NUM,
        )

    def _hold_arm_joints(self, robot_id: int, joints: Sequence[float]) -> None:
        """Send an immediate joint hold at *joints* and keep it active."""
        values = [float(v) for v in joints]
        if len(values) not in ARM_JOINT_COUNTS:
            raise RuntimeError(f"jaka_humanoid unexpected arm joint count: {len(values)}")
        if robot_id == 0:
            self._cmd_left_joints = list(values)
            self._goal_left_joints = list(values)
            self._vel_left_joints = [0.0] * len(values)
        else:
            self._cmd_right_joints = list(values)
            self._goal_right_joints = list(values)
            self._vel_right_joints = [0.0] * len(values)
        self._arm_modes[robot_id] = "joint"
        self._active_arms.add(robot_id)
        self._write_joint_servo(robot_id, values)
        _call_sdk(self._robot, "edg_send")

    def _initialize(self) -> None:
        # Match the SDK dual-arm example: exit any old servo mode *before*
        # powering on and enabling the robot.  Calling servo_move_enable(False)
        # after enable_robot() can leave the arms disabled ("下使能") while the
        # subsequent servo_move_enable(True) still returns success.
        for robot_id in (0, 1):
            try:
                _call_sdk(self._robot, "servo_move_enable", False, True, robot_id)
            except RuntimeError:
                logger.warning(
                    "JAKA servo_move_enable(False) failed for arm %d before power-on",
                    robot_id,
                    exc_info=True,
                )
        # The SDK example disables the servo filter before enabling servo mode.
        _call_sdk(self._robot, "servo_move_use_none_filter")
        _call_sdk(self._robot, "power_on")
        _call_sdk(self._robot, "enable_robot")
        # Abort any residual motion before entering EDG servo mode.
        _call_sdk(self._robot, "motion_abort")
        try:
            _call_sdk(self._robot, "edg_init", True)
        except TypeError:
            _call_sdk(self._robot, "edg_init", True, "0.0.0.0", 10010)
        # Read before enabling anything: if feedback is unavailable, fail with
        # the robot still unpowered in servo mode.
        initial_left, initial_right = self._read_joint_feedback_strict()
        for robot_id in (0, 1):
            self._servo_arms.add(robot_id)
            try:
                _call_sdk(self._robot, "servo_move_enable", True, True, robot_id)
            except BaseException:
                # The enable call may have partially taken effect; try to put
                # this arm back into a safe disabled state before propagating.
                if self._disable_servo_arm(robot_id):
                    self._servo_arms.discard(robot_id)
                raise
            try:
                post_left, post_right = self._read_joint_feedback_strict()
            except Exception as exc:
                logger.error(
                    "jaka_humanoid could not refresh joint feedback after enabling arm %d; "
                    "sending hold at pre-enable feedback before stopping",
                    robot_id,
                    exc_info=True,
                )
                fallback = initial_left if robot_id == 0 else initial_right
                self._hold_arm_joints(robot_id, fallback)
                raise RuntimeError(
                    f"jaka_humanoid joint feedback unavailable after enabling arm {robot_id}"
                ) from exc
            self._feedback_left_joints = list(post_left)
            self._feedback_right_joints = list(post_right)
            self._feedback_at = time.monotonic()
            hold_joints = post_left if robot_id == 0 else post_right
            self._hold_arm_joints(robot_id, hold_joints)
            logger.info(
                "jaka_humanoid arm %d enabled and held at joints=%s",
                robot_id,
                _format_floats(hold_joints),
            )
        if self._body_control_enabled:
            self._servo_ext = True
            try:
                _call_sdk(self._robot, "servo_move_ext", True)
            except BaseException:
                if self._disable_servo_ext():
                    self._servo_ext = False
                raise

    def _abort_motion(self) -> None:
        for attempt in range(1, SERVO_DISABLE_ATTEMPTS + 1):
            try:
                _call_sdk(self._robot, "motion_abort")
                return
            except Exception as exc:
                logger.warning(
                    "JAKA motion_abort failed during shutdown (attempt %d/%d): %s",
                    attempt,
                    SERVO_DISABLE_ATTEMPTS,
                    exc,
                )
                if attempt < SERVO_DISABLE_ATTEMPTS:
                    time.sleep(SERVO_DISABLE_RETRY_DELAY_S)
        logger.error("JAKA motion_abort failed during shutdown after all attempts")

    def _disable_servo_arm(self, robot_id: int) -> bool:
        for attempt in range(1, SERVO_DISABLE_ATTEMPTS + 1):
            try:
                _call_sdk(self._robot, "servo_move_enable", False, True, robot_id)
                return True
            except Exception as exc:
                logger.warning(
                    "JAKA servo_move_enable(False) failed for arm %d (attempt %d/%d): %s",
                    robot_id,
                    attempt,
                    SERVO_DISABLE_ATTEMPTS,
                    exc,
                )
                if attempt < SERVO_DISABLE_ATTEMPTS:
                    time.sleep(SERVO_DISABLE_RETRY_DELAY_S)
        logger.error(
            "JAKA servo_move_enable(False) failed for arm %d after all attempts; "
            "keeping it in the shutdown retry set",
            robot_id,
        )
        return False

    def _disable_servo_ext(self) -> bool:
        for attempt in range(1, SERVO_DISABLE_ATTEMPTS + 1):
            try:
                _call_sdk(self._robot, "servo_move_ext", False)
                return True
            except Exception as exc:
                logger.warning(
                    "JAKA servo_move_ext(False) failed (attempt %d/%d): %s",
                    attempt,
                    SERVO_DISABLE_ATTEMPTS,
                    exc,
                )
                if attempt < SERVO_DISABLE_ATTEMPTS:
                    time.sleep(SERVO_DISABLE_RETRY_DELAY_S)
        logger.error("JAKA servo_move_ext(False) failed after all attempts")
        return False

    def _shutdown(self) -> None:
        with self._shutdown_lock:
            if self._shutdown_done:
                return
            # EDG commands can keep executing after the control loop stops.
            # Abort the residual trajectory before dropping servo mode so a
            # later run cannot fight a still-moving robot.
            self._abort_motion()
            if self._servo_ext and self._disable_servo_ext():
                self._servo_ext = False
            for robot_id in sorted(list(self._servo_arms)):
                if self._disable_servo_arm(robot_id):
                    self._servo_arms.discard(robot_id)
            # Only mark shutdown complete when every enabled arm/ext axis was
            # confirmed disabled.  A later stop()/wait_ready() call retries.
            if not self._servo_arms and not self._servo_ext:
                self._shutdown_done = True

    def _refresh_feedback(self) -> None:
        """Read fresh arm feedback for tracking and staleness guards."""
        if self._feedback_fn is None:
            return
        try:
            result = self._feedback_fn()
            if not isinstance(result, tuple) or len(result) != 2:
                raise RuntimeError("joint feedback must return (left, right)")
            left = [float(v) for v in result[0]]
            right = [float(v) for v in result[1]]
        except Exception as exc:
            age = time.monotonic() - self._feedback_at
            if self._feedback_at == 0.0 or age > MAX_FEEDBACK_AGE_S:
                raise RuntimeError(
                    f"jaka_humanoid joint feedback stale/unavailable (age={age:.3f}s): {exc}"
                ) from exc
            logger.warning("jaka_humanoid joint feedback read failed: %s", exc)
            return
        self._feedback_left_joints = left
        self._feedback_right_joints = right
        self._feedback_at = time.monotonic()

    def _check_joint_tracking(self, robot_id: int, command: Sequence[float]) -> None:
        if self._feedback_fn is None:
            return
        age = time.monotonic() - self._feedback_at
        if self._feedback_at == 0.0 or age > MAX_FEEDBACK_AGE_S:
            raise RuntimeError(
                f"jaka_humanoid arm {robot_id} joint feedback stale (age={age:.3f}s)"
            )
        measured = self._feedback_left_joints if robot_id == 0 else self._feedback_right_joints
        if measured is None or len(measured) != len(command):
            raise RuntimeError(
                f"jaka_humanoid arm {robot_id} feedback length "
                f"{None if measured is None else len(measured)} != {len(command)}"
            )
        diffs = [abs(float(command[i]) - measured[i]) for i in range(len(command))]
        error = max(diffs)
        if error > MAX_JOINT_TRACKING_ERROR_RAD:
            worst = diffs.index(error)
            raise RuntimeError(
                f"jaka_humanoid arm {robot_id} tracking error {error:.4f} rad exceeds "
                f"{MAX_JOINT_TRACKING_ERROR_RAD:.2f} rad at joint[{worst}] "
                f"(command={float(command[worst]):.4f}, measured={float(measured[worst]):.4f})"
            )

    def step_once(self) -> None:
        """Apply the latest targets once; exposed for tests and the loop."""
        with self._target_lock:
            targets = self._targets
        self._refresh_feedback()
        self._apply_targets(targets)
        arm_sent = False
        for robot_id in sorted(self._active_arms):
            mode = self._arm_modes.get(robot_id)
            if mode == "joint":
                current = self._cmd_left_joints if robot_id == 0 else self._cmd_right_joints
                goal = self._goal_left_joints if robot_id == 0 else self._goal_right_joints
                assert current is not None and goal is not None
                previous_velocity = (
                    self._vel_left_joints if robot_id == 0 else self._vel_right_joints
                )
                updated, velocity = _acceleration_limited_joint_step(
                    current,
                    goal,
                    previous_velocity,
                    max_speed=MAX_JOINT_SPEED_RAD_S,
                    max_acceleration=MAX_JOINT_ACCEL_RAD_S2,
                    period_s=self._period_s,
                    plan_period_s=self._waypoint_period_s,
                )
                if robot_id == 0:
                    self._cmd_left_joints = updated
                    self._vel_left_joints = velocity
                else:
                    self._cmd_right_joints = updated
                    self._vel_right_joints = velocity
                self._check_joint_tracking(robot_id, updated)
                self._write_joint_servo(robot_id, updated)
                arm_sent = True
            elif mode == "eef":
                current = self._cmd_left_eef if robot_id == 0 else self._cmd_right_eef
                goal = self._goal_left_eef if robot_id == 0 else self._goal_right_eef
                assert current is not None and goal is not None
                linear = _clamp_vector_step(
                    current[:3], goal[:3], MAX_EEF_LINEAR_SPEED_M_S * self._period_s
                )
                angular = _clamp_axis_step(
                    current[3:],
                    goal[3:],
                    [MAX_EEF_ANGULAR_SPEED_RAD_S * self._period_s] * 3,
                )
                updated = linear + angular
                if robot_id == 0:
                    self._cmd_left_eef = updated
                else:
                    self._cmd_right_eef = updated
                pose = [
                    updated[0] * 1000.0,
                    updated[1] * 1000.0,
                    updated[2] * 1000.0,
                    updated[3],
                    updated[4],
                    updated[5],
                ]
                _call_sdk(
                    self._robot,
                    "edg_servo_p",
                    pose,
                    CONTROL_MOVE_MODE_ABS,
                    CONTROL_EEF_STEP_NUM,
                    robot_id,
                )
                arm_sent = True
            else:
                continue

        ext_sent = False
        if self._ext_active and self._cmd_ext is not None and self._goal_ext is not None:
            scaled_max = []
            for index in range(len(self._cmd_ext)):
                if index == 0:
                    speed = MAX_EXT_LINEAR_SPEED_M_S
                else:
                    speed = MAX_EXT_ANGULAR_SPEED_RAD_S
                scaled_max.append(speed * self._period_s)
            updated_ext = _clamp_axis_step(self._cmd_ext, self._goal_ext, scaled_max)
            self._cmd_ext = updated_ext
            raw = []
            for index, value in enumerate(updated_ext):
                scale = EXT_AXIS_SCALES[index] if index < len(EXT_AXIS_SCALES) else 1.0
                raw.append(value / scale if scale else 0.0)
            _call_sdk(
                self._robot,
                "edg_ext_servo_j",
                CONTROL_EXT_ALL,
                raw,
                CONTROL_MOVE_MODE_ABS,
                1,
            )
            ext_sent = True

        if arm_sent and ext_sent:
            _call_sdk(self._robot, "edg_send_with_ext")
        elif arm_sent:
            _call_sdk(self._robot, "edg_send")
        elif ext_sent:
            _call_sdk(self._robot, "edg_send_ext")

        self._write_grippers()

    def _fresh_seed(self) -> Optional[_ControlSeed]:
        if self._seed_fn is None:
            return None
        try:
            return self._seed_fn()
        except Exception:
            logger.warning(
                "jaka_humanoid could not refresh control seed before an arm mode change",
                exc_info=True,
            )
            return None

    def _seed_arm(self, robot_id: int, mode: str) -> None:
        seed = self._fresh_seed()
        if seed is None:
            return
        if mode == "joint":
            values = seed.left_joints if robot_id == 0 else seed.right_joints
            if values:
                if robot_id == 0:
                    self._cmd_left_joints = list(values)
                    self._vel_left_joints = [0.0] * len(values)
                else:
                    self._cmd_right_joints = list(values)
                    self._vel_right_joints = [0.0] * len(values)
        else:
            values = seed.left_eef if robot_id == 0 else seed.right_eef
            if values is not None:
                if robot_id == 0:
                    self._cmd_left_eef = list(values)
                else:
                    self._cmd_right_eef = list(values)

    def _apply_targets(self, targets: _ControlTargets) -> None:
        seed = self._seed
        if targets.left_joints is not None or targets.left_eef is not None:
            mode = "joint" if targets.left_joints is not None else "eef"
            command = self._cmd_left_joints if mode == "joint" else self._cmd_left_eef
            if self._arm_modes.get(0) != mode or command is None:
                self._seed_arm(0, mode)
        if targets.left_joints is not None:
            if self._cmd_left_joints is None:
                raise RuntimeError(
                    "jaka_humanoid cannot start left joint control without current joint positions"
                )
            self._goal_left_joints = list(targets.left_joints)
            self._arm_modes[0] = "joint"
            self._active_arms.add(0)
        if targets.left_eef is not None:
            if self._cmd_left_eef is None:
                raise RuntimeError(
                    "jaka_humanoid cannot start left EEF control without a current pose"
                )
            self._goal_left_eef = list(targets.left_eef)
            self._arm_modes[0] = "eef"
            self._active_arms.add(0)
        if targets.right_joints is not None or targets.right_eef is not None:
            mode = "joint" if targets.right_joints is not None else "eef"
            command = self._cmd_right_joints if mode == "joint" else self._cmd_right_eef
            if self._arm_modes.get(1) != mode or command is None:
                self._seed_arm(1, mode)
        if targets.right_joints is not None:
            if self._cmd_right_joints is None:
                raise RuntimeError(
                    "jaka_humanoid cannot start right joint control without current joint positions"
                )
            self._goal_right_joints = list(targets.right_joints)
            self._arm_modes[1] = "joint"
            self._active_arms.add(1)
        if targets.right_eef is not None:
            if self._cmd_right_eef is None:
                raise RuntimeError(
                    "jaka_humanoid cannot start right EEF control without a current pose"
                )
            self._goal_right_eef = list(targets.right_eef)
            self._arm_modes[1] = "eef"
            self._active_arms.add(1)
        if self._body_control_enabled and (
            targets.body_joints is not None or targets.head_joints is not None
        ):
            if self._cmd_ext is None:
                if seed is None:
                    raise RuntimeError(
                        "jaka_humanoid cannot start external-axis control without "
                        "current axis positions"
                    )
                self._cmd_ext = list(seed.ext)
            if self._goal_ext is None:
                self._goal_ext = list(self._cmd_ext)
            if targets.body_joints is not None:
                self._goal_ext[:N_BODY_AXES] = list(targets.body_joints)
            if targets.head_joints is not None:
                start = N_BODY_AXES
                self._goal_ext[start : start + N_HEAD_AXES] = list(targets.head_joints)
            self._ext_active = True
        for name, value in targets.grippers.items():
            if name not in self._grippers:
                if name not in self._gripper_warned:
                    self._gripper_warned.add(name)
                    logger.warning("jaka_humanoid gripper %r is not enabled; ignoring target", name)
                continue
            self._gripper_targets[name] = value

    def _write_grippers(self) -> None:
        now = time.monotonic()
        for name, value in list(self._gripper_targets.items()):
            gripper = self._grippers.get(name)
            if gripper is None:
                continue
            last = self._last_gripper_write.get(name)
            if last is not None and now - last < _HL_GRIPPER_POLL_INTERVAL_S:
                continue
            self._last_gripper_write[name] = now
            try:
                gripper.write_opening(value)
            except Exception as exc:
                logger.warning("jaka_humanoid gripper %r write failed: %s", name, exc)


class JakaHumanoidHardwareAdapter(IRobotHardwareAdapter):
    """JAKA K1/Kargo humanoid adapter with observation and downstream control."""

    def __init__(
        self,
        config: Optional[Mapping[str, Any]] = None,
        *,
        _config_dir: str = "",
    ) -> None:
        self._cfg = dict(config or {})
        self._config_dir = str(_config_dir or "")
        self._sdk_root = str(self._cfg.get("sdk_root") or "").strip()
        self._ip = str(self._cfg.get("ip") or "").strip()
        if not self._ip:
            raise ValueError("jaka_humanoid requires hardware.config.ip")
        self._camera_enabled, self._camera_specs = _parse_camera_settings(self._cfg)
        self._cameras: Dict[str, _OpenCVCamera] = {}
        self._gripper_specs = _parse_gripper_settings(self._cfg)
        self._body_control_enabled = _parse_body_control_enabled(self._cfg)
        self._dry_run = bool(self._cfg.get("dry_run", False))
        self._dry_run_action_seq = 0
        self._grippers: Dict[str, _HLGripper] = {}
        self._robot: Any = None
        self._connected = False
        self._eef_pose_warned = False
        self._dual_joint_reader: Optional[_JakaDualJointReader] = None
        self._dual_joint_reader_attempted = False
        self._dual_joint_warned = False
        self._control_thread: Optional[_JakaControlThread] = None
        self._arm_counts: Tuple[int, int] = (N_ARM_JOINTS, N_ARM_JOINTS)
        self._ext_axes = N_EXT_AXES

    def connect(self) -> None:
        if self._connected and self._robot is not None:
            return
        sdk = _load_jkrc(self._sdk_root)
        robot = sdk.RC(self._ip)
        result = robot.login()
        if _ret_code(result) != 0:
            try:
                robot.logout()
            except Exception:
                logger.debug("JAKA logout after failed login raised", exc_info=True)
            raise RuntimeError(f"JAKA controller login failed: {result!r}")
        self._eef_pose_warned = False
        self._dual_joint_reader = None
        self._dual_joint_reader_attempted = False
        self._dual_joint_warned = False
        self._control_thread = None
        self._arm_counts = (N_ARM_JOINTS, N_ARM_JOINTS)
        self._ext_axes = N_EXT_AXES
        try:
            self._start_cameras()
            self._start_grippers()
        except Exception:
            self._stop_cameras()
            self._stop_grippers()
            try:
                robot.logout()
            except Exception:
                logger.debug("JAKA logout after observation setup failure raised", exc_info=True)
            raise
        self._robot = robot
        self._connected = True
        logger.info(
            "jaka_humanoid connected to %s (observation ready; dry_run=%s; control starts "
            "on first downstream action; cameras=%s grippers=%s)",
            self._ip,
            self._dry_run,
            sorted(self._cameras),
            sorted(self._grippers),
        )

    def disconnect(self) -> None:
        thread, self._control_thread = self._control_thread, None
        if thread is not None:
            try:
                thread.stop()
            except Exception:
                logger.warning("failed to stop jaka_humanoid control thread", exc_info=True)
        robot = self._robot
        self._robot = None
        self._connected = False
        self._stop_cameras()
        self._stop_grippers()
        if robot is not None:
            try:
                robot.logout()
            except Exception:
                logger.warning("JAKA logout failed during disconnect", exc_info=True)

    def _start_cameras(self) -> None:
        for name, spec in self._camera_specs.items():
            camera = _OpenCVCamera(spec)
            self._cameras[name] = camera
            camera.start()
            if not camera.wait_first_frame():
                raise RuntimeError(
                    f"camera {name!r} produced no frame within {_CAMERA_FIRST_FRAME_TIMEOUT_S:.1f}s"
                )

    def _stop_cameras(self) -> None:
        cameras, self._cameras = self._cameras, {}
        for name, camera in cameras.items():
            try:
                camera.stop()
            except Exception:
                logger.warning("failed to stop jaka_humanoid camera %r", name, exc_info=True)

    def _start_grippers(self) -> None:
        for name, spec in self._gripper_specs.items():
            gripper = _HLGripper(spec)
            self._grippers[name] = gripper
            gripper.start()

    def _stop_grippers(self) -> None:
        grippers, self._grippers = self._grippers, {}
        for name, gripper in grippers.items():
            try:
                gripper.stop()
            except Exception:
                logger.warning("failed to stop jaka_humanoid gripper %r", name, exc_info=True)

    def _gripper_states(self) -> Optional[Dict[str, Any]]:
        names: List[str] = []
        positions: List[float] = []
        for name, gripper in self._grippers.items():
            opening = gripper.latest()
            if opening is None:
                continue
            names.append(f"{name}_gripper")
            positions.append(float(opening))
        if not names:
            return None
        return {"names": names, "position": positions}

    def _capture_camera_frames(self) -> Dict[str, np.ndarray]:
        frames: Dict[str, np.ndarray] = {}
        for name, camera in self._cameras.items():
            frame = camera.get_latest_frame()
            if frame is None:
                logger.warning(
                    "jaka_humanoid camera %r has no frame yet; skipping it in observation",
                    name,
                )
                continue
            frames[name] = frame
        return frames

    def get_observation(self) -> Mapping[str, Any]:
        if not self._connected or self._robot is None:
            raise RuntimeError("jaka_humanoid adapter is not connected")
        robot = self._robot
        left, right = self._read_arm_joints(robot)
        ext = self._read_ext_status(robot)
        joint_names = _arm_joint_names(len(left)) + EXT_JOINT_NAMES[: len(ext)]
        observation: Dict[str, Any] = {
            "joint_states": {
                "names": list(joint_names),
                "position": list(left) + list(right) + list(ext),
            }
        }
        eef_poses = self._read_eef_poses(robot, left, right)
        if eef_poses is not None:
            observation["end_effector_poses"] = {
                "names": list(EEF_POSE_NAMES),
                "pose": eef_poses,
            }
        gripper_states = self._gripper_states()
        if gripper_states is not None:
            observation["end_effector_states"] = gripper_states
        observation.update(self._capture_camera_frames())
        if self._camera_specs:
            observation["camera_intrinsics"] = _camera_intrinsics_from_specs(self._camera_specs)
        return observation

    def _ensure_c_reader(self, *, warn: bool) -> Optional[_JakaDualJointReader]:
        if not self._dual_joint_reader_attempted:
            self._dual_joint_reader_attempted = True
            try:
                self._dual_joint_reader = _JakaDualJointReader(self._sdk_root)
            except Exception as exc:
                self._dual_joint_reader = None
                if warn:
                    self._warn_dual_joint_once(exc)
        return self._dual_joint_reader

    def _read_arm_joints(self, robot: Any) -> Tuple[List[float], List[float]]:
        left, right = _parse_dual_joint_result(robot.get_robot_joint_position())
        if len(left) == N_ARM_JOINTS and len(right) == N_ARM_JOINTS:
            return left, right
        reader = self._ensure_c_reader(warn=True)
        if reader is not None:
            handle = getattr(robot, "handle", None)
            if not isinstance(handle, int):
                self._warn_dual_joint_once(RuntimeError("SDK robot object has no integer handle"))
                return left, right
            try:
                c_left, c_right = reader.read(handle)
            except Exception as exc:
                self._warn_dual_joint_once(exc)
            else:
                selected = _c_arm_joints_for_controller(left, right, c_left, c_right)
                if selected is not None:
                    return selected
                self._warn_dual_joint_once(
                    RuntimeError(f"C API returned {len(c_left)}+{len(c_right)} joints")
                )
        return left, right

    def _warn_dual_joint_once(self, exc: BaseException) -> None:
        if self._dual_joint_warned:
            return
        self._dual_joint_warned = True
        logger.warning(
            "jaka_humanoid C API joint feedback unavailable (%s); "
            "using the SDK-reported arm joint count",
            exc,
        )

    def _read_ext_status(self, robot: Any) -> List[float]:
        try:
            result = robot.get_ext_status(-1)
        except TypeError:
            result = robot.get_ext_status()
        return _parse_ext_status_result(result)

    def _read_eef_poses(
        self, robot: Any, left: Sequence[float], right: Sequence[float]
    ) -> Optional[List[List[float]]]:
        poses: List[List[float]] = []
        reader = self._ensure_c_reader(warn=False)
        handle = getattr(robot, "handle", None)
        for robot_id, joints in ((0, left), (1, right)):
            pose: Optional[List[float]] = None
            if (
                reader is not None
                and hasattr(reader, "forward_kinematics")
                and isinstance(handle, int)
                and handle >= 0
            ):
                try:
                    raw_pose = reader.forward_kinematics(handle, robot_id, list(joints))
                    pose = _parse_tcp_pose_result((0, raw_pose))
                except Exception:
                    pose = None
            if pose is None:
                try:
                    try:
                        result = robot.kine_forward(robot_id, list(joints))
                    except TypeError:
                        result = robot.kine_forward(list(joints))
                    pose = _parse_tcp_pose_result(result)
                except Exception as exc:
                    self._warn_eef_once(exc)
                    return None
            if pose is None:
                self._warn_eef_once(RuntimeError("kine_forward returned no valid pose"))
                return None
            poses.append(pose)
        return poses

    def _warn_eef_once(self, exc: BaseException) -> None:
        if self._eef_pose_warned:
            return
        self._eef_pose_warned = True
        logger.warning(
            "jaka_humanoid kine_forward unavailable (%s); publishing joint_states only",
            exc,
        )

    def _control_seed(self) -> _ControlSeed:
        robot = self._robot
        if robot is None:
            raise RuntimeError("jaka_humanoid adapter is not connected")
        left, right = self._read_arm_joints(robot)
        ext = self._read_ext_status(robot)
        poses = self._read_eef_poses(robot, left, right)
        left_eef = _pose_action_to_rpy(poses[0], "left_ee") if poses else None
        right_eef = _pose_action_to_rpy(poses[1], "right_ee") if poses else None
        return _ControlSeed(
            left_joints=left,
            right_joints=right,
            left_eef=left_eef,
            right_eef=right_eef,
            ext=ext,
        )

    def _ensure_control_thread(self, seed: _ControlSeed) -> _JakaControlThread:
        if self._control_thread is None:
            self._arm_counts = (len(seed.left_joints), len(seed.right_joints))
            self._ext_axes = len(seed.ext)
            c_writer = self._ensure_c_reader(warn=True)
            self._control_thread = _JakaControlThread(
                self._robot,
                self._arm_counts,
                self._ext_axes,
                self._grippers,
                self._control_seed,
                c_writer=c_writer,
                feedback_fn=lambda: self._read_arm_joints(self._robot),
                body_control_enabled=self._body_control_enabled,
            )
            self._control_thread.start()
        return self._control_thread

    def _log_dry_run_action(
        self,
        action_index: int,
        command: Mapping[str, Any],
        targets: _ControlTargets,
        seed: _ControlSeed,
        started_at: float,
    ) -> None:
        """Log enough target/feedback detail to diagnose downstream errors."""

        elapsed_ms = (time.perf_counter() - started_at) * 1000.0
        logger.info(
            "jaka_humanoid adapter dry-run action #%d keys=%s elapsed_ms=%.3f",
            action_index,
            sorted(str(key) for key in command),
            elapsed_ms,
        )
        for arm_name, current in (("left", seed.left_joints), ("right", seed.right_joints)):
            target = getattr(targets, f"{arm_name}_joints")
            if target is None:
                continue
            names = _arm_joint_names(len(current))
            deltas = [float(goal) - float(actual) for goal, actual in zip(target, current)]
            if deltas:
                max_index = max(range(len(deltas)), key=lambda index: abs(deltas[index]))
                max_detail = f"{names[max_index]}={deltas[max_index]:+.6f}"
            else:
                max_detail = "n/a"
            logger.info(
                "jaka_humanoid adapter dry-run   %s_joints target=%s current=%s delta=%s "
                "max_abs=%.6f at %s",
                arm_name,
                _format_floats(target),
                _format_floats(current),
                _format_floats(deltas),
                max((abs(value) for value in deltas), default=0.0),
                max_detail,
            )
        for arm_name, current_eef in (("left", seed.left_eef), ("right", seed.right_eef)):
            target_eef = getattr(targets, f"{arm_name}_eef")
            if target_eef is None:
                continue
            if current_eef is None:
                position_delta = None
                rotation_delta = None
            else:
                position_delta = math.sqrt(
                    sum(
                        (float(target_eef[index]) - float(current_eef[index])) ** 2
                        for index in range(3)
                    )
                )
                rotation_delta = [
                    float(target_eef[index]) - float(current_eef[index]) for index in range(3, 6)
                ]
            logger.info(
                "jaka_humanoid adapter dry-run   %s_eef target=%s current=%s "
                "position_delta_m=%s rpy_delta_rad=%s",
                arm_name,
                _format_floats(target_eef),
                _format_floats(current_eef),
                "None" if position_delta is None else f"{position_delta:.6f}",
                _format_floats(rotation_delta),
            )
        logger.info(
            "jaka_humanoid adapter dry-run   ext_current=%s body_target=%s head_target=%s "
            "grippers=%s",
            _format_floats(seed.ext),
            _format_floats(targets.body_joints),
            _format_floats(targets.head_joints),
            {name: f"{float(value):.3f}" for name, value in sorted(targets.grippers.items())},
        )

    def send_action(self, command: Mapping[str, Any]) -> None:
        if not self._connected or self._robot is None:
            raise RuntimeError("jaka_humanoid adapter is not connected")
        if not command:
            return
        if self._dry_run:
            started_at = time.perf_counter()
            seed = self._control_seed()
            targets = _build_control_targets(
                command,
                (len(seed.left_joints), len(seed.right_joints)),
                len(seed.ext),
            )
            self._dry_run_action_seq += 1
            self._log_dry_run_action(
                self._dry_run_action_seq,
                command,
                targets,
                seed,
                started_at,
            )
            return
        thread = self._control_thread
        if thread is None:
            seed = self._control_seed()
            arm_counts = (len(seed.left_joints), len(seed.right_joints))
            ext_axes = len(seed.ext)
        else:
            seed = None
            arm_counts = self._arm_counts
            ext_axes = self._ext_axes
        targets = _build_control_targets(command, arm_counts, ext_axes)
        if thread is None and not targets.has_motion():
            self._write_gripper_targets(targets.grippers)
            return
        if thread is None:
            assert seed is not None
            thread = self._ensure_control_thread(seed)
        thread.submit(targets)
        thread.wait_ready()

    def _write_gripper_targets(self, targets: Mapping[str, float]) -> None:
        for name, value in targets.items():
            gripper = self._grippers.get(name)
            if gripper is None:
                logger.warning("jaka_humanoid gripper %r is not enabled; ignoring target", name)
                continue
            gripper.write_opening(value)


class JakaHumanoidMockAdapter(IRobotHardwareAdapter):
    """Software mock for pipeline checks (no SDK/network)."""

    def __init__(
        self,
        config: Optional[Mapping[str, Any]] = None,
        *,
        _config_dir: str = "",
    ) -> None:
        self._cfg = dict(config or {})
        self._config_dir = str(_config_dir or "")
        self._camera_enabled, self._camera_specs = _parse_camera_settings(self._cfg)
        self._gripper_specs = _parse_gripper_settings(self._cfg)
        self._connected = False
        self._joint_positions = [float(v) for v in _MOCK_JOINT_POSITIONS]
        self._eef_poses = [list(p) for p in _MOCK_EEF_POSES]
        self._gripper_positions = dict(_MOCK_GRIPPER_OPENINGS)

    def connect(self) -> None:
        self._connected = True
        self._joint_positions = [float(v) for v in _MOCK_JOINT_POSITIONS]
        self._eef_poses = [list(p) for p in _MOCK_EEF_POSES]
        self._gripper_positions = dict(_MOCK_GRIPPER_OPENINGS)

    def disconnect(self) -> None:
        self._connected = False

    def get_observation(self) -> Mapping[str, Any]:
        if not self._connected:
            raise RuntimeError("jaka_humanoid_mock adapter is not connected")
        observation: Dict[str, Any] = {
            "joint_states": {
                "names": list(JAKA_HUMANOID_JOINT_NAMES),
                "position": [float(v) for v in self._joint_positions],
            },
            "end_effector_poses": {
                "names": list(EEF_POSE_NAMES),
                "pose": [list(p) for p in self._eef_poses],
            },
        }
        if self._gripper_specs:
            observation["end_effector_states"] = {
                "names": [f"{name}_gripper" for name in self._gripper_specs],
                "position": [
                    float(self._gripper_positions.get(name, 0.5)) for name in self._gripper_specs
                ],
            }
        if self._camera_specs:
            observation.update(_mock_camera_frames(tuple(self._camera_specs)))
            observation["camera_intrinsics"] = _camera_intrinsics_from_specs(self._camera_specs)
        return observation

    def send_action(self, command: Mapping[str, Any]) -> None:
        if not self._connected:
            raise RuntimeError("jaka_humanoid_mock adapter is not connected")
        if not command:
            return
        targets = _build_control_targets(command, (N_ARM_JOINTS, N_ARM_JOINTS), N_EXT_AXES)
        if targets.left_joints is not None:
            self._joint_positions[:N_ARM_JOINTS] = targets.left_joints
        if targets.right_joints is not None:
            self._joint_positions[N_ARM_JOINTS : 2 * N_ARM_JOINTS] = targets.right_joints
        if targets.body_joints is not None:
            start = 2 * N_ARM_JOINTS
            self._joint_positions[start : start + N_BODY_AXES] = targets.body_joints
        if targets.head_joints is not None:
            start = 2 * N_ARM_JOINTS + N_BODY_AXES
            self._joint_positions[start : start + N_HEAD_AXES] = targets.head_joints
        for robot_id, pose in ((0, targets.left_eef), (1, targets.right_eef)):
            if pose is None:
                continue
            self._eef_poses[robot_id] = list(pose[:3]) + _rpy_to_quat(pose[3:])
        for name, value in targets.grippers.items():
            self._gripper_positions[name] = value


def create_jaka_humanoid_adapter(
    config: Optional[Mapping[str, Any]] = None,
    *,
    _config_dir: str = "",
    **_: Any,
) -> JakaHumanoidHardwareAdapter:
    return JakaHumanoidHardwareAdapter(config, _config_dir=_config_dir)


def create_jaka_humanoid_mock_adapter(
    config: Optional[Mapping[str, Any]] = None,
    *,
    _config_dir: str = "",
    **_: Any,
) -> JakaHumanoidMockAdapter:
    return JakaHumanoidMockAdapter(config, _config_dir=_config_dir)


__all__ = [
    "ARM_JOINT_COUNTS",
    "BODY_JOINT_NAMES",
    "EEF_POSE_NAMES",
    "EXT_AXIS_SCALES",
    "EXT_JOINT_NAMES",
    "HEAD_JOINT_NAMES",
    "JAKA_HUMANOID_JOINT_NAMES",
    "JakaHumanoidHardwareAdapter",
    "JakaHumanoidMockAdapter",
    "LEFT_ARM_JOINT_NAMES",
    "N_ARM_JOINTS",
    "N_BODY_AXES",
    "N_EXT_AXES",
    "N_HEAD_AXES",
    "RIGHT_ARM_JOINT_NAMES",
    "create_jaka_humanoid_adapter",
    "create_jaka_humanoid_mock_adapter",
]
