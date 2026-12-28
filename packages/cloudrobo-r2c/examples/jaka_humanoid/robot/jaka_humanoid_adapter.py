"""JAKA K1/Kargo humanoid R2C adapter (observation only).

The adapter wraps the SDK V2.3.4_DUAL Python module (``jkrc``) and publishes
only observations.  ``connect()`` does a plain login; it deliberately never
powers on, enables, enters servo/EDG mode, or asks for a state/current stream.
The only SDK calls after login are the read-only observation getters:

* ``get_robot_joint_position()`` — left/right 7-DoF arm joint positions (rad)
* ``get_ext_status(-1)`` — K1 humanoid's 6 external axes (4 body + 2 head) or
  Kargo's 4 body axes (``pos_fdb``); body axis 0 is converted from mm to m,
  the remaining axes from deg to rad
* ``kine_forward(robot_id, joints)`` — optional left/right TCP poses used to
  populate ``end_effector_poses`` as 7-D poses in metres/quaternion.  If the
  controller does not answer FK, the joint observation is still published.

The downstream side is intentionally inert: ``send_action`` logs and ignores
anything it receives.  Alerts, events, ``state/current``, navigation, cameras
and gripper observations are out of scope for this integration.
"""

from __future__ import annotations

import importlib
import logging
import math
import platform
import struct
import sys
from pathlib import Path
from typing import Any, Dict, List, Mapping, Optional, Sequence, Tuple

from cloudrobo_r2c.core.interfaces import IRobotHardwareAdapter

logger = logging.getLogger(__name__)

N_ARM_JOINTS = 7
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

    left = _as_vector(left_raw, N_ARM_JOINTS, "left joints")
    right = _as_vector(right_raw, N_ARM_JOINTS, "right joints")
    if left is None or right is None:
        raise RuntimeError(
            f"JAKA get_robot_joint_position did not return two 7-joint arms: {result!r}"
        )
    return left[:N_ARM_JOINTS], right[:N_ARM_JOINTS]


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


class JakaHumanoidHardwareAdapter(IRobotHardwareAdapter):
    """Observation-only adapter for JAKA K1/Kargo humanoid controllers."""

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
        self._robot: Any = None
        self._connected = False
        self._eef_pose_warned = False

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
        self._robot = robot
        self._connected = True
        self._eef_pose_warned = False
        logger.info(
            "jaka_humanoid connected to %s (observation-only; no power/enable/EDG calls)",
            self._ip,
        )

    def disconnect(self) -> None:
        robot = self._robot
        self._robot = None
        self._connected = False
        if robot is not None:
            try:
                robot.logout()
            except Exception:
                logger.warning("JAKA logout failed during disconnect", exc_info=True)

    def get_observation(self) -> Mapping[str, Any]:
        if not self._connected or self._robot is None:
            raise RuntimeError("jaka_humanoid adapter is not connected")
        robot = self._robot
        left, right = _parse_dual_joint_result(robot.get_robot_joint_position())
        ext = self._read_ext_status(robot)
        joint_names = LEFT_ARM_JOINT_NAMES + RIGHT_ARM_JOINT_NAMES + EXT_JOINT_NAMES[: len(ext)]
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
        return observation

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
        for robot_id, joints in ((0, left), (1, right)):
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

    def send_action(self, command: Mapping[str, Any]) -> None:
        if command:
            logger.warning(
                "jaka_humanoid adapter is observation-only; ignoring action: %s",
                sorted(str(k) for k in command.keys()),
            )


class JakaHumanoidMockAdapter(IRobotHardwareAdapter):
    """Software mock for observation-only pipeline checks (no SDK/network)."""

    def __init__(
        self,
        config: Optional[Mapping[str, Any]] = None,
        *,
        _config_dir: str = "",
    ) -> None:
        self._cfg = dict(config or {})
        self._config_dir = str(_config_dir or "")
        self._connected = False

    def connect(self) -> None:
        self._connected = True

    def disconnect(self) -> None:
        self._connected = False

    def get_observation(self) -> Mapping[str, Any]:
        if not self._connected:
            raise RuntimeError("jaka_humanoid_mock adapter is not connected")
        return {
            "joint_states": {
                "names": list(JAKA_HUMANOID_JOINT_NAMES),
                "position": [float(v) for v in _MOCK_JOINT_POSITIONS],
            },
            "end_effector_poses": {
                "names": list(EEF_POSE_NAMES),
                "pose": [list(p) for p in _MOCK_EEF_POSES],
            },
        }

    def send_action(self, command: Mapping[str, Any]) -> None:
        if command:
            logger.warning(
                "jaka_humanoid_mock adapter is observation-only; ignoring action: %s",
                sorted(str(k) for k in command.keys()),
            )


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
