"""Tests for the JAKA K1/Kargo humanoid adapter (observation + control).

No JAKA SDK or controller is required: the real adapter is exercised against a
fixture-injected fake ``jkrc`` module, and the mock adapter against the shipped
YAML configs and the configurable translator.
"""

from __future__ import annotations

import importlib.util
import math
import struct
import sys
import types
from pathlib import Path
from typing import Any, Dict, List

import numpy as np
import pytest
import yaml

ROBOT_ROOT = Path(__file__).resolve().parents[1] / "examples" / "jaka_humanoid" / "robot"
if str(ROBOT_ROOT) not in sys.path:
    sys.path.insert(0, str(ROBOT_ROOT))

import jaka_humanoid_adapter as jha  # noqa: E402

_CLOUD_SPEC = importlib.util.spec_from_file_location(
    "jaka_humanoid_cloud_adapter", ROBOT_ROOT.parent / "cloud_adapter.py"
)
assert _CLOUD_SPEC is not None and _CLOUD_SPEC.loader is not None
jca = importlib.util.module_from_spec(_CLOUD_SPEC)
_CLOUD_SPEC.loader.exec_module(jca)

CONFIG_DIR = ROBOT_ROOT.parent / "config"
REAL_CONFIG = CONFIG_DIR / "robot_config.yaml"
MOCK_CONFIG = CONFIG_DIR / "robot_mock_config.yaml"

FORBIDDEN_CONTROL_CALLS = (
    "power_on",
    "power_off",
    "enable_robot",
    "disable_robot",
    "servo_move_enable",
    "edg_init",
    "edg_servo_j",
    "edg_servo_p",
    "edg_ext_servo_j",
    "movej",
    "servoj",
)


class _FakeJoint:
    def __init__(self, values: List[float]) -> None:
        self.jVal = list(values)


class _FakeRC:
    """Records every SDK call; control methods are explicit for action tests."""

    instances: List["_FakeRC"] = []
    login_ret = 0
    ext_statuses = [{"pos_fdb": 300.0}, {"pos_fdb": 180.0}, {"pos_fdb": -90.0}, {"pos_fdb": 0.0}]
    fk_error: Exception | None = None
    joint_positions = (
        [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7],
        [-0.1, -0.2, -0.3, -0.4, -0.5, -0.6, -0.7],
    )

    def __init__(self, ip: str) -> None:
        self.ip = ip
        self.calls: List[str] = []
        self.control_calls: List[tuple] = []
        self.fk_joint_lengths: List[int] = []
        self.closed = False
        self.handle = -1
        _FakeRC.instances.append(self)

    def login(self) -> List[int]:
        self.calls.append("login")
        self.handle = 17
        return [_FakeRC.login_ret]

    def logout(self) -> List[int]:
        self.calls.append("logout")
        self.closed = True
        return [0]

    def get_robot_joint_position(self) -> tuple:
        self.calls.append("get_robot_joint_position")
        left, right = self.joint_positions
        return (0, _FakeJoint(left), _FakeJoint(right))

    def get_ext_status(self, ext_id: int = -1) -> tuple:
        self.calls.append("get_ext_status")
        assert ext_id == -1
        return (0, [dict(status) for status in _FakeRC.ext_statuses])

    def kine_forward(self, robot_id: int, joints: List[float]) -> tuple:
        self.calls.append("kine_forward")
        self.fk_joint_lengths.append(len(joints))
        if _FakeRC.fk_error is not None:
            raise _FakeRC.fk_error
        x = 100.0 * (robot_id + 1)
        return (
            0,
            {
                "tran": [x, -200.0, 300.0],
                "rpy": [0.0, 0.0, math.pi / 2.0],
            },
        )

    def power_on(self) -> List[int]:
        self.calls.append("power_on")
        return [0]

    def enable_robot(self) -> List[int]:
        self.calls.append("enable_robot")
        return [0]

    def motion_abort(self) -> List[int]:
        self.calls.append("motion_abort")
        self.control_calls.append(("motion_abort",))
        return [0]

    def servo_move_use_none_filter(self) -> List[int]:
        self.calls.append("servo_move_use_none_filter")
        self.control_calls.append(("servo_move_use_none_filter",))
        return [0]

    def edg_init(self, en: bool = True, *args: Any) -> List[int]:
        self.calls.append("edg_init")
        self.control_calls.append(("edg_init", en, args))
        return [0]

    def servo_move_enable(
        self, enable: bool, is_block: bool = True, robot_id: int = 0
    ) -> List[int]:
        self.calls.append("servo_move_enable")
        self.control_calls.append(("servo_move_enable", enable, is_block, robot_id))
        return [0]

    def servo_move_ext(self, enable: bool) -> List[int]:
        self.calls.append("servo_move_ext")
        self.control_calls.append(("servo_move_ext", enable))
        return [0]

    def edg_servo_j(
        self, joint_pos: List[float], move_mode: int = 0, step_num: int = 1, robot_id: int = 0
    ) -> List[int]:
        self.calls.append("edg_servo_j")
        self.control_calls.append(("edg_servo_j", list(joint_pos), move_mode, step_num, robot_id))
        return [0]

    def edg_servo_p(
        self, end_pos: List[float], move_mode: int = 0, step_num: int = 1, robot_id: int = 0
    ) -> List[int]:
        self.calls.append("edg_servo_p")
        self.control_calls.append(("edg_servo_p", list(end_pos), move_mode, step_num, robot_id))
        return [0]

    def edg_ext_servo_j(
        self, ext_id: int, pos: List[float], move_mode: int = 0, step_num: int = 1
    ) -> List[int]:
        self.calls.append("edg_ext_servo_j")
        self.control_calls.append(("edg_ext_servo_j", ext_id, list(pos), move_mode, step_num))
        return [0]

    def edg_send(self) -> List[int]:
        self.calls.append("edg_send")
        return [0]

    def edg_send_ext(self) -> List[int]:
        self.calls.append("edg_send_ext")
        return [0]

    def edg_send_with_ext(self) -> List[int]:
        self.calls.append("edg_send_with_ext")
        return [0]

    def __getattr__(self, name: str) -> Any:
        if name in FORBIDDEN_CONTROL_CALLS:
            self.calls.append(name)
            raise AssertionError(f"Forbidden control call from observation-only adapter: {name}")
        raise AttributeError(name)


@pytest.fixture(autouse=True)
def _reset_fake_rc() -> None:
    _FakeRC.instances.clear()
    _FakeRC.login_ret = 0
    _FakeRC.ext_statuses = [
        {"pos_fdb": 300.0},
        {"pos_fdb": 180.0},
        {"pos_fdb": -90.0},
        {"pos_fdb": 0.0},
    ]
    _FakeRC.fk_error = None
    _FakeRC.joint_positions = (
        [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7],
        [-0.1, -0.2, -0.3, -0.4, -0.5, -0.6, -0.7],
    )


def _install_fake_sdk(monkeypatch: pytest.MonkeyPatch) -> None:
    module = types.ModuleType("jkrc")
    module.RC = _FakeRC
    monkeypatch.setitem(sys.modules, "jkrc", module)
    monkeypatch.setattr(jha, "_load_jkrc", lambda sdk_root="": module)


@pytest.fixture
def _fake_sdk(monkeypatch: pytest.MonkeyPatch) -> None:
    _install_fake_sdk(monkeypatch)


@pytest.fixture
def _hardware_types_known():
    """Inject entry-point names when the example package is not edge-installed."""
    from cloudrobo_r2c.robots.robot_factory import AdapterRegistry

    AdapterRegistry._ensure_scanned()
    injected = []
    for name in ("jaka_humanoid", "jaka_humanoid_mock"):
        if name not in AdapterRegistry._entry_points:
            AdapterRegistry._entry_points[name] = None
            injected.append(name)
    try:
        yield
    finally:
        for name in injected:
            AdapterRegistry._entry_points.pop(name, None)


# ---------------------------------------------------------------------------
# real adapter: lifecycle and pure observation
# ---------------------------------------------------------------------------


def test_connect_only_logs_in_and_never_controls_robot(_fake_sdk) -> None:
    adapter = jha.JakaHumanoidHardwareAdapter({"ip": "10.0.0.2"})
    adapter.connect()

    rc = _FakeRC.instances[-1]
    assert rc.ip == "10.0.0.2"
    assert rc.calls == ["login"]
    assert adapter._connected

    adapter.disconnect()
    assert rc.calls == ["login", "logout"]
    assert rc.closed
    assert not adapter._connected


def test_c_api_recovers_seven_joint_arms_when_python_returns_six(
    _fake_sdk, monkeypatch: pytest.MonkeyPatch
) -> None:
    _FakeRC.joint_positions = (
        [0.1, 0.2, 0.3, 0.4, 0.5, 0.6],
        [-0.1, -0.2, -0.3, -0.4, -0.5, -0.6],
    )
    calls: List[tuple] = []

    class _FakeDualJointReader:
        def __init__(self, sdk_root: str) -> None:
            calls.append(("init", sdk_root))

        def read(self, handle: int) -> tuple:
            calls.append(("read", handle))
            return (
                [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7],
                [-0.1, -0.2, -0.3, -0.4, -0.5, -0.6, -0.7],
            )

    monkeypatch.setattr(jha, "_JakaDualJointReader", _FakeDualJointReader)
    adapter = jha.JakaHumanoidHardwareAdapter({"ip": "10.0.0.2", "sdk_root": "SDKROOT"})
    adapter.connect()
    observation = adapter.get_observation()

    joint_states = observation["joint_states"]
    assert joint_states["names"] == (
        list(jha.LEFT_ARM_JOINT_NAMES)
        + list(jha.RIGHT_ARM_JOINT_NAMES)
        + list(jha.BODY_JOINT_NAMES)
    )
    assert len(joint_states["names"]) == 18
    assert joint_states["position"] == pytest.approx(
        [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7]
        + [-0.1, -0.2, -0.3, -0.4, -0.5, -0.6, -0.7]
        + [0.3, math.pi, -math.pi / 2.0, 0.0]
    )
    assert calls == [("init", "SDKROOT"), ("read", 17)]
    rc = _FakeRC.instances[-1]
    assert rc.calls.count("login") == 1
    assert not any(call in FORBIDDEN_CONTROL_CALLS for call in rc.calls)


def test_c_api_failure_falls_back_to_python_joint_count(
    _fake_sdk, monkeypatch: pytest.MonkeyPatch, caplog: pytest.LogCaptureFixture
) -> None:
    _FakeRC.joint_positions = (
        [0.1, 0.2, 0.3, 0.4, 0.5, 0.6],
        [-0.1, -0.2, -0.3, -0.4, -0.5, -0.6],
    )

    class _BrokenDualJointReader:
        def __init__(self, sdk_root: str) -> None:
            raise RuntimeError("jakaAPI shared library not found")

    monkeypatch.setattr(jha, "_JakaDualJointReader", _BrokenDualJointReader)
    adapter = jha.JakaHumanoidHardwareAdapter({"ip": "10.0.0.2", "sdk_root": "missing"})
    adapter.connect()
    with caplog.at_level("WARNING"):
        observation = adapter.get_observation()
    assert len(observation["joint_states"]["names"]) == 16
    assert "C API joint feedback unavailable" in caplog.text
    assert "jakaAPI shared library not found" in caplog.text


def test_real_observation_formats_joints_ext_axes_and_eef_pose(_fake_sdk) -> None:
    adapter = jha.JakaHumanoidHardwareAdapter({"ip": "10.0.0.2"})
    adapter.connect()
    observation = adapter.get_observation()

    joint_states = observation["joint_states"]
    assert joint_states["names"] == (
        list(jha.LEFT_ARM_JOINT_NAMES)
        + list(jha.RIGHT_ARM_JOINT_NAMES)
        + list(jha.BODY_JOINT_NAMES)
    )
    assert len(joint_states["names"]) == 18
    assert joint_states["position"] == pytest.approx(
        [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7]
        + [-0.1, -0.2, -0.3, -0.4, -0.5, -0.6, -0.7]
        + [0.3, math.pi, -math.pi / 2.0, 0.0]
    )

    eef = observation["end_effector_poses"]
    assert eef["names"] == ["left_ee", "right_ee"]
    assert eef["pose"][0] == pytest.approx(
        [0.1, -0.2, 0.3, 0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4)]
    )
    assert eef["pose"][1][0] == pytest.approx(0.2)
    assert eef["pose"][1][3:] == pytest.approx(eef["pose"][0][3:])
    assert "end_effector_states" not in observation

    rc = _FakeRC.instances[-1]
    assert set(rc.calls) == {
        "login",
        "get_robot_joint_position",
        "get_ext_status",
        "kine_forward",
        "kine_forward",
    }
    assert not any(call in FORBIDDEN_CONTROL_CALLS for call in rc.calls)


def test_c_api_forward_kinematics_used_for_seven_joint_arms(
    _fake_sdk, monkeypatch: pytest.MonkeyPatch
) -> None:
    """The Python kine_forward rejects 7-D joints; C API must provide FK."""
    fk_calls: List[tuple] = []

    class _FakeCFkReader:
        def __init__(self, sdk_root: str) -> None:
            pass

        def read(self, handle: int) -> tuple:
            raise AssertionError("C joint reader must not be needed for 7+7 arms")

        def forward_kinematics(self, handle: int, robot_id: int, joints: List[float]) -> list:
            fk_calls.append((handle, robot_id, list(joints)))
            x = 100.0 * (robot_id + 1)
            return [x, -200.0, 300.0, 0.0, 0.0, 0.0]

    monkeypatch.setattr(jha, "_JakaDualJointReader", _FakeCFkReader)
    adapter = jha.JakaHumanoidHardwareAdapter({"ip": "10.0.0.2", "sdk_root": "SDKROOT"})
    adapter.connect()
    observation = adapter.get_observation()

    eef = observation["end_effector_poses"]
    assert eef["names"] == ["left_ee", "right_ee"]
    assert eef["pose"][0] == pytest.approx([0.1, -0.2, 0.3, 0.0, 0.0, 0.0, 1.0])
    assert eef["pose"][1] == pytest.approx([0.2, -0.2, 0.3, 0.0, 0.0, 0.0, 1.0])
    assert fk_calls == [
        (17, 0, [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7]),
        (17, 1, [-0.1, -0.2, -0.3, -0.4, -0.5, -0.6, -0.7]),
    ]
    rc = _FakeRC.instances[-1]
    assert "kine_forward" not in rc.calls


def test_jaka_c_reader_passes_handle_pointer_and_reads_fk(monkeypatch: pytest.MonkeyPatch) -> None:
    calls: List[tuple] = []

    class _FakeFn:
        def __init__(self, impl: Any) -> None:
            self.impl = impl
            self.argtypes = None
            self.restype = None

        def __call__(self, *args: Any) -> Any:
            return self.impl(*args)

    def _handle_value(handle: Any) -> int:
        obj = getattr(handle, "_obj", handle)
        return int(obj.value)

    def get_joints(handle: Any, dual_ptr: Any) -> int:
        calls.append(("joints", _handle_value(handle)))
        dual = dual_ptr._obj
        dual.left_joint_pos.jVal[:] = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7]
        dual.right_joint_pos.jVal[:] = [-0.1, -0.2, -0.3, -0.4, -0.5, -0.6, -0.7]
        return 0

    def kine(handle: Any, robot_id: int, joint_ptr: Any, pose_ptr: Any) -> int:
        calls.append(("fk", _handle_value(handle), robot_id, list(joint_ptr._obj.jVal)))
        pose = pose_ptr._obj
        pose.tran.x = 100.0
        pose.tran.y = -200.0
        pose.tran.z = 300.0
        pose.rpy.rx = 0.1
        pose.rpy.ry = 0.2
        pose.rpy.rz = 0.3
        return 0

    class _FakeLib:
        get_robot_joint_position = _FakeFn(get_joints)
        kine_forward_with_robot = _FakeFn(kine)

    monkeypatch.setattr(jha, "_resolve_jaka_shared_library", lambda root: Path("dummy.so"))
    monkeypatch.setattr(jha.ctypes, "WinDLL", lambda path: _FakeLib(), raising=False)
    monkeypatch.setattr(jha.ctypes, "CDLL", lambda path: _FakeLib(), raising=False)
    if hasattr(jha.os, "add_dll_directory"):
        monkeypatch.setattr(jha.os, "add_dll_directory", lambda path: None)

    reader = jha._JakaDualJointReader("SDKROOT")
    left, right = reader.read(17)
    assert left == pytest.approx([0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7])
    assert right == pytest.approx([-0.1, -0.2, -0.3, -0.4, -0.5, -0.6, -0.7])
    pose = reader.forward_kinematics(17, 1, [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7])
    assert pose == pytest.approx([100.0, -200.0, 300.0, 0.1, 0.2, 0.3])
    assert calls == [
        ("joints", 17),
        ("fk", 17, 1, [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7]),
    ]


def test_jaka_c_reader_writes_seven_joint_servo_command(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    calls: List[tuple] = []

    class _FakeFn:
        def __init__(self, impl: Any) -> None:
            self.impl = impl
            self.argtypes = None
            self.restype = None

        def __call__(self, *args: Any) -> Any:
            return self.impl(*args)

    def get_joints(handle: Any, dual_ptr: Any) -> int:
        return 0

    def servo_joint(
        handle: Any, robot_id: int, joint_ptr: Any, move_mode: int, step_num: int
    ) -> int:
        obj = getattr(handle, "_obj", handle)
        calls.append(
            (
                int(obj.value),
                int(robot_id),
                list(joint_ptr._obj.jVal),
                int(move_mode),
                int(step_num),
            )
        )
        return 0

    class _FakeLib:
        get_robot_joint_position = _FakeFn(get_joints)
        edg_servo_j_with_robot = _FakeFn(servo_joint)

    monkeypatch.setattr(jha, "_resolve_jaka_shared_library", lambda root: Path("dummy.so"))
    monkeypatch.setattr(jha.ctypes, "WinDLL", lambda path: _FakeLib(), raising=False)
    monkeypatch.setattr(jha.ctypes, "CDLL", lambda path: _FakeLib(), raising=False)
    if hasattr(jha.os, "add_dll_directory"):
        monkeypatch.setattr(jha.os, "add_dll_directory", lambda path: None)

    reader = jha._JakaDualJointReader("SDKROOT")
    reader.servo_joint(17, 1, [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7], 0, 1)

    assert calls == [(17, 1, [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7], 0, 1)]


def test_fk_failure_keeps_joint_and_ext_observation(_fake_sdk) -> None:
    _FakeRC.fk_error = RuntimeError("FK unavailable")
    adapter = jha.JakaHumanoidHardwareAdapter({"ip": "10.0.0.2"})
    adapter.connect()
    observation = adapter.get_observation()
    assert "joint_states" in observation
    assert len(observation["joint_states"]["position"]) == 18
    assert "end_effector_poses" not in observation


def test_six_joint_arms_publish_sixteen_joints(_fake_sdk) -> None:
    """Kargo reports 6-DoF arms; names must follow the SDK-reported count."""
    _FakeRC.joint_positions = (
        [0.1, 0.2, 0.3, 0.4, 0.5, 0.6],
        [-0.1, -0.2, -0.3, -0.4, -0.5, -0.6],
    )
    adapter = jha.JakaHumanoidHardwareAdapter({"ip": "10.0.0.2"})
    adapter.connect()
    observation = adapter.get_observation()

    joint_states = observation["joint_states"]
    assert joint_states["names"] == (
        [f"left_arm_j{i}" for i in range(1, 7)]
        + [f"right_arm_j{i}" for i in range(1, 7)]
        + list(jha.BODY_JOINT_NAMES)
    )
    assert len(joint_states["names"]) == 16
    assert joint_states["position"] == pytest.approx(
        [0.1, 0.2, 0.3, 0.4, 0.5, 0.6]
        + [-0.1, -0.2, -0.3, -0.4, -0.5, -0.6]
        + [0.3, math.pi, -math.pi / 2.0, 0.0]
    )


def test_c_api_trims_padded_seventh_joint_for_six_joint_arms(
    _fake_sdk, monkeypatch: pytest.MonkeyPatch
) -> None:
    """The C API always returns 7 slots; Kargo's unused 7th slot is zero padding."""
    _FakeRC.joint_positions = (
        [0.1, 0.2, 0.3, 0.4, 0.5, 0.6],
        [-0.1, -0.2, -0.3, -0.4, -0.5, -0.6],
    )

    class _PaddedDualJointReader:
        def __init__(self, sdk_root: str) -> None:
            pass

        def read(self, handle: int) -> tuple:
            return (
                [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.0],
                [-0.1, -0.2, -0.3, -0.4, -0.5, -0.6, 0.0],
            )

    monkeypatch.setattr(jha, "_JakaDualJointReader", _PaddedDualJointReader)
    adapter = jha.JakaHumanoidHardwareAdapter({"ip": "10.0.0.2", "sdk_root": "SDKROOT"})
    adapter.connect()
    observation = adapter.get_observation()

    joint_states = observation["joint_states"]
    assert joint_states["names"] == (
        [f"left_arm_j{i}" for i in range(1, 7)]
        + [f"right_arm_j{i}" for i in range(1, 7)]
        + list(jha.BODY_JOINT_NAMES)
    )
    assert len(joint_states["names"]) == 16
    assert joint_states["position"] == pytest.approx(
        [0.1, 0.2, 0.3, 0.4, 0.5, 0.6]
        + [-0.1, -0.2, -0.3, -0.4, -0.5, -0.6]
        + [0.3, math.pi, -math.pi / 2.0, 0.0]
    )
    assert "end_effector_poses" in observation
    rc = _FakeRC.instances[-1]
    assert rc.fk_joint_lengths == [6, 6]


def test_mismatched_arm_joint_counts_raise(_fake_sdk) -> None:
    _FakeRC.joint_positions = ([0.0] * 6, [0.0] * 7)
    adapter = jha.JakaHumanoidHardwareAdapter({"ip": "10.0.0.2"})
    adapter.connect()
    with pytest.raises(RuntimeError, match="equal-length"):
        adapter.get_observation()


def test_ext_status_must_contain_four_axes(_fake_sdk) -> None:
    _FakeRC.ext_statuses = [{"pos_fdb": 0.0}] * 3
    adapter = jha.JakaHumanoidHardwareAdapter({"ip": "10.0.0.2"})
    adapter.connect()
    with pytest.raises(RuntimeError, match="expected at least 4"):
        adapter.get_observation()


def test_six_ext_axes_publish_humanoid_body_and_head(_fake_sdk) -> None:
    _FakeRC.ext_statuses = [
        {"pos_fdb": 300.0},
        {"pos_fdb": 180.0},
        {"pos_fdb": -90.0},
        {"pos_fdb": 0.0},
        {"pos_fdb": 30.0},
        {"pos_fdb": -15.0},
    ]
    adapter = jha.JakaHumanoidHardwareAdapter({"ip": "10.0.0.2"})
    adapter.connect()
    observation = adapter.get_observation()

    joint_states = observation["joint_states"]
    assert len(joint_states["names"]) == 20
    assert joint_states["names"][-2:] == ["head_j1", "head_j2"]
    assert joint_states["position"][-2:] == pytest.approx([math.radians(30.0), math.radians(-15.0)])


def test_login_failure_raises_and_logs_out(_fake_sdk) -> None:
    _FakeRC.login_ret = -1
    adapter = jha.JakaHumanoidHardwareAdapter({"ip": "10.0.0.2"})
    with pytest.raises(RuntimeError, match="login failed"):
        adapter.connect()
    rc = _FakeRC.instances[-1]
    assert rc.calls == ["login", "logout"]
    assert not adapter._connected


def test_send_action_passes_validated_targets_to_control_thread(
    _fake_sdk, monkeypatch: pytest.MonkeyPatch
) -> None:
    class _RecordingThread:
        def __init__(
            self,
            robot: Any,
            arm_counts: tuple,
            ext_axes: int,
            grippers: Any,
            seed_fn: Any,
            *,
            c_writer: Any = None,
            feedback_fn: Any = None,
            body_control_enabled: bool = True,
        ) -> None:
            self.robot = robot
            self.arm_counts = arm_counts
            self.ext_axes = ext_axes
            self.grippers = grippers
            self.seed_fn = seed_fn
            self.c_writer = c_writer
            self.feedback_fn = feedback_fn
            self.body_control_enabled = body_control_enabled
            self.started = False
            self.stopped = False
            self.targets: Any = None

        def start(self) -> None:
            self.started = True

        def submit(self, targets: Any) -> None:
            self.targets = targets

        def wait_ready(self) -> None:
            return None

        def stop(self) -> None:
            self.stopped = True

    monkeypatch.setattr(jha, "_JakaControlThread", _RecordingThread)
    adapter = jha.JakaHumanoidHardwareAdapter({"ip": "10.0.0.2"})
    adapter.connect()
    adapter.send_action(
        {
            "left_joints": [0.1] * 7,
            "left_joints_6": [0.2] * 6,
            "right_eef": [0.4, -0.5, 0.6, 0.0, 0.0, 0.0, 1.0],
            "left_gripper": 25.0,
        }
    )
    thread = adapter._control_thread
    assert thread is not None and thread.started
    assert thread.arm_counts == (7, 7)
    assert thread.ext_axes == 4
    assert thread.targets.left_joints == [0.1] * 7
    assert thread.targets.right_eef == pytest.approx([0.4, -0.5, 0.6, 0.0, 0.0, 0.0])
    assert thread.targets.grippers == {"left": 25.0}
    assert thread.feedback_fn is not None

    adapter.disconnect()
    assert thread.stopped


def test_gripper_only_action_does_not_start_arm_control(
    _fake_sdk, monkeypatch: pytest.MonkeyPatch
) -> None:
    class _FailingThread:
        def __init__(self, *args: Any, **kwargs: Any) -> None:
            raise AssertionError("arm control must not start for a gripper-only action")

    monkeypatch.setattr(jha, "_JakaControlThread", _FailingThread)
    adapter = jha.JakaHumanoidHardwareAdapter({"ip": "10.0.0.2"})
    adapter.connect()
    adapter.send_action({"left_gripper": 25.0})
    assert adapter._control_thread is None


def test_adapter_dry_run_observes_without_starting_control_or_writing_grippers(
    _fake_sdk, monkeypatch: pytest.MonkeyPatch
) -> None:
    class _FailingThread:
        def __init__(self, *args: Any, **kwargs: Any) -> None:
            raise AssertionError("arm control must not start in adapter dry-run")

    monkeypatch.setattr(jha, "_JakaControlThread", _FailingThread)
    adapter = jha.JakaHumanoidHardwareAdapter({"ip": "10.0.0.2", "dry_run": True})
    adapter.connect()

    class _FailingGripper:
        def write_opening(self, opening: float) -> None:
            raise AssertionError("gripper must not move in adapter dry-run")

        def latest(self) -> float:
            return 0.5

        def stop(self) -> None:
            return None

    adapter._grippers["left"] = _FailingGripper()
    adapter.send_action(
        {
            "left_joints": [0.1] * 7,
            "left_gripper": 25.0,
        }
    )
    observation = adapter.get_observation()
    assert adapter._control_thread is None
    assert "joint_states" in observation
    assert adapter._grippers["left"] is not None
    adapter.disconnect()


def test_build_control_targets_rejects_bad_lengths_and_mixed_modes() -> None:
    with pytest.raises(ValueError, match="joint count mismatch"):
        jha._build_control_targets({"left_joints": [0.0] * 6}, (7, 7), 4)
    with pytest.raises(ValueError, match="cannot send both"):
        jha._build_control_targets(
            {
                "left_joints": [0.0] * 7,
                "left_eef": [0.0] * 6,
            },
            (7, 7),
            4,
        )
    with pytest.raises(ValueError, match="more than one pose"):
        jha._build_control_targets(
            {
                "left_eef": [0.0] * 6,
                "left_eef_quat": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            },
            (7, 7),
            4,
        )
    with pytest.raises(ValueError, match="no head axes"):
        jha._build_control_targets({"head_joints": [0.0, 0.0]}, (7, 7), 4)
    with pytest.raises(ValueError, match="outside static limits"):
        jha._build_control_targets(
            {"left_joints": [0.0, 0.0, 0.0, -3.0, 0.0, 0.0, 0.0]},
            (7, 7),
            4,
        )


def test_control_thread_streams_rate_limited_edg_commands(_fake_sdk) -> None:
    rc = _FakeRC("10.0.0.2")
    rc.login()

    class _FakeCWriter:
        def __init__(self) -> None:
            self.joint_calls: List[tuple] = []

        def servo_joint(
            self,
            handle: int,
            robot_id: int,
            joints: List[float],
            move_mode: int,
            step_num: int,
        ) -> None:
            self.joint_calls.append((handle, robot_id, list(joints), move_mode, step_num))

    writer = _FakeCWriter()
    seed = jha._ControlSeed(
        left_joints=[0.0] * 7,
        right_joints=[0.0] * 7,
        left_eef=[0.0] * 6,
        right_eef=[0.0] * 6,
        ext=[0.0] * 4,
    )
    thread = jha._JakaControlThread(rc, (7, 7), 4, {}, lambda: seed, c_writer=writer)
    thread._seed = seed
    thread._initialize()
    thread.submit(jha._build_control_targets({"left_joints": [0.2] * 7}, (7, 7), 4))
    thread.step_once()

    assert rc.calls[1:13] == [
        "servo_move_enable",
        "servo_move_enable",
        "servo_move_use_none_filter",
        "power_on",
        "enable_robot",
        "motion_abort",
        "edg_init",
        "servo_move_enable",
        "edg_send",
        "servo_move_enable",
        "edg_send",
        "servo_move_ext",
    ]
    assert "edg_servo_j" not in rc.calls
    # Both arms receive an immediate hold before the first downstream target.
    assert writer.joint_calls[0][1:3] == (0, [0.0] * 7)
    assert writer.joint_calls[1][1:3] == (1, [0.0] * 7)
    left_calls = [call for call in writer.joint_calls if call[1] == 0]
    assert len(left_calls) == 2
    handle, robot_id, joints, move_mode, step_num = left_calls[1]
    assert handle == 17
    assert robot_id == 0
    assert move_mode == jha.CONTROL_MOVE_MODE_ABS
    assert step_num == jha.CONTROL_JOINT_STEP_NUM
    assert joints[0] == pytest.approx(jha.MAX_JOINT_ACCEL_RAD_S2 * jha.CONTROL_PERIOD_S**2)
    assert "edg_send" in rc.calls

    thread.submit(
        jha._build_control_targets(
            {
                "right_eef": [0.5, 0.0, 0.0, 0.0, 0.0, 0.0],
                "body_joints": [0.5, math.radians(30.0), 0.0, 0.0],
            },
            (7, 7),
            4,
        )
    )
    thread.step_once()
    pose = [call for call in rc.control_calls if call[0] == "edg_servo_p"][-1]
    assert pose[4] == jha.CONTROL_EEF_STEP_NUM
    assert pose[1][0] == pytest.approx(jha.MAX_EEF_LINEAR_SPEED_M_S / jha.CONTROL_LOOP_HZ * 1000.0)
    ext = [call for call in rc.control_calls if call[0] == "edg_ext_servo_j"][-1]
    assert ext[1] == jha.CONTROL_EXT_ALL
    assert ext[2][0] == pytest.approx(jha.MAX_EXT_LINEAR_SPEED_M_S / jha.CONTROL_LOOP_HZ / 0.001)
    assert ext[2][1] == pytest.approx(
        math.degrees(jha.MAX_EXT_ANGULAR_SPEED_RAD_S / jha.CONTROL_LOOP_HZ)
    )
    assert "edg_send_with_ext" in rc.calls

    thread._shutdown()
    assert rc.calls.count("servo_move_enable") == 6
    assert rc.calls.count("motion_abort") == 2
    assert rc.calls[-4] == "motion_abort"
    assert ("servo_move_ext", False) in rc.control_calls


def test_control_thread_increments_from_seed_without_overshooting_target(_fake_sdk) -> None:
    rc = _FakeRC("10.0.0.2")
    rc.login()
    calls: List[tuple[int, List[float]]] = []

    class _FakeCWriter:
        def servo_joint(self, handle, robot_id, joints, move_mode, step_num):
            calls.append((robot_id, list(joints)))

    seed = jha._ControlSeed(
        left_joints=[0.0] * 7,
        right_joints=[0.0] * 7,
        left_eef=[0.0] * 6,
        right_eef=[0.0] * 6,
        ext=[0.0] * 4,
    )
    goal = [0.003] * 7
    thread = jha._JakaControlThread(
        rc,
        (7, 7),
        4,
        {},
        lambda: seed,
        c_writer=_FakeCWriter(),
    )
    thread._seed = seed
    thread._initialize()
    thread.submit(jha._build_control_targets({"left_joints": goal}, (7, 7), 4))
    for _ in range(int(math.ceil(0.2 / jha.CONTROL_PERIOD_S))):
        thread.step_once()

    step = jha.MAX_JOINT_ACCEL_RAD_S2 * jha.CONTROL_PERIOD_S**2
    left_calls = [joints for robot_id, joints in calls if robot_id == 0]
    # The first left-arm call is the startup hold, then the first step.
    assert left_calls[1] == pytest.approx([step] * 7)
    assert all(max(call) <= max(goal) for call in left_calls[1:])
    assert left_calls[-1] == pytest.approx(goal, abs=2e-4)
    thread._shutdown()


def test_control_thread_uses_python_servo_for_six_joint_arms(_fake_sdk) -> None:
    rc = _FakeRC("10.0.0.2")
    rc.login()
    seed = jha._ControlSeed(
        left_joints=[0.0] * 6,
        right_joints=[0.0] * 6,
        left_eef=[0.0] * 6,
        right_eef=[0.0] * 6,
        ext=[0.0] * 4,
    )
    thread = jha._JakaControlThread(rc, (6, 6), 4, {}, lambda: seed)
    thread._seed = seed
    thread._initialize()
    thread.submit(jha._build_control_targets({"left_joints": [0.2] * 6}, (6, 6), 4))
    thread.step_once()

    assert "edg_servo_j" in rc.calls
    servo = [call for call in rc.control_calls if call[0] == "edg_servo_j" and call[4] == 0][-1]
    assert len(servo[1]) == 6
    assert servo[3] == jha.CONTROL_JOINT_STEP_NUM
    assert servo[4] == 0
    assert "edg_send" in rc.calls


def test_control_thread_holds_both_arms_at_fresh_feedback_after_enable(_fake_sdk) -> None:
    rc = _FakeRC("10.0.0.2")
    rc.login()
    seed = jha._ControlSeed(
        left_joints=[0.0] * 6,
        right_joints=[0.0] * 6,
        left_eef=[0.0] * 6,
        right_eef=[0.0] * 6,
        ext=[0.0] * 4,
    )
    left = [0.11, 0.12, 0.13, 0.14, 0.15, 0.16]
    right = [-0.21, -0.22, -0.23, -0.24, -0.25, -0.26]
    thread = jha._JakaControlThread(
        rc,
        (6, 6),
        4,
        {},
        lambda: seed,
        feedback_fn=lambda: (left, right),
        body_control_enabled=False,
    )
    thread._seed = seed
    thread._initialize()

    enable_indices = {
        robot_id: next(
            index
            for index, call in enumerate(rc.control_calls)
            if call == ("servo_move_enable", True, True, robot_id)
        )
        for robot_id in (0, 1)
    }
    for robot_id, expected in ((0, left), (1, right)):
        hold = rc.control_calls[enable_indices[robot_id] + 1]
        assert hold[0] == "edg_servo_j"
        assert hold[1] == expected
        assert hold[4] == robot_id
    assert thread._active_arms == {0, 1}
    assert thread._arm_modes == {0: "joint", 1: "joint"}
    assert thread._cmd_left_joints == left
    assert thread._cmd_right_joints == right
    assert thread._goal_left_joints == left
    assert thread._goal_right_joints == right
    thread._shutdown()


def test_control_thread_retries_failed_servo_disable_and_keeps_retry_state(_fake_sdk) -> None:
    class _FlakyDisableRC(_FakeRC):
        def __init__(self, ip: str) -> None:
            super().__init__(ip)
            self.fail_arm0_disable = False
            self.failed_disable_calls = 0

        def servo_move_enable(
            self, enable: bool, is_block: bool = True, robot_id: int = 0
        ) -> List[int]:
            if not enable and robot_id == 0 and self.fail_arm0_disable:
                self.failed_disable_calls += 1
                return [2]
            return super().servo_move_enable(enable, is_block, robot_id)

    rc = _FlakyDisableRC("10.0.0.2")
    rc.login()
    seed = jha._ControlSeed(
        left_joints=[0.0] * 6,
        right_joints=[0.0] * 6,
        left_eef=[0.0] * 6,
        right_eef=[0.0] * 6,
        ext=[0.0] * 4,
    )
    thread = jha._JakaControlThread(
        rc,
        (6, 6),
        4,
        {},
        lambda: seed,
        body_control_enabled=False,
    )
    thread._seed = seed
    thread._initialize()
    rc.fail_arm0_disable = True

    thread._shutdown()
    assert rc.failed_disable_calls == jha.SERVO_DISABLE_ATTEMPTS
    assert 0 in thread._servo_arms
    assert thread._shutdown_done is False

    rc.fail_arm0_disable = False
    thread._shutdown()
    assert thread._servo_arms == set()
    assert thread._shutdown_done is True


def test_acceleration_limited_joint_step_ramps_and_never_overshoots() -> None:
    period = jha.CONTROL_PERIOD_S
    step, velocity = jha._acceleration_limited_joint_step(
        [0.0], [1.0], [0.0], max_speed=0.1, max_acceleration=2.0, period_s=period
    )
    assert step[0] == pytest.approx(2.0 * period * period)
    assert velocity[0] == pytest.approx(2.0 * period)
    step, velocity = jha._acceleration_limited_joint_step(
        [0.0], [0.0001], [10.0], max_speed=0.1, max_acceleration=2.0, period_s=period
    )
    assert step[0] == pytest.approx(0.0001)
    assert velocity[0] == 0.0


def test_acceleration_limited_joint_step_smooths_a_15hz_waypoint() -> None:
    period = jha.CONTROL_PERIOD_S
    waypoint = 0.001
    step, velocity = jha._acceleration_limited_joint_step(
        [0.0],
        [waypoint],
        [0.0],
        max_speed=jha.MAX_JOINT_SPEED_RAD_S,
        max_acceleration=jha.MAX_JOINT_ACCEL_RAD_S2,
        period_s=period,
        plan_period_s=jha.CONTROL_WAYPOINT_PERIOD_S,
    )
    assert step[0] == pytest.approx(waypoint * period / jha.CONTROL_WAYPOINT_PERIOD_S)
    assert step[0] < waypoint
    assert velocity[0] == pytest.approx(waypoint / jha.CONTROL_WAYPOINT_PERIOD_S)


def test_control_thread_rejects_stale_or_mismatched_feedback(_fake_sdk) -> None:
    rc = _FakeRC("10.0.0.2")
    rc.login()
    seed = jha._ControlSeed(
        left_joints=[0.0] * 7,
        right_joints=[0.0] * 7,
        left_eef=[0.0] * 6,
        right_eef=[0.0] * 6,
        ext=[0.0] * 4,
    )

    class _FailingFeedback:
        def __init__(self) -> None:
            self.calls = 0

        def __call__(self) -> Any:
            self.calls += 1
            raise OSError("feedback unavailable")

    feedback = _FailingFeedback()
    thread = jha._JakaControlThread(rc, (7, 7), 4, {}, lambda: seed, feedback_fn=feedback)
    thread._seed = seed
    with pytest.raises(OSError, match="feedback unavailable"):
        thread._initialize()
    # Feedback is required before any servo is enabled.
    assert not any(call[0] == "servo_move_enable" and call[1] is True for call in rc.control_calls)

    feedback_pair = ([1.0] * 7, [0.0] * 7)

    def changing_feedback() -> Any:
        return feedback_pair[0], feedback_pair[1]

    class _FakeCWriter:
        def servo_joint(self, handle, robot_id, joints, move_mode, step_num):
            return None

    thread = jha._JakaControlThread(
        rc,
        (7, 7),
        4,
        {},
        lambda: seed,
        c_writer=_FakeCWriter(),
        feedback_fn=changing_feedback,
    )
    thread._seed = seed
    thread._initialize()
    thread.submit(jha._build_control_targets({"left_joints": [0.1] * 7}, (7, 7), 4))
    feedback_pair = ([1.5] * 7, [0.0] * 7)
    with pytest.raises(RuntimeError, match="tracking error"):
        thread.step_once()
    thread._shutdown()


def test_ip_is_required() -> None:
    with pytest.raises(ValueError, match="requires hardware.config.ip"):
        jha.JakaHumanoidHardwareAdapter({})


def test_sdk_loader_finds_jkrc_in_sdk_root(tmp_path: Path) -> None:
    (tmp_path / "jkrc.cpython-311-x86_64-linux-gnu.so").write_text("fake", encoding="utf-8")
    assert jha._resolve_sdk_python_dir(str(tmp_path)) == tmp_path


def test_sdk_candidates_prefer_current_platform(tmp_path: Path) -> None:
    platform_dir = jha._platform_lib_dir_name()
    if platform_dir is None:
        pytest.skip("current interpreter platform has no SDK lib mapping")
    candidates = jha._sdk_python_candidates(str(tmp_path))
    assert candidates[0] == tmp_path / "lib" / platform_dir / "python3"


def test_mock_adapter_returns_static_observation() -> None:
    config = _load_yaml(MOCK_CONFIG)
    adapter = jha.JakaHumanoidMockAdapter(config["hardware"]["config"])
    adapter.connect()
    observation = adapter.get_observation()
    assert len(observation["joint_states"]["names"]) == 20
    assert len(observation["joint_states"]["position"]) == 20
    assert len(observation["end_effector_poses"]["pose"]) == 2
    assert all(len(pose) == 7 for pose in observation["end_effector_poses"]["pose"])
    assert observation["head"].shape == (720, 1280, 3)
    assert observation["left"].shape == (480, 640, 3)
    assert observation["right"].shape == (480, 640, 3)
    assert observation["head"].dtype == np.uint8
    assert observation["camera_intrinsics"]["high"]["model"] == "already_rectified"
    states = observation["end_effector_states"]
    assert states["names"] == ["left_gripper", "right_gripper"]
    assert states["position"] == pytest.approx([42.0, 58.0])
    adapter.send_action({"left_joints": [0.0] * 7})
    adapter.disconnect()


# ---------------------------------------------------------------------------
# HL gripper: read-only feedback
# ---------------------------------------------------------------------------


class _FakeSerial:
    """Minimal Modbus-RTU slave for HL gripper reads (3) and opening writes (0x10)."""

    def __init__(self, **kwargs: Any) -> None:
        self.kwargs = kwargs
        self.writes: List[bytes] = []
        self.written_openings_mm: List[float] = []
        self.closed = False
        self.ready_value = 5
        self.opening_mm = 40.0
        self._rx = bytearray()

    def reset_input_buffer(self) -> None:
        self._rx.clear()

    def write(self, data: bytes) -> int:
        frame = bytes(data)
        self.writes.append(frame)
        function = frame[1]
        if function == 0x10:
            assert len(frame) == 13
            address, _, register, count, byte_count = struct.unpack(">BBHHB", frame[:7])
            assert (address, register, count, byte_count) == (
                1,
                jha._HL_GRIPPER_TARGET_REGISTER,
                2,
                4,
            )
            assert frame[11:] == struct.pack("<H", jha._modbus_crc16(frame[:11]))
            (mm,) = struct.unpack(">f", frame[7:11])
            self.written_openings_mm.append(mm)
            body = frame[:6]
        elif function == 3:
            assert len(frame) == 8
            register = struct.unpack(">H", frame[2:4])[0]
            if register == jha._HL_GRIPPER_READY_REGISTER:
                payload = struct.pack(">H", self.ready_value)
            elif register == jha._HL_GRIPPER_OPENING_REGISTER:
                payload = struct.pack(">f", self.opening_mm)
            else:
                raise AssertionError(f"unexpected register read: 0x{register:04x}")
            body = bytes([1, 3, len(payload)]) + payload
        else:
            raise AssertionError(f"unexpected function: {function}")
        self._rx.extend(body + struct.pack("<H", jha._modbus_crc16(body)))
        return len(frame)

    def flush(self) -> None:
        return None

    def read(self, size: int) -> bytes:
        if not self._rx:
            return b""
        out = bytes(self._rx[:size])
        del self._rx[:size]
        return out

    def close(self) -> None:
        self.closed = True


def test_modbus_crc16_matches_reference_frame() -> None:
    assert jha._modbus_crc16(bytes.fromhex("010300000001")) == 0x0A84


def test_gripper_settings_are_opt_in_and_require_port_when_enabled() -> None:
    assert jha._parse_gripper_settings({}) == {}
    assert jha._parse_gripper_settings({"grippers": {"left": {"enabled": False, "port": ""}}}) == {}
    specs = jha._parse_gripper_settings({"grippers": {"left": {"enabled": True, "port": "COM7"}}})
    assert specs == {"left": jha._GripperSpec(name="left", port="COM7")}
    with pytest.raises(ValueError, match="port is required"):
        jha._parse_gripper_settings({"grippers": {"left": {"enabled": True}}})
    with pytest.raises(ValueError, match="enabled must be a boolean"):
        jha._parse_gripper_settings({"grippers": {"left": {"enabled": "yes"}}})


def test_hl_gripper_reads_ready_and_opening_with_read_only_modbus() -> None:
    factory_calls: List[dict] = []
    serials: List[_FakeSerial] = []

    def factory(**kwargs: Any) -> _FakeSerial:
        serial = _FakeSerial(**kwargs)
        factory_calls.append(kwargs)
        serials.append(serial)
        return serial

    gripper = jha._HLGripper(
        jha._GripperSpec("left", "COM7"),
        serial_factory=factory,
        poll_interval_s=0.005,
        stale_after_s=0.5,
    )
    try:
        gripper.start()
        assert gripper.latest() == pytest.approx(40.0)
        assert factory_calls[0]["port"] == "COM7"
        assert factory_calls[0]["baudrate"] == 115200
        assert factory_calls[0]["exclusive"] is True
    finally:
        gripper.stop()

    serial = serials[0]
    assert serial.closed
    assert serial.writes
    assert {frame[1] for frame in serial.writes} == {3}
    assert all(
        struct.unpack(">H", frame[2:4])[0]
        in {
            jha._HL_GRIPPER_READY_REGISTER,
            jha._HL_GRIPPER_OPENING_REGISTER,
        }
        for frame in serial.writes
    )


def test_gripper_action_value_uses_mm_range_and_clips() -> None:
    assert jha._gripper_action_value(25.0, "left_gripper") == pytest.approx(25.0)
    assert jha._gripper_action_value(-5.0, "left_gripper") == pytest.approx(0.0)
    assert jha._gripper_action_value(120.0, "left_gripper") == pytest.approx(80.0)


def test_hl_gripper_writes_opening_with_verified_modbus_response() -> None:
    serials: List[_FakeSerial] = []

    def factory(**kwargs: Any) -> _FakeSerial:
        serial = _FakeSerial(**kwargs)
        serials.append(serial)
        return serial

    gripper = jha._HLGripper(
        jha._GripperSpec("left", "COM7"),
        serial_factory=factory,
        poll_interval_s=0.005,
    )
    try:
        gripper.start()
        gripper.write_opening(20.0)
        gripper.write_opening(-5.0)
        gripper.write_opening(120.0)
    finally:
        gripper.stop()
    serial = serials[0]
    writes = [frame for frame in serial.writes if frame[1] == 0x10]
    assert len(writes) == 3
    assert serial.written_openings_mm == pytest.approx([20.0, 0.0, 80.0])


def test_hl_gripper_startup_fails_when_not_ready() -> None:
    serials: List[_FakeSerial] = []

    def factory(**kwargs: Any) -> _FakeSerial:
        serial = _FakeSerial(**kwargs)
        serial.ready_value = 4
        serials.append(serial)
        return serial

    gripper = jha._HLGripper(
        jha._GripperSpec("right", "COM8"),
        serial_factory=factory,
        startup_timeout_s=0.02,
    )
    with pytest.raises(RuntimeError, match="not ready"):
        gripper.start()
    assert serials[0].closed
    assert gripper._thread is None


def test_hl_gripper_startup_rejects_out_of_range_opening() -> None:
    serials: List[_FakeSerial] = []

    def factory(**kwargs: Any) -> _FakeSerial:
        serial = _FakeSerial(**kwargs)
        serial.opening_mm = 81.0
        serials.append(serial)
        return serial

    gripper = jha._HLGripper(
        jha._GripperSpec("left", "COM7"),
        serial_factory=factory,
    )
    with pytest.raises(RuntimeError, match="invalid opening"):
        gripper.start()
    assert serials[0].closed


def test_real_adapter_starts_enabled_grippers_and_publishes_states(
    _fake_sdk, monkeypatch: pytest.MonkeyPatch
) -> None:
    class _FakeGripper:
        instances: List["_FakeGripper"] = []

        def __init__(self, spec: Any) -> None:
            self.spec = spec
            self.started = False
            self.stopped = False
            self.value: float | None = 42.0
            _FakeGripper.instances.append(self)

        def start(self) -> None:
            self.started = True

        def stop(self) -> None:
            self.stopped = True

        def latest(self) -> float | None:
            if not self.started or self.stopped:
                return None
            return self.value

    monkeypatch.setattr(jha, "_HLGripper", _FakeGripper)
    adapter = jha.JakaHumanoidHardwareAdapter(
        {
            "ip": "10.0.0.2",
            "grippers": {
                "left": {"enabled": True, "port": "COM7"},
                "right": {"enabled": False, "port": ""},
            },
        }
    )
    adapter.connect()
    observation = adapter.get_observation()
    states = observation["end_effector_states"]
    assert states["names"] == ["left_gripper"]
    assert states["position"] == pytest.approx([42.0])
    gripper = _FakeGripper.instances[0]
    assert gripper.spec == jha._GripperSpec("left", "COM7")
    assert gripper.started
    rc = _FakeRC.instances[-1]
    assert rc.calls.count("login") == 1
    assert not any(call in FORBIDDEN_CONTROL_CALLS for call in rc.calls)

    adapter.disconnect()
    assert gripper.stopped


# ---------------------------------------------------------------------------
# camera capture / rectification (fake cv2)
# ---------------------------------------------------------------------------


_LEFT_CAMERA_CONFIG: Dict[str, Any] = {
    "source": 2,
    "width": 640,
    "height": 480,
    "fps": 30,
    "calibration": {
        "K": [[393.591583, 0.0, 324.896057], [0.0, 393.027588, 234.528015], [0.0, 0.0, 1.0]],
        "model": "inverse_brown_conrady",
        "distortion": [-0.05270296, 0.05535881, 0.00017910, 0.00119864, -0.01840831],
    },
}


class _FakeCapture:
    def __init__(self, cv2: "_FakeCv2", source: Any, opened: bool) -> None:
        self._cv2 = cv2
        self.source = source
        self.opened = opened
        self.released = False
        self.width = 640
        self.height = 480
        self.sets: List[tuple] = []
        self.reads = 0

    def isOpened(self) -> bool:
        return self.opened

    def set(self, prop: int, value: float) -> bool:
        self.sets.append((prop, value))
        if prop == self._cv2.CAP_PROP_FRAME_WIDTH:
            self.width = int(value)
        elif prop == self._cv2.CAP_PROP_FRAME_HEIGHT:
            self.height = int(value)
        return True

    def read(self) -> tuple:
        self.reads += 1
        if not self.opened or self.released:
            return False, None
        frame = np.empty((self.height, self.width, 3), dtype=np.uint8)
        frame[:] = (10, 20, 30)
        return True, frame

    def release(self) -> None:
        self.released = True
        self.opened = False


class _FakeCv2:
    CAP_PROP_FRAME_WIDTH = 3
    CAP_PROP_FRAME_HEIGHT = 4
    CAP_PROP_FPS = 5
    CV_16SC2 = 11
    INTER_LINEAR = 1

    def __init__(self, fail_after: int | None = None) -> None:
        self.fail_after = fail_after
        self.instances: List[_FakeCapture] = []
        self.map_calls: List[tuple] = []
        self.remap_calls: List[tuple] = []
        self.resize_calls: List[tuple] = []

    def VideoCapture(self, source: Any) -> _FakeCapture:
        opened = self.fail_after is None or len(self.instances) < self.fail_after
        capture = _FakeCapture(self, source, opened)
        self.instances.append(capture)
        return capture

    def initUndistortRectifyMap(self, k, d, r, p, size, typ):
        self.map_calls.append((np.array(k), np.array(d), tuple(size), typ))
        return ("map1", "map2")

    def remap(self, frame, map1, map2, interp):
        self.remap_calls.append((map1, map2, interp, frame.shape))
        out = frame.copy()
        out[0, 0] = (1, 2, 3)
        return out

    def resize(self, frame, size):
        self.resize_calls.append(tuple(size))
        return frame


def test_connect_starts_cameras_and_publishes_rectified_frame(
    _fake_sdk, monkeypatch: pytest.MonkeyPatch
) -> None:
    fake_cv2 = _FakeCv2()
    monkeypatch.setattr(jha, "_load_cv2", lambda: fake_cv2)
    adapter = jha.JakaHumanoidHardwareAdapter(
        {
            "ip": "10.0.0.2",
            "camera_enabled": True,
            "cameras": {"left": _LEFT_CAMERA_CONFIG},
        }
    )
    adapter.connect()
    try:
        observation = adapter.get_observation()
        assert observation["left"].shape == (480, 640, 3)
        # remap() wrote (1, 2, 3), proving the rectified frame is published.
        assert observation["left"][0, 0].tolist() == [1, 2, 3]
        assert len(fake_cv2.instances) == 1
        capture = fake_cv2.instances[0]
        assert capture.source == 2
        assert (fake_cv2.CAP_PROP_FRAME_WIDTH, 640.0) in capture.sets
        assert (fake_cv2.CAP_PROP_FRAME_HEIGHT, 480.0) in capture.sets
        assert (fake_cv2.CAP_PROP_FPS, 30.0) in capture.sets
        assert fake_cv2.resize_calls == []
        assert len(fake_cv2.map_calls) == 1
        k, d, size, typ = fake_cv2.map_calls[0]
        assert k == pytest.approx(np.asarray(_LEFT_CAMERA_CONFIG["calibration"]["K"]))
        assert d == pytest.approx(np.asarray(_LEFT_CAMERA_CONFIG["calibration"]["distortion"]))
        assert size == (640, 480)
        assert typ == fake_cv2.CV_16SC2
        assert fake_cv2.remap_calls
        assert _FakeRC.instances[-1].calls[0] == "login"
        assert not any(call in FORBIDDEN_CONTROL_CALLS for call in _FakeRC.instances[-1].calls)
    finally:
        adapter.disconnect()
    capture = fake_cv2.instances[0]
    assert capture.released
    assert adapter._cameras == {}
    assert _FakeRC.instances[-1].calls[-1] == "logout"


def test_camera_open_failure_cleans_up_cameras_and_logs_out(
    _fake_sdk, monkeypatch: pytest.MonkeyPatch
) -> None:
    fake_cv2 = _FakeCv2(fail_after=1)
    monkeypatch.setattr(jha, "_load_cv2", lambda: fake_cv2)
    adapter = jha.JakaHumanoidHardwareAdapter(
        {
            "ip": "10.0.0.2",
            "camera_enabled": True,
            "cameras": {
                "head": dict(_LEFT_CAMERA_CONFIG, source=0),
                "left": dict(_LEFT_CAMERA_CONFIG, source=1),
            },
        }
    )
    with pytest.raises(RuntimeError, match="failed to open camera 'left'"):
        adapter.connect()
    assert not adapter._connected
    assert adapter._robot is None
    assert adapter._cameras == {}
    assert _FakeRC.instances[-1].calls == ["login", "logout"]
    assert len(fake_cv2.instances) == 2
    assert all(capture.released for capture in fake_cv2.instances)


def test_capture_retries_after_camera_read_failure(
    _fake_sdk, monkeypatch: pytest.MonkeyPatch
) -> None:
    class _RetryCv2(_FakeCv2):
        def VideoCapture(self, source: Any) -> _FakeCapture:
            capture = super().VideoCapture(source)
            original_read = capture.read
            state = {"failed_once": False}

            def read() -> tuple:
                if not state["failed_once"]:
                    state["failed_once"] = True
                    return False, None
                return original_read()

            capture.read = read  # type: ignore[method-assign]
            return capture

    fake_cv2 = _RetryCv2()
    monkeypatch.setattr(jha, "_load_cv2", lambda: fake_cv2)
    adapter = jha.JakaHumanoidHardwareAdapter(
        {
            "ip": "10.0.0.2",
            "camera_enabled": True,
            "cameras": {"left": _LEFT_CAMERA_CONFIG},
        }
    )
    adapter.connect()
    try:
        assert adapter.get_observation()["left"].shape == (480, 640, 3)
        assert fake_cv2.instances[0].reads >= 2
    finally:
        adapter.disconnect()


def test_cameras_disabled_by_default(_fake_sdk, monkeypatch: pytest.MonkeyPatch) -> None:
    fake_cv2 = _FakeCv2()
    monkeypatch.setattr(jha, "_load_cv2", lambda: fake_cv2)
    adapter = jha.JakaHumanoidHardwareAdapter(
        {"ip": "10.0.0.2", "cameras": {"left": _LEFT_CAMERA_CONFIG}}
    )
    assert adapter._camera_enabled is False
    assert adapter._camera_specs == {}
    adapter.connect()
    try:
        observation = adapter.get_observation()
        assert "left" not in observation
        assert "camera_intrinsics" not in observation
        assert fake_cv2.instances == []
        assert _FakeRC.instances[-1].calls[0] == "login"
    finally:
        adapter.disconnect()
    assert _FakeRC.instances[-1].calls[-1] == "logout"


# ---------------------------------------------------------------------------
# shipped YAML configs and translator
# ---------------------------------------------------------------------------


def _load_yaml(path: Path) -> Dict[str, Any]:
    assert path.exists(), f"missing shipped config: {path}"
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def test_shipped_configs_validate_and_contain_no_state_or_alarm_channels(
    _hardware_types_known,
) -> None:
    from cloudrobo_r2c.common.robot_config_schema import RobotConfig

    for path in (REAL_CONFIG, MOCK_CONFIG):
        config = _load_yaml(path)
        RobotConfig.model_validate(config)
        assert "topics" not in config["hardware"]
        assert "camera_streaming" not in config
        assert "teleop_to_device" not in config
        # 下行映射只覆盖关节/末端位姿/夹爪；不包含状态、告警通道。
        targets = {rule.get("target") for rule in config["r2c_to_device"]["mappings"]}
        assert targets == {
            "left_joints",
            "left_joints_6",
            "right_joints",
            "right_joints_6",
            "body_joints",
            "head_joints",
            "left_eef",
            "right_eef",
            "left_gripper",
            "right_gripper",
        }
        assert all(rule.get("required") is False for rule in config["r2c_to_device"]["mappings"])

    real = _load_yaml(REAL_CONFIG)
    assert real["hardware"]["config"]["grippers"]["left"]["enabled"] is False
    assert real["hardware"]["config"]["grippers"]["right"]["enabled"] is False
    mock = _load_yaml(MOCK_CONFIG)
    assert mock["hardware"]["config"]["grippers"]["left"]["enabled"] is True
    assert mock["hardware"]["config"]["grippers"]["right"]["enabled"] is True


def test_mock_config_translates_observation_to_r2c(_hardware_types_known) -> None:
    from cloudrobo_r2c.common.models import Observations
    from cloudrobo_r2c.translators.device_translator import ConfigurableDeviceTranslator

    config = _load_yaml(MOCK_CONFIG)
    translator = ConfigurableDeviceTranslator.from_config(config)
    adapter = jha.JakaHumanoidMockAdapter({"grippers": config["hardware"]["config"]["grippers"]})
    adapter.connect()

    observation = translator.device_to_r2c(adapter.get_observation())
    assert isinstance(observation, Observations)
    assert list(observation.joint_states.names) == list(jha.JAKA_HUMANOID_JOINT_NAMES)
    assert len(observation.joint_states.position) == 20
    assert list(observation.end_effector_poses.names) == ["left_ee", "right_ee"]
    assert len(observation.end_effector_poses.pose) == 2
    assert all(len(pose) == 7 for pose in observation.end_effector_poses.pose)
    assert list(observation.end_effector_states.names) == [
        "left_gripper",
        "right_gripper",
    ]
    assert list(observation.end_effector_states.position) == pytest.approx([42.0, 58.0])

    joint_position = [float(i) / 100.0 for i in range(20)]
    left_pose = [0.1, 0.2, 0.3, 0.0, 0.0, 0.0, 1.0]
    right_pose = [0.4, 0.5, 0.6, 0.0, 0.0, 0.0, 1.0]
    downstream = translator.r2c_to_device(
        {
            "joint_states": {
                "names": list(jha.JAKA_HUMANOID_JOINT_NAMES),
                "position": joint_position,
            },
            "end_effector_poses": {
                "left_ee": {"pose": left_pose},
                "right_ee": {"pose": right_pose},
            },
            "end_effector_states": {
                "names": ["left_gripper", "right_gripper"],
                "position": [25.0, 75.0],
            },
            "extensions": {},
        }
    )
    assert downstream == {
        "left_joints": pytest.approx(joint_position[:7]),
        "left_joints_6": pytest.approx(joint_position[:6]),
        "right_joints": pytest.approx(joint_position[7:14]),
        "right_joints_6": pytest.approx(joint_position[7:13]),
        "body_joints": pytest.approx(joint_position[14:18]),
        "head_joints": pytest.approx(joint_position[18:20]),
        "left_eef": pytest.approx(left_pose),
        "right_eef": pytest.approx(right_pose),
        "left_gripper": pytest.approx(25.0),
        "right_gripper": pytest.approx(75.0),
    }


def test_cloud_adapter_interpolates_joint_chunk_ending_at_target():
    start = [0.0] * len(jca.JOINT_NAMES)
    target = [0.3] * len(jca.JOINT_NAMES)
    target[-1] = -0.6

    steps = jca._interpolate_joint_chunk(start, target, 30)

    assert len(steps) == 30
    assert all(len(point) == 14 for point in steps)
    assert steps[-1] == target
    assert steps[0] == pytest.approx([0.01] * 13 + [-0.02])
    assert jca._max_abs_diff(steps[-2], target) == pytest.approx(0.6 / 30)


def test_cloud_adapter_joint_chunk_validates_length():
    with pytest.raises(ValueError, match="14 values"):
        jca._interpolate_joint_chunk([0.0] * 17, [0.0] * 18, 30)
    with pytest.raises(ValueError, match="positive"):
        jca._interpolate_joint_chunk([0.0] * 18, [0.0] * 18, 0)


def test_cloud_adapter_builds_joint_action_chunk_metadata():
    steps = [[float(i)] * 18 for i in range(30)]
    action = jca._build_joint_action(steps)

    assert action.chunk_size == 30
    assert list(action.joint_states.names) == list(jca.JOINT_NAMES)
    assert len(action.joint_states.position) == 30
    assert list(action.joint_states.position[-1]) == pytest.approx([29.0] * 18)


def test_cloud_adapter_publishes_next_chunk_on_reached_observation(monkeypatch, tmp_path):
    """The observation confirming a target is reached must not be followed
    by a wait for a second observation: R2C stops publishing while awaiting
    the next action, which otherwise stalls at every chunk boundary."""
    import json
    from types import SimpleNamespace

    import cloudrobo_r2c

    names = list(jca.JOINT_NAMES)
    poses = ([0.0] * 14, [0.3] * 14)
    pose_files = []
    for index, positions in enumerate(poses):
        path = tmp_path / f"pose{index}.json"
        path.write_text(
            json.dumps(
                {
                    "joint_states": {
                        "names": names,
                        "position": positions,
                    }
                }
            ),
            encoding="utf-8",
        )
        pose_files.append(str(path))

    class _FakeClient:
        def __init__(self):
            self.actions = []
            self.closed = False
            self._callback = None

        def subscribe_observations(self, callback, target_device_id, decode_images):
            self._callback = callback
            self._callback(
                SimpleNamespace(joint_states=SimpleNamespace(names=names, position=list(poses[0])))
            )

        def publish_actions(self, action):
            self.actions.append(action)
            pose = list(action.joint_states.position[-1])
            assert self._callback is not None
            self._callback(
                SimpleNamespace(joint_states=SimpleNamespace(names=names, position=pose))
            )

        def close(self):
            self.closed = True

    fake = _FakeClient()
    monkeypatch.setattr(cloudrobo_r2c.R2CClient, "connect", lambda config: fake)
    args = SimpleNamespace(
        project_id="r2c",
        device_id="local",
        client_id="test",
        endpoint=None,
        pose_files=pose_files,
        r2c_publish_hz=15.0,
        chunk_size=2,
        max_joint_speed=100.0,
        tolerance=0.01,
        reach_timeout=0.2,
        max_cycles=1,
    )

    assert jca.run(args) == 0
    assert len(fake.actions) == 2
    assert fake.closed


def test_body_control_defaults_to_disabled_and_can_be_enabled():
    assert jha._parse_body_control_enabled({}) is False
    assert jha._parse_body_control_enabled({"body_control_enabled": True}) is True
    assert jha._parse_body_control_enabled({"body_control_enabled": "false"}) is False
    with pytest.raises(ValueError, match="body_control_enabled"):
        jha._parse_body_control_enabled({"body_control_enabled": "maybe"})


def test_control_thread_does_not_enable_ext_when_body_control_disabled(_fake_sdk) -> None:
    rc = _FakeRC("10.0.0.2")
    rc.login()
    seed = jha._ControlSeed(
        left_joints=[0.0] * 7,
        right_joints=[0.0] * 7,
        left_eef=[0.0] * 6,
        right_eef=[0.0] * 6,
        ext=[0.0] * 6,
    )

    class _FakeCWriter:
        def servo_joint(self, handle, robot_id, joints, move_mode, step_num):
            return None

    thread = jha._JakaControlThread(
        rc,
        (7, 7),
        6,
        {},
        lambda: seed,
        c_writer=_FakeCWriter(),
        body_control_enabled=False,
    )
    thread._seed = seed
    thread._initialize()
    thread.submit(
        jha._build_control_targets(
            {"body_joints": [0.1, 0.2, 0.0, 0.0], "head_joints": [0.0, 0.0]},
            (7, 7),
            6,
        )
    )
    thread.step_once()

    assert "servo_move_ext" not in rc.calls
    assert not any(call[0] == "edg_ext_servo_j" for call in rc.control_calls)
    assert thread._ext_active is False
