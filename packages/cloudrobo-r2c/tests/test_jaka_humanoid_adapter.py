"""Tests for the observation-only JAKA K1/Kargo humanoid adapter.

No JAKA SDK or controller is required: the real adapter is exercised against a
fixture-injected fake ``jkrc`` module, and the mock adapter against the shipped
YAML configs and the configurable translator.
"""

from __future__ import annotations

import math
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
    """Records every SDK call; only read-only observation getters are allowed."""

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
        self.closed = False
        _FakeRC.instances.append(self)

    def login(self) -> List[int]:
        self.calls.append("login")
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

    rc = _FakeRC.instances[-1]
    assert set(rc.calls) == {
        "login",
        "get_robot_joint_position",
        "get_ext_status",
        "kine_forward",
        "kine_forward",
    }
    assert not any(call in FORBIDDEN_CONTROL_CALLS for call in rc.calls)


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


def test_send_action_is_ignored(_fake_sdk, caplog: pytest.LogCaptureFixture) -> None:
    adapter = jha.JakaHumanoidHardwareAdapter({"ip": "10.0.0.2"})
    adapter.connect()
    with caplog.at_level("WARNING"):
        adapter.send_action({"left_joints": [0.0] * 7})
    assert "observation-only" in caplog.text
    assert _FakeRC.instances[-1].calls == ["login"]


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
    adapter.send_action({"left_joints": [0.0] * 7})
    adapter.disconnect()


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
        # 下行映射必须存在（schema 要求 min_length=1），但不得指向真实动作
        assert all(
            rule.get("target") == "ignored_no_actions"
            for rule in config["r2c_to_device"]["mappings"]
        )


def test_mock_config_translates_observation_to_r2c(_hardware_types_known) -> None:
    from cloudrobo_r2c.common.models import Observations
    from cloudrobo_r2c.translators.device_translator import ConfigurableDeviceTranslator

    config = _load_yaml(MOCK_CONFIG)
    translator = ConfigurableDeviceTranslator.from_config(config)
    adapter = jha.JakaHumanoidMockAdapter({})
    adapter.connect()

    observation = translator.device_to_r2c(adapter.get_observation())
    assert isinstance(observation, Observations)
    assert list(observation.joint_states.names) == list(jha.JAKA_HUMANOID_JOINT_NAMES)
    assert len(observation.joint_states.position) == 20
    assert list(observation.end_effector_poses.names) == ["left_ee", "right_ee"]
    assert len(observation.end_effector_poses.pose) == 2
    assert all(len(pose) == 7 for pose in observation.end_effector_poses.pose)

    downstream = translator.r2c_to_device(
        {
            "joint_states": {
                "names": list(jha.JAKA_HUMANOID_JOINT_NAMES),
                "position": [0.0] * 20,
            },
            "extensions": {},
        }
    )
    assert "ignored_no_actions" not in downstream or not downstream.get("ignored_no_actions")
