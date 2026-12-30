"""Keyframe pacing of the JAKA Kargo adapter (bridge command path, no ROS needed).

The adapter publishes one keyframe per cloud step; the robohub Driver interpolates
and extrapolates between keyframes.  These tests cover the two guards that keep that
extrapolation well behaved: a hold frame after ``hold_after_s`` without actions, and
coalescing of keyframes that arrive closer together than half a cloud step.
"""

from __future__ import annotations

import sys
import threading
import time
from pathlib import Path
from typing import Any, Dict, List, Tuple

import pytest
import yaml

EXAMPLE_ROOT = Path(__file__).resolve().parents[1] / "examples" / "jaka_kargo"
ROBOT_ROOT = EXAMPLE_ROOT / "robot"
if str(ROBOT_ROOT) not in sys.path:
    sys.path.insert(0, str(ROBOT_ROOT))

import jaka_kargo_adapter as adapter_module  # noqa: E402
from jaka_kargo_adapter import (  # noqa: E402
    ACTION_DIM,
    ARM_JOINT_COUNT,
    DEFAULT_ACTION_RATE_HZ,
    DEFAULT_HOLD_AFTER_S,
    JakaKargoHardwareAdapter,
    _parse_config,
)


class _FakeStamp:
    __slots__ = ("sec", "nanosec")

    def __init__(self) -> None:
        self.sec = 0
        self.nanosec = 0


class _FakeHeader:
    __slots__ = ("stamp",)

    def __init__(self) -> None:
        self.stamp = _FakeStamp()


class _FakeJointState:
    __slots__ = ("header", "name", "position")

    def __init__(self) -> None:
        self.header = _FakeHeader()
        self.name: List[str] = []
        self.position: List[float] = []

    @property
    def stamp_ns(self) -> int:
        return self.header.stamp.sec * 1_000_000_000 + self.header.stamp.nanosec


class _FakeNode:
    """ROS clock driven by the same fake monotonic clock as the adapter pacing state."""

    def __init__(self) -> None:
        self.now_ns = 1_700_000_000_000_000_000

    def get_clock(self) -> "_FakeClock":
        return _FakeClock(self)


class _FakeClock:
    def __init__(self, node: _FakeNode) -> None:
        self._node = node

    def now(self) -> Any:
        node = self._node

        class _Now:
            @property
            def nanoseconds(self) -> int:
                return node.now_ns

        return _Now()


class _FakePublisher:
    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.messages: List[_FakeJointState] = []

    def publish(self, message: _FakeJointState) -> None:
        with self.lock:
            self.messages.append(message)

    def snapshot(self) -> List[_FakeJointState]:
        with self.lock:
            return list(self.messages)


class _FakeMonotonic:
    """Deterministic stand-in for the adapter's ``time.monotonic``."""

    def __init__(self, start: float = 1000.0) -> None:
        self.now = start
        self.origin = start
        self.node = _FakeNode()

    def __call__(self) -> float:
        return self.now

    def advance(self, seconds: float) -> None:
        self.now += seconds
        self.node.now_ns = 1_700_000_000_000_000_000 + int((self.now - self.origin) * 1e9)


def _fake_ros(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(adapter_module, "_load_ros2", lambda: {"JointState": _FakeJointState})


def _manual_adapter(monkeypatch: pytest.MonkeyPatch, **config: Any) -> Tuple[JakaKargoHardwareAdapter, _FakePublisher, _FakeMonotonic]:
    """Connected adapter whose pacing ticks are driven explicitly by the test."""
    _fake_ros(monkeypatch)
    adapter = JakaKargoHardwareAdapter({"dry_run": False, **config})
    publisher = _FakePublisher()
    clock = _FakeMonotonic()
    adapter._connected = True
    adapter._node = clock.node
    adapter._policy_publisher = publisher
    adapter._clock = clock
    return adapter, publisher, clock


def _command(left_first: float, right_first: float) -> Dict[str, Any]:
    return {
        "left_joints": [left_first + 0.1 * index for index in range(ARM_JOINT_COUNT)],
        "right_joints": [right_first - 0.1 * index for index in range(ARM_JOINT_COUNT)],
    }


def _first_joint(message: _FakeJointState) -> float:
    return message.position[0]


def _step(clock: _FakeMonotonic, adapter: JakaKargoHardwareAdapter, left_first: float) -> None:
    """One regular 15 Hz cloud step: advance the clock by a step and deliver an action."""
    clock.advance(adapter._config.action_step_s)
    adapter.send_action(_command(left_first, 0.0))


# -- config -------------------------------------------------------------------------


def test_default_config_publishes_one_keyframe_per_15hz_step_with_a_75ms_hold() -> None:
    config = _parse_config({})
    assert config.action_rate_hz == DEFAULT_ACTION_RATE_HZ
    assert config.hold_after_s == DEFAULT_HOLD_AFTER_S == 0.075
    assert config.hold_after_s > config.action_step_s > config.min_frame_interval_s
    assert not hasattr(config, "interpolation_hz")


@pytest.mark.parametrize("bad", ["0", "-0.1", "2", "abc", "0.05"])
def test_hold_after_must_be_within_limits_and_above_one_step(bad: Any) -> None:
    with pytest.raises(ValueError, match="hold_after_s"):
        _parse_config({"hold_after_s": bad})


def test_shipped_robot_config_is_accepted_by_the_adapter() -> None:
    shipped = yaml.safe_load((EXAMPLE_ROOT / "config" / "robot_config.yaml").read_text(encoding="utf-8"))
    config = _parse_config(shipped["hardware"]["custom_config"])
    assert config.action_rate_hz == shipped["runtime"]["publish_hz"]
    assert config.hold_after_s > config.action_step_s


# -- one keyframe per cloud step -----------------------------------------------------


def test_each_cloud_step_publishes_one_keyframe_stamped_with_the_clock(monkeypatch: pytest.MonkeyPatch) -> None:
    adapter, publisher, clock = _manual_adapter(monkeypatch)
    for index in range(5):
        _step(clock, adapter, left_first=0.01 * index)
    messages = publisher.snapshot()
    assert len(messages) == 5
    assert [message.name for message in messages] == [list(adapter_module.ACTION_NAMES)] * 5
    assert [_first_joint(message) for message in messages] == [0.0, 0.01, 0.02, 0.03, 0.04]
    stamps = [message.stamp_ns for message in messages]
    assert stamps == sorted(set(stamps))
    assert abs((stamps[-1] - stamps[0]) - 4 * 66_666_666) <= 4  # 15 Hz steps, nanosecond rounding
    assert len(messages[0].position) == ACTION_DIM


def test_nothing_is_published_before_the_first_action_or_between_steps(monkeypatch: pytest.MonkeyPatch) -> None:
    adapter, publisher, clock = _manual_adapter(monkeypatch)
    clock.advance(1.0)
    assert adapter._flush() is None
    adapter.send_action(_command(0.0, 0.0))
    assert len(publisher.snapshot()) == 1
    clock.advance(adapter._config.action_step_s * 0.5)
    assert adapter._flush() is None  # idle for less than hold_after_s: no hold frame yet
    assert len(publisher.snapshot()) == 1


# -- hold frame ----------------------------------------------------------------------


def test_idle_longer_than_hold_after_publishes_one_hold_frame_with_the_last_target(monkeypatch: pytest.MonkeyPatch) -> None:
    adapter, publisher, clock = _manual_adapter(monkeypatch)
    _step(clock, adapter, 0.0)
    _step(clock, adapter, 0.01)
    assert len(publisher.snapshot()) == 2
    clock.advance(adapter._config.hold_after_s)
    assert adapter._flush() == ((adapter._commanded), True)
    messages = publisher.snapshot()
    assert len(messages) == 3
    assert _first_joint(messages[2]) == _first_joint(messages[1]) == 0.01
    # Exactly one hold frame: repeating it would be traffic without information.
    clock.advance(1.0)
    assert adapter._flush() is None
    assert len(publisher.snapshot()) == 3


def test_another_action_after_the_hold_frame_is_published_and_rearms_the_hold(monkeypatch: pytest.MonkeyPatch) -> None:
    adapter, publisher, clock = _manual_adapter(monkeypatch)
    _step(clock, adapter, 0.0)
    clock.advance(adapter._config.hold_after_s)
    assert adapter._flush() is not None  # hold frame
    _step(clock, adapter, 0.02)  # arrives 2 steps later: published immediately
    messages = publisher.snapshot()
    assert [_first_joint(message) for message in messages] == [0.0, 0.0, 0.02]
    clock.advance(adapter._config.hold_after_s)
    assert adapter._flush() is not None  # hold frame re-armed for the new target
    assert _first_joint(publisher.snapshot()[-1]) == 0.02


# -- minimum keyframe spacing --------------------------------------------------------


def test_actions_closer_than_half_a_step_are_coalesced_and_published_once_due(monkeypatch: pytest.MonkeyPatch) -> None:
    adapter, publisher, clock = _manual_adapter(monkeypatch)
    half_step = adapter._config.action_step_s * 0.5
    adapter.send_action(_command(0.0, 0.0))
    assert len(publisher.snapshot()) == 1
    clock.advance(0.010)
    adapter.send_action(_command(0.01, 0.0))
    adapter.send_action(_command(0.02, 0.0))
    assert len(publisher.snapshot()) == 1  # both too close to the previous keyframe
    clock.advance(half_step - 0.010 + 0.001)  # due now
    frame = adapter._flush()
    assert frame is not None and frame[1] is False
    assert frame[0][0] == pytest.approx(0.02)  # only the newest action is kept
    messages = publisher.snapshot()
    assert len(messages) == 2 and _first_joint(messages[1]) == pytest.approx(0.02)
    assert messages[1].stamp_ns > messages[0].stamp_ns
    assert adapter._flush() is None


def test_regular_15hz_steps_are_never_delayed_by_the_minimum_spacing(monkeypatch: pytest.MonkeyPatch) -> None:
    adapter, publisher, clock = _manual_adapter(monkeypatch)
    for index in range(4):
        _step(clock, adapter, left_first=0.01 * index)
        assert len(publisher.snapshot()) == index + 1


# -- pacing thread -------------------------------------------------------------------


def test_pacing_thread_publishes_coalesced_and_hold_frames(monkeypatch: pytest.MonkeyPatch) -> None:
    _fake_ros(monkeypatch)
    adapter = JakaKargoHardwareAdapter({"dry_run": False})
    publisher = _FakePublisher()
    adapter._connected = True
    adapter._node = _FakeNode()
    adapter._policy_publisher = publisher
    adapter._start_pacing()
    try:
        adapter.send_action(_command(0.0, 0.0))
        adapter.send_action(_command(0.01, 0.0))  # too close: left pending for the thread
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline and len(publisher.snapshot()) < 3:
            time.sleep(0.01)
        messages = publisher.snapshot()
        assert [_first_joint(message) for message in messages] == [0.0, 0.01, 0.01]
    finally:
        adapter._teardown()
    thread = adapter._publish_thread
    assert thread is None
    count = len(publisher.snapshot())
    time.sleep(0.05)
    assert len(publisher.snapshot()) == count  # stopped: nothing else is published


def test_dry_run_adapter_never_starts_the_pacing_thread(monkeypatch: pytest.MonkeyPatch) -> None:
    _fake_ros(monkeypatch)
    adapter = JakaKargoHardwareAdapter({"dry_run": True})
    adapter._connected = True
    adapter._node = _FakeNode()
    adapter._policy_publisher = _FakePublisher()
    adapter.send_action(_command(0.0, 0.0))
    assert adapter._publish_thread is None
    assert adapter._policy_publisher.snapshot() == []
