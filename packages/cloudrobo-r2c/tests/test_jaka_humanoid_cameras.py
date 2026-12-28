"""Tests for JAKA humanoid camera observations and rectified metadata."""

from __future__ import annotations

import copy
import sys
from pathlib import Path
from typing import Any, Dict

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

EXPECTED_CAMERAS: Dict[str, Dict[str, Any]] = {
    "head": {
        "serial": "CPAMC5200V2",
        "extension_name": "cam_high",
        "width": 1280,
        "height": 720,
        "fps": 30,
        "K": [
            [607.947632, 0.0, 642.557617],
            [0.0, 607.988831, 368.331146],
            [0.0, 0.0, 1.0],
        ],
        "model": "rational_polynomial",
        "distortion": [
            -0.97617090,
            0.41426277,
            -0.00063420,
            -0.00011006,
            -0.04049711,
            -0.96010882,
            0.39113057,
            -0.03142101,
        ],
    },
    "left": {
        "serial": "260322274263",
        "extension_name": "cam_left_wrist",
        "width": 640,
        "height": 480,
        "fps": 30,
        "K": [
            [393.591583, 0.0, 324.896057],
            [0.0, 393.027588, 234.528015],
            [0.0, 0.0, 1.0],
        ],
        "model": "inverse_brown_conrady",
        "distortion": [-0.05270296, 0.05535881, 0.00017910, 0.00119864, -0.01840831],
    },
    "right": {
        "serial": "260322275926",
        "extension_name": "cam_right_wrist",
        "width": 640,
        "height": 480,
        "fps": 30,
        "K": [
            [393.057495, 0.0, 319.840363],
            [0.0, 392.535309, 231.808304],
            [0.0, 0.0, 1.0],
        ],
        "model": "inverse_brown_conrady",
        "distortion": [-0.05574048, 0.06249798, 0.00004841, 0.00047608, -0.02152999],
    },
}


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


def _load_yaml(path: Path) -> Dict[str, Any]:
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def _real_camera_config(name: str) -> Dict[str, Any]:
    raw = _load_yaml(REAL_CONFIG)
    return copy.deepcopy(raw["hardware"]["config"]["cameras"][name])


def _extension_rules(config: Dict[str, Any]) -> Dict[str, Dict[str, Any]]:
    return {
        rule["target_key"]: rule
        for rule in config["device_to_r2c"]["mappings"]
        if str(rule.get("target_key", "")).startswith("extensions.intrinsics_cam_")
    }


def _image_rules(config: Dict[str, Any]) -> Dict[str, Dict[str, Any]]:
    return {
        rule["target_key"]: rule
        for rule in config["device_to_r2c"]["mappings"]
        if str(rule.get("target_key", "")).startswith("images.color.")
    }


def test_shipped_configs_validate_with_cameras(_hardware_types_known) -> None:
    from cloudrobo_r2c.common.robot_config_schema import RobotConfig

    for path in (REAL_CONFIG, MOCK_CONFIG):
        RobotConfig.model_validate(_load_yaml(path))


def test_real_config_contains_station_2_calibrations_and_rectified_metadata() -> None:
    config = _load_yaml(REAL_CONFIG)
    cameras = config["hardware"]["config"]["cameras"]
    assert set(cameras) == set(EXPECTED_CAMERAS)

    rules = _extension_rules(config)
    for name, expected in EXPECTED_CAMERAS.items():
        camera = cameras[name]
        assert camera["serial"] == expected["serial"]
        assert camera["width"] == expected["width"]
        assert camera["height"] == expected["height"]
        assert camera["fps"] == expected["fps"]
        calibration = camera["calibration"]
        assert calibration["model"] == expected["model"]
        np.testing.assert_allclose(calibration["K"], expected["K"])
        np.testing.assert_allclose(calibration["distortion"], expected["distortion"])
        assert len(calibration["distortion"]) == len(expected["distortion"])

        prefix = f"extensions.intrinsics_{expected['extension_name']}_"
        np.testing.assert_allclose(rules[f"{prefix}K"]["source_value"], expected["K"])
        assert rules[f"{prefix}K"]["extension"] == {"dtype": "FLOAT64", "shape": [3, 3]}
        assert rules[f"{prefix}hw"]["source_value"] == [expected["height"], expected["width"]]
        assert rules[f"{prefix}hw"]["extension"] == {"dtype": "INT32", "shape": [2]}
        assert rules[f"{prefix}model"]["source_value"] == "already_rectified"
        assert rules[f"{prefix}model"]["extension"]["dtype"] == "STRING"
        assert rules[f"{prefix}distortion"]["source_value"] == []
        assert rules[f"{prefix}distortion"]["extension"] == {"dtype": "FLOAT64", "shape": [0]}
        assert expected["serial"] in rules[f"{prefix}provenance"]["source_value"]

    image_rules = _image_rules(config)
    assert {key: rule["source_path"] for key, rule in image_rules.items()} == {
        "images.color.front": "head",
        "images.color.left_wrist": "left",
        "images.color.right_wrist": "right",
    }
    assert all(rule["transforms"] == "ndarray_to_jpeg" for rule in image_rules.values())


def test_mock_config_matches_real_rectified_metadata_and_images() -> None:
    real_rules = _extension_rules(_load_yaml(REAL_CONFIG))
    mock_rules = _extension_rules(_load_yaml(MOCK_CONFIG))
    real_data_rules = {
        key: rule for key, rule in real_rules.items() if not key.endswith("_provenance")
    }
    assert set(mock_rules) == set(real_data_rules)
    for key, real_rule in real_data_rules.items():
        mock_rule = mock_rules[key]
        assert mock_rule["source_value"] == real_rule["source_value"]
        assert mock_rule["extension"] == real_rule["extension"]
        assert key.endswith(("_K", "_hw", "_model", "_distortion"))
    assert _image_rules(_load_yaml(MOCK_CONFIG)) == _image_rules(_load_yaml(REAL_CONFIG))
    assert "cameras" not in _load_yaml(MOCK_CONFIG)["hardware"].get("config", {})
    assert "cameras" in _load_yaml(REAL_CONFIG)["hardware"]["config"]


def test_adapter_parses_shipped_camera_configs() -> None:
    cameras = _load_yaml(REAL_CONFIG)["hardware"]["config"]["cameras"]
    adapter = jha.JakaHumanoidHardwareAdapter({"ip": "127.0.0.1", "cameras": cameras})
    assert set(adapter._camera_specs) == set(EXPECTED_CAMERAS)
    for name, expected in EXPECTED_CAMERAS.items():
        spec = adapter._camera_specs[name]
        assert spec.serial == expected["serial"]
        assert (spec.width, spec.height, spec.fps) == (
            expected["width"],
            expected["height"],
            expected["fps"],
        )
        np.testing.assert_allclose(spec.k, expected["K"])
        np.testing.assert_allclose(spec.distortion, expected["distortion"])
        assert spec.model == expected["model"]


@pytest.mark.parametrize(
    ("base_name", "mutate", "match"),
    [
        ("left", lambda spec: spec.update(width=0), "width"),
        ("left", lambda spec: spec.update(height=-1), "height"),
        ("left", lambda spec: spec.update(fps=0), "fps"),
        ("left", lambda spec: spec.pop("serial") and None, "source"),
        ("left", lambda spec: spec.pop("calibration") and None, "calibration must be a mapping"),
        ("left", lambda spec: spec["calibration"].pop("K") and None, "K is required"),
        ("left", lambda spec: spec["calibration"].update(K=[[1, 2], [3, 4]]) and None, "3x3"),
        ("left", lambda spec: spec["calibration"].update(model="opencv") and None, "model"),
        ("head", lambda spec: spec["calibration"].update(distortion=[0.0] * 5) and None, "8"),
        ("left", lambda spec: spec["calibration"].pop("distortion") and None, "distortion"),
        (
            "left",
            lambda spec: spec["calibration"]["distortion"].__setitem__(0, float("nan")) or None,
            "finite",
        ),
    ],
)
def test_camera_spec_validation_rejects_bad_calibration(base_name, mutate, match) -> None:
    raw = _real_camera_config(base_name)
    mutate(raw)
    with pytest.raises(ValueError, match=match):
        jha._parse_camera_spec(base_name, raw)


def test_parse_cameras_rejects_non_mapping() -> None:
    with pytest.raises(ValueError, match="cameras must be a mapping"):
        jha._parse_cameras([])


def test_mapper_supports_empty_extension_shape() -> None:
    from cloudrobo_r2c.core.config_mapper import ExtensionSpec, _wrap_extension_value

    value = _wrap_extension_value([], ExtensionSpec(dtype="FLOAT64", shape=[0]), strict=True)
    assert value == {
        "dtype": "FLOAT64",
        "shape": [0],
        "data": b"",
        "mime_type": "",
    }


def test_resolve_camera_source_explicit_values() -> None:
    assert jha._resolve_camera_source(3, "ignored", "left") == 3
    assert jha._resolve_camera_source("4", "ignored", "left") == 4
    assert jha._resolve_camera_source("/dev/video9", "ignored", "left") == "/dev/video9"


def test_resolve_camera_source_uses_linux_serial(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    (tmp_path / "usb-CPAMC5200V2-video-index0").write_text("", encoding="utf-8")
    (tmp_path / "usb-CPAMC5200V2-video-index1").write_text("", encoding="utf-8")
    monkeypatch.setattr(jha.sys, "platform", "linux")
    source = jha._resolve_camera_source(None, "CPAMC5200V2", "head", by_id_dir=tmp_path)
    assert source == str((tmp_path / "usb-CPAMC5200V2-video-index0").resolve())


def test_resolve_camera_source_errors_without_serial_device(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(jha.sys, "platform", "linux")
    with pytest.raises(RuntimeError, match="no /dev/v4l/by-id entry matches serial"):
        jha._resolve_camera_source(None, "CPAMC5200V2", "head", by_id_dir=tmp_path)
    monkeypatch.setattr(jha.sys, "platform", "win32")
    with pytest.raises(RuntimeError, match="only supported on Linux"):
        jha._resolve_camera_source(None, "CPAMC5200V2", "head")


def test_real_opencv_rectifies_frames_and_resizes_mismatched_input() -> None:
    cv2 = pytest.importorskip("cv2")
    spec = jha._parse_camera_spec("left", _real_camera_config("left"))
    map1, map2 = jha._init_rectification_maps(cv2, spec)

    ramp = np.arange(spec.width, dtype=np.uint8)[None, :]
    frame = np.repeat(np.repeat(ramp, spec.height, axis=0)[:, :, None], 3, axis=2)
    rectified = jha._rectify_frame(cv2, frame, spec, map1, map2)
    assert rectified.shape == (spec.height, spec.width, 3)
    assert rectified.dtype == np.uint8
    assert int(np.count_nonzero(rectified != frame)) > 1000

    mismatched = frame[:240, :320]
    resized = jha._rectify_frame(cv2, mismatched, spec, map1, map2)
    assert resized.shape == (spec.height, spec.width, 3)


def test_mock_translator_publishes_camera_images_and_rectified_metadata(
    _hardware_types_known,
) -> None:
    from cloudrobo_r2c.translators.device_translator import ConfigurableDeviceTranslator

    config = _load_yaml(MOCK_CONFIG)
    translator = ConfigurableDeviceTranslator.from_config(config)
    adapter = jha.JakaHumanoidMockAdapter({})
    adapter.connect()
    observation = translator.device_to_r2c(adapter.get_observation())

    assert set(observation.images.color) == {"front", "left_wrist", "right_wrist"}
    assert all(data.startswith(b"\xff\xd8") for data in observation.images.color.values())
    assert observation.images.color["front"] != observation.images.color["left_wrist"]

    for expected in EXPECTED_CAMERAS.values():
        prefix = f"intrinsics_{expected['extension_name']}_"
        k_value = observation.extensions[f"{prefix}K"]
        np.testing.assert_allclose(k_value.to_ndarray(), expected["K"])
        assert observation.extensions[f"{prefix}hw"].to_ndarray().tolist() == [
            expected["height"],
            expected["width"],
        ]
        model = observation.extensions[f"{prefix}model"]
        assert model.to_string() == "already_rectified"
        distortion = observation.extensions[f"{prefix}distortion"]
        assert distortion.dtype == "FLOAT64"
        assert distortion.shape == [0]
        assert distortion.data == b""
        assert distortion.to_ndarray().shape == (0,)
