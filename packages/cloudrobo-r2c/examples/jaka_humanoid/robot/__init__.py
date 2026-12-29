"""jaka_humanoid_robot — JAKA K1/Kargo 人形机器人 R2C 适配器包。

包根即本目录（examples/jaka_humanoid/robot），以三方适配器模式经
entry-points 注册：

    安装：uv pip install -e examples/jaka_humanoid/robot
    entry points（r2c_sdk.adapters）：
        jaka_humanoid       → 真机（SDK V2.3.4_DUAL ``jkrc``，懒加载）
        jaka_humanoid_mock  → 软件 mock（无 SDK / 无网络，仅观测链路联调）

本适配器接入观测与下行控制；不接入告警、事件、state/current 或导航；相机由
``hardware.config.camera_enabled`` 控制是否接入（默认关闭）；慧灵夹爪反馈由
``hardware.config.grippers`` 控制（默认关闭），下行动作可写夹爪目标开度。
"""

from .jaka_humanoid_adapter import (
    ARM_JOINT_COUNTS,
    BODY_JOINT_NAMES,
    EEF_POSE_NAMES,
    EXT_AXIS_SCALES,
    EXT_JOINT_NAMES,
    HEAD_JOINT_NAMES,
    JAKA_HUMANOID_JOINT_NAMES,
    LEFT_ARM_JOINT_NAMES,
    N_ARM_JOINTS,
    N_BODY_AXES,
    N_EXT_AXES,
    N_HEAD_AXES,
    RIGHT_ARM_JOINT_NAMES,
    JakaHumanoidHardwareAdapter,
    JakaHumanoidMockAdapter,
    create_jaka_humanoid_adapter,
    create_jaka_humanoid_mock_adapter,
)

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
