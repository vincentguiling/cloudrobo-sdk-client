# 节卡（JAKA）人形机器人 R2C 接入启动指南（观测 + 下行控制）

按 `SDK V2.3.4_DUAL`（K1-SDK）接入 JAKA K1 / Kargo 人形机器人，参考
`examples/lingloong` 的三方 out-of-tree 适配器模式（entry-points 注册）。

**接入范围**：观测 + 下行控制；不接入告警、事件、`state/current` 状态上报或
导航。观测包含关节、末端位姿、可选三路相机，以及可选慧灵（HL）夹爪的开度
反馈。下行控制支持双臂关节、双臂末端位姿、4~6 个身体/头部外部轴和双夹爪；
首个动作到达后按需启动控制线程，自动执行 `power_on` / `enable_robot` /
`edg_init` / `servo_move_enable`，并以 125Hz、`step_num=1` 限速通过 EDG 伺服接口下发。
相机在观测范围内：适配器用 OpenCV 采集三路相机，并在上传前按配置的内参
`K` / 畸变参数 `D` 完成去畸变；上行元数据固定写 `model="already_rectified"`、
`distortion=[]`。相机采集默认关闭（`hardware.config.camera_enabled: false`），
避免默认占用相机设备；设为 `true` 才打开相机并上传图像/元数据。

| entry point | 说明 |
|---|---|
| `jaka_humanoid` | 真机（`hardware.type: "jaka_humanoid"`） |
| `jaka_humanoid_mock` | 软件 mock，无 SDK/无网络（`hardware.type: "jaka_humanoid_mock"`） |

## 观测内容

| 字段 | 内容 |
|---|---|
| `joint_states.names` | 双臂每侧 6 或 7 关节（按 `get_robot_joint_position()` 返回长度动态命名 `left_arm_j1..` / `right_arm_j1..`）+ 外部轴：`body_j1..j4` 及可选 `head_j1..j2`（4~6 轴） |
| `joint_states.position` | 双臂关节 `get_robot_joint_position()`（rad）；外部轴来自 `get_ext_status(-1)`：`body_j1` 为 ext0（mm→m），`body_j2..j4` 与头部轴为 deg→rad |
| `end_effector_poses.names` | `["left_ee", "right_ee"]` |
| `end_effector_poses.pose` | 7 维 `[x, y, z, qx, qy, qz, qw]`（m）；由 C API `kine_forward_with_robot(JKHD*, robot_id, JointValue*, CartesianPose*)` 的 mm/rpy 转换（6 轴控制器可回退 Python `kine_forward`）；控制器不响应 FK 时**自动省略该项**，关节观测照常上报 |
| `end_effector_states.names` | 可选的 `left_gripper` / `right_gripper`（只包含 `grippers` 中启用且读到有效值的夹爪） |
| `end_effector_states.position` | 慧灵夹爪真实开度 `0~80 mm`（0 闭合，80 全开）；反馈来自 Modbus-RTU 寄存器 `0x0040` ready 与 `0x0042` 开度（float mm） |
| `head` / `left` / `right` | 三路 BGR 帧（头部 1280×720、腕部 640×480），已在适配器内去畸变；映射为 `images.color.front` / `left_wrist` / `right_wrist` JPEG |
| `extensions.intrinsics_cam_*` | 三路标定元数据：`_K`、`_hw`、`_model="already_rectified"`、`_distortion=[]`（`FLOAT64, shape [0]`）、`_provenance` |

不发布 `joint_states.velocity` / `torque`（SDK V2.3.4_DUAL 未提供对应的只读
关节反馈），不发布底盘、导航或 session 状态流。下行动作可通过
`left_gripper` / `right_gripper` 写真实目标开度（mm，范围 0~80，Modbus 寄存器
`0x0002`；超出范围自动 clip）。

## 0. 前置准备

```bash
# 1. 激活环境（editable 安装 hw-cloudrobo-r2c，源码改动即时生效）
cd <repo>/packages/cloudrobo-r2c
uv pip install -e ".[client,cloud-adapter]"     # 或 pip install -e ...

# 2. 安装本适配器包（注册 entry points）
uv pip install -e examples/jaka_humanoid/robot   # 或 pip install -e ...
# 启用慧灵夹爪反馈/控制时，另装串口依赖：pip install "pyserial>=3.5"
#（或 uv pip install -e "examples/jaka_humanoid/robot[gripper]"）

# 3. SDK V2.3.4_DUAL 解压到本机，确认存在 Python 绑定：
#    Linux:   lib/<arch>/python3/jkrc.so
#    Windows: lib/WINDOWS_MSVC_V142_x64/python3/jkrc.pyd
#    config.sdk_root 指向该 SDK 根目录（适配器懒加载，优先匹配当前平台
#    的 python3 目录并临时加入 sys.path）

# 4. 确认控制器网络可达，并把 config.ip 改为现场地址
ping 192.168.1.101
```

绑定目录会自动按当前平台/架构优先选择（Windows x64 对应
`lib/WINDOWS_MSVC_V142_x64/python3`）；`jkrc*.so` / `jkrc*.pyd` 放在 SDK
根目录、`root/python3` 或 `lib/*/python3` 下均可被发现。

## 1. 启动机器人主程序（cloudroboclient 统一入口）

**方式 A：云端证书 bundle（正式接入 Cloudrobo 平台）**

```bash
python -m cloudrobo_r2c.cloudroboclient \
    --robot-config examples/jaka_humanoid/config/robot_config.yaml \
    --bundle       config/cert_xxx.zip
```

**方式 B：本地 YAML（无 bundle，局域网联调）**

```bash
python -m cloudrobo_r2c.cloudroboclient \
    --robot-config examples/jaka_humanoid/config/robot_config.yaml \
    --client-config config/client_config.yaml
```

**Mock 联调（无 SDK/无控制器）**：把 `--robot-config` 换成
`examples/jaka_humanoid/config/robot_mock_config.yaml`；输出固定 20 关节
（14 臂 + 4 身体 + 2 头）+ 2 个末端位姿 + 两个夹爪真实开度（42.0 / 58.0 mm）+ 三路
合成相机帧；`send_action()` 会更新关节、末端位姿和夹爪状态，用于验证 entry
point、schema、观测/动作 mapping、相机编码与上行链路。

## 2. 联调验证

```bash
# 终端 2：订阅观测，确认关节名/位置（双臂 6/7 关节 + 4/6 外部轴）、
# 可选末端位姿、三路相机图像与 intrinsics_cam_* 元数据
python examples/observation_subscriber.py

# 不依赖 entry point 安装的单元测试
cd packages/cloudrobo-r2c
pytest tests/test_jaka_humanoid_adapter.py tests/test_jaka_humanoid_cameras.py -q
```

推荐顺序：

1. 先跑 mock 配置 + 观测订阅，确认关节名顺序、单位、上行字段与三路图像
2. 真机：确认控制器 IP / SDK 路径与相机设备节点，只做 login 后读取观测，
   日志核对关节数值、相机型号与画面去畸变效果
3. 下行控制必须现场有人值守并确认急停可用：首个动作会自动上电、使能并进入
   EDG 伺服模式；先小步长验证关节方向、末端位姿单位（m/rad）和夹爪行程，
   再接入闭环策略

## 3. 配置要点

- `runtime.dry_run` 默认 `true`：只发布观测、不调用 `send_action()`。真机联调需
  在现场确认并具备急停条件后显式改为 `false`，动作才会下发；
  `keyboard_control.enabled: false`。
- `hardware.config.dry_run: true`：硬件适配器层 dry-run，仍正常连接并发布观测，
  但 `send_action()` 只记录日志，不创建控制线程、不写夹爪、不向机器人发运动命令。
  可与 `runtime.dry_run: false` 组合用于验证动作链路而不让机器人运动。
- 不配置 `hardware.topics`（因此不产生 `state/current`）、`camera_streaming`、
  `teleop_to_device` 或告警/事件规则。
- `hardware.config.grippers`：慧灵夹爪，每侧 `enabled` **默认 `false`**，启用时
  必须填写 `port`（Linux 如 `/dev/ttyUSB0`，Windows 如 `COM3`）；需要
  `pyserial>=3.5`。反馈读取 Modbus-RTU 寄存器 `0x0040`（ready=5 才接受
  float）与 `0x0042`（真实开度，float mm，范围 `0~80mm`）；下行动作通过
  `0x0002` 写入真实目标开度（float mm，超出 `0~80mm` 自动 clip）。启动时
  ready 非 5 或开度超出 `0~80mm` 会让 `connect()` 失败。
- `hardware.config.camera_enabled`：相机启动开关，**默认 `false`**。为
  `false` 时 `connect()` 不解析/不打开任何相机，也不上传图像和
  `intrinsics_cam_*` 元数据；设为 `true` 时必须配置 `hardware.config.cameras`。
- `hardware.config.cameras` 声明三路相机的 `serial`、输出 `width`/`height`、
  `fps` 和 `calibration.K` / `calibration.model` / `calibration.distortion`。
  `serial` 在 Linux 下匹配 `/dev/v4l/by-id/*<serial>*`；Windows 现场需为每路
  增加 `source: <OpenCV 设备号或路径>`（如 0/1/2）。
- 去畸变在适配器内完成（`cv2.initUndistortRectifyMap` + `cv2.remap`），
  上传的 `K`/`hw` 由适配器根据实际相机标定生成，`model` 固定为
  `already_rectified`、`distortion` 固定为空数组；`robot_config.yaml` 与
  `robot_mock_config.yaml` 共用同一套 `cameras` 标定，由单元测试校验。
- 相机需安装 OpenCV（core 的 `client` extra 已包含
  `opencv-python-headless`）。`camera_enabled: true` 且相机打开失败或 3 秒内
  无首帧时，`connect()` 会报错并清理已启动的相机与 SDK 会话。
- 相机设备是独占的：同一时刻只能被一个进程打开；需要并行运行多个客户端时，
  只让一个进程开启 `camera_enabled`，其他进程保持默认 `false`。
- 下行动作带速度、加速度与静态关节限位保护：底层控制线程以 125Hz（8ms）运行，
  关节按 `0.3 rad/s` 速度上限和 `2.0 rad/s²` 加速度上限单调逼近目标，不会越过
  目标；下发前按 JAKA 驱动参考的静态关节范围校验目标（越界直接拒绝），并逐拍
  读取 7 关节反馈。反馈超过 `0.25s` 不可用或指令与实测跟踪误差超过 `0.2 rad`
  时控制线程报错停止下发，避免带病运行。EDG 伺服调用固定 `step_num=1`：真机
  验证 `step_num=8` 会令控制器回放/排队目标、机械臂往返跳动，因此不能靠增大
  `step_num` 追踪 8ms 下发周期；停止或异常时调用 `motion_abort` 清空未完成
  轨迹。身体外部轴/末端位姿/夹爪仍按各自最大速率插值。
- 示例 `cloud_adapter.py`：R2C 在动作队列消费完后才发布新观测；收到观测并确认
  上一目标到位时，立即在同一观测事件上发送下一个 30 步关节 chunk（`publish_hz=15`
  时约 2s 消费完），不再额外等待下一帧新观测。R2C 等待动作期间不会主动重发
  观测（要等 3s 响应超时才重发），若再等一帧，每个 chunk 边界都会停顿约 3s，
  表现为机械臂一卡一卡。
- `r2c_to_device.mappings` 支持以下动作键（全部可选，按到达动作生成）：
  `left_joints` / `right_joints`（7 关节）、`left_joints_6` / `right_joints_6`
  （6 关节）、`body_joints`（4 轴）、`head_joints`（2 轴）、`left_eef` /
  `right_eef`（6 维 xyzrpy 或 7 维 xyz+四元数）、`left_gripper` /
  `right_gripper`（真实开度 mm，范围 `0~80`，范围外自动 clip）。同一条动作内
  同一手臂不能同时给关节和末端位姿，也不能同时给 6 维和 7 维位姿。
- `runtime.heartbeat` 是会话连接保活，不属于机器人状态流；按现场会话要求调整。

## 4. 已知限制

- 位姿 `rpy → quaternion` 采用仓库约定的 ZYX 公式（与 agibot 适配器一致）；
  如现场 `kine_forward` 的 RPY 约定不同，需要在 `_rpy_to_quaternion` 调整。
- 末端位姿优先通过 C API `kine_forward_with_robot` 读取，因为 Python 绑定
  `kine_forward` 只接受 6 维关节；C API 不可用时才回退 Python 绑定。若 FK
  返回非 0 或超时，第一帧会告警一次，之后每帧仍尝试调用以支持控制器恢复后
  自动带上末端位姿；期间只发关节观测。
- 适配器按 `get_robot_joint_position()` 返回长度支持每臂 6 或 7 关节；工位 2
  现场实测为 7+7 关节（7 轴臂），代码保留 6 轴兼容（仅当 Python 返回 6 且 C API
  第 7 槽为 0 时裁剪）。按 `get_ext_status(-1)` 返回的轴数上报 4~6 个外部轴
  （4 个身体轴，第 5/6 个为头部轴）；两侧关节数不一致或少于 4 个外部轴时会
  报错，轴类型未按 `body_j1` 直线、其余旋转配置时，需要按现场控制器配置调整
  `BODY_JOINT_NAMES` / `HEAD_JOINT_NAMES` / `EXT_AXIS_SCALES`。
- 工位 2 真机已观测到 7+7 关节与 4 个身体轴，以及 C API 末端位姿读取；6 轴
  兼容分支由 fake SDK 测试覆盖。旧版 README 曾把该机器人误记为 6 轴 Kargo，
  现已按现场观测纠正。
- 相机链路未在工位 2 真机验证（当前环境无现场相机）：去畸变、JPEG 编码和
  `already_rectified` 元数据由真实 OpenCV 与 fake VideoCapture 单测覆盖；
  三路图像为异步取最新帧，未做多相机硬件同步。Windows 上串口号不能自动
  映射到 UVC 设备，必须配置 `source`；Linux 才按 `/dev/v4l/by-id` 匹配。
- 畸变模型支持 `rational_polynomial`（8 系数）、`inverse_brown_conrady` /
  `brown_conrady` / `plumb_bob`（4/5/8 系数）；模型不匹配或参数长度不符会在
  配置加载时直接报错。标定为静态配置，不支持运行时更新。
- 慧灵夹爪反馈已在工位 2 真机上读到 `80.0 mm` 左右两侧开度（需在配置中启用并
  填对串口）；写目标在真机联调中已下发过，但夹爪写后到位与回读尚未完成完整
  验证，当前主要由 fake Modbus 从站单测覆盖。现场需确认夹爪确实是 Modbus-RTU
  从站地址 1、115200 8N1、寄存器地址、写目标寄存器和 `80mm` 行程与现场一致
  （不一致时调整 `_HLGripper` 常量）。夹爪关闭或读取失效时
  `end_effector_states` 自动省略，不影响关节和其他观测。
- 下行控制已由 fake SDK 单测覆盖，并在真机上实际下发过一次动作；**完整的真机
  关节/末端位姿/夹爪闭环验证尚未完成**。现场联调必须有人值守并确认急停可用；
  先小步长确认关节方向、末端位姿单位与夹爪行程，再逐步放开速度。控制线程在
  首个动作到达时才上电/使能，`disconnect()` 或动作异常停止时会下使能并退出
  EDG 模式。
- 机器人本体：适配器只调用一次 `login()`、`disconnect()` 时 `logout()`，
  不主动抢占或踢掉其他连接。SDK V2.3.4_DUAL 文档未定义多客户端同时登录同一
  控制器时的控制权/抢占语义，未做现场验证；建议同一控制器只运行一个客户端。
