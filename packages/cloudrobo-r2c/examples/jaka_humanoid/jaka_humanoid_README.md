# 节卡（JAKA）人形机器人 R2C 接入启动指南（纯观测）

按 `SDK V2.3.4_DUAL`（K1-SDK）接入 JAKA K1 / Kargo 人形机器人，参考
`examples/lingloong` 的三方 out-of-tree 适配器模式（entry-points 注册）。

**接入范围仅限观测**：不接入告警、事件、`state/current` 状态上报、相机、
夹爪、导航或动作。适配器 `connect()` 只做 SDK `login()`，不下发
`power_on` / `enable_robot` / `servo_move_enable` / `edg_init` 等任何
控制命令；`send_action()` 收到动作只记录 warning 并忽略。

| entry point | 说明 |
|---|---|
| `jaka_humanoid` | 真机（`hardware.type: "jaka_humanoid"`） |
| `jaka_humanoid_mock` | 软件 mock，无 SDK/无网络（`hardware.type: "jaka_humanoid_mock"`） |

## 观测内容

| 字段 | 内容 |
|---|---|
| `joint_states.names` | 双臂 14 关节 + 外部轴：K1 人形为 `body_j1..j4` + `head_j1..j2`（共 20），Kargo 为 `body_j1..j4`（共 18） |
| `joint_states.position` | 双臂关节 `get_robot_joint_position()`（rad）；外部轴来自 `get_ext_status(-1)`：`body_j1` 为 ext0（mm→m），`body_j2..j4` 与头部轴为 deg→rad |
| `end_effector_poses.names` | `["left_ee", "right_ee"]` |
| `end_effector_poses.pose` | 7 维 `[x, y, z, qx, qy, qz, qw]`（m）；由 `kine_forward(robot_id, joints)` 的 mm/rpy 转换；控制器不响应 FK 时**自动省略该项**，关节观测照常上报 |

不发布 `joint_states.velocity` / `torque`（SDK V2.3.4_DUAL 未提供对应的只读
关节反馈），不发布图像、夹爪、底盘、导航或 session 状态流。

## 0. 前置准备

```bash
# 1. 激活环境（editable 安装 hw-cloudrobo-r2c，源码改动即时生效）
cd <repo>/packages/cloudrobo-r2c
uv pip install -e ".[client,cloud-adapter]"     # 或 pip install -e ...

# 2. 安装本适配器包（注册 entry points）
uv pip install -e examples/jaka_humanoid/robot   # 或 pip install -e ...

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
（14 臂 + 4 身体 + 2 头）+ 2 个末端位姿，用于验证 entry point、schema、
观测 mapping 与上行链路。

## 2. 联调验证

```bash
# 终端 2：订阅观测，确认关节名/位置（K1 为 20 关节，Kargo 为 18）与可选末端位姿
python examples/observation_subscriber.py

# 不依赖 entry point 安装的单元测试（fake jkrc + mock + YAML/translator）
cd packages/cloudrobo-r2c
pytest tests/test_jaka_humanoid_adapter.py -q
```

推荐顺序：

1. 先跑 mock 配置 + 观测订阅，确认关节名顺序、单位与上行字段
2. 真机：确认控制器 IP / SDK 路径，只做 login 后读取观测，日志核对关节数值
3. 现场有人值守急停；本配置没有上使能/动作路径，不要把它用于任何动作闭环

## 3. 配置要点

- `runtime.dry_run: true` 固定开启，`keyboard_control.enabled: false`。
- 不配置 `hardware.topics`（因此不产生 `state/current`）、`camera_streaming`、
  `teleop_to_device` 或告警/事件规则。
- `r2c_to_device.mappings` 必须至少一条（schema 要求），配置中使用不存在
  的 `extensions.jaka_humanoid_no_actions` 源字段，实际不会生成任何动作；
  即使动作到达，`send_action()` 也只记录 warning。
- `runtime.heartbeat` 是会话连接保活，不属于机器人状态流；按现场会话要求调整。

## 4. 已知限制

- 位姿 `rpy → quaternion` 采用仓库约定的 ZYX 公式（与 agibot 适配器一致）；
  如现场 `kine_forward` 的 RPY 约定不同，需要在 `_rpy_to_quaternion` 调整。
- `kine_forward` 依赖控制器支持；若返回非 0 或超时，第一帧会告警一次，之后
  每帧仍尝试调用以支持控制器恢复后自动带上末端位姿；期间只发关节观测。
- 适配器按 `get_ext_status(-1)` 返回的轴数上报 4~6 个外部轴：4 个为身体轴
  （Kargo），第 5/6 个为头部轴（K1 人形）；少于 4 个或轴类型未按
  `body_j1` 直线、其余旋转配置时，需要按现场控制器配置调整
  `BODY_JOINT_NAMES` / `HEAD_JOINT_NAMES` / `EXT_AXIS_SCALES`。
- 未在真机上验证 SDK 绑定/IP 连接、`get_ext_status` 的 `pos_fdb` 字段形态或
  `kine_forward` 的实际返回布局；mock 与 fake SDK 测试覆盖的是解析/协议逻辑。
