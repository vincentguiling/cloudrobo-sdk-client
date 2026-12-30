# JAKA Kargo（k10_R）接入指南

本示例基于 a5090 硬件 bridge（`robohub` Driver + `hil_bridge`）把 JAKA Kargo 双臂接入 R2C，并回放 `actions/` 下现场录制的三组动作。适配器不直接调用 JAKA SDK，只通过 ROS 2 话题与 bridge/Driver 交互，全部进程运行在机器人主机的同一 ROS 2 domain 内：

```
robohub Driver (jaka_rlt_driver_node)   /left_arm/joint_states /right_arm/joint_states
                                         /left_arm/cur_tcp_pose /right_arm/cur_tcp_pose
              ^ /rlt_driver/{left,right}_joint_command
hil_bridge (policy_only:=true)          仲裁 + 时间戳/租约门禁 + 伺服引导
              ^ /rlt/jaka/policy_command      /jaka/control_owner (latched: policy|human|fault|initializing)
jaka_kargo_robot.jaka_kargo_adapter      R2C 边缘适配器（本目录 robot/）
```

## 目录

| 路径 | 说明 |
| --- | --- |
| `robot/jaka_kargo_adapter.py` | R2C 硬件适配器 `JakaKargoHardwareAdapter` 与无 ROS 的 `JakaKargoMockAdapter` |
| `config/robot_config.yaml` | 真机配置（默认两层 `dry_run: true`） |
| `config/robot_mock_config.yaml` | mock 配置（无硬件 / 无 ROS 联调） |
| `actions/jaka_pose_group{1,2,3}_joints.json` | 现场录制的三组关节动作 |
| `launch/jaka_kargo_rlt_driver.launch.py` | rlt 模式 Driver 启动文件：`hil_robot.launch.py mode:=rlt` 的参数 + 关键帧外推 |
| `cloud_adapter.py` | 云侧示例：按 1→2→3 回放三组动作并校验到位 |

## 安装

机器人主机需要 Ubuntu 22.04 + ROS 2 Humble，并按 k10_R 的 README 构建好 `k1_msgs`、`robohub`、`hil_bridge`。在仓库根目录执行：

```sh
python3 -m venv .venv && source .venv/bin/activate
python -m pip install -e 'packages/cloudrobo-r2c[client,cloud-adapter]'
uv pip install -e packages/cloudrobo-r2c/examples/jaka_kargo/robot
```

## 真机验证

以下命令在机器人主机上执行，每个终端先 source ROS 与 k10_R 工作区，并按现场约定设置 `ROS_DOMAIN_ID`、`RMW_IMPLEMENTATION`（Driver、bridge、r2c 三者必须一致）：

```sh
source /opt/ros/humble/setup.bash
source ~/wanli_ws/jaka_vla_infra_a5090/src/hardware/jaka_robot/k10_R/install/setup.bash
```

1. 启动 Driver 与 bridge。Driver 启动会登录、上电并使能机器人，请确认现场无人处于运动范围内、急停可用。Driver 用本目录的 `launch/jaka_kargo_rlt_driver.launch.py` 启动：参数与 `hil_robot.launch.py mode:=rlt` 相同，另外打开了关键帧外推（见"平滑插值"）。

   ```sh
   ros2 launch packages/cloudrobo-r2c/examples/jaka_kargo/launch/jaka_kargo_rlt_driver.launch.py robot_ip:=<控制器 IP> edg_local_ip:=<主机 IP>
   ros2 run hil_bridge hil_bridge --ros-args -p policy_only:=true -p enable_gripper:=false
   ros2 topic echo /jaka/control_owner --once      # 期望 data: policy
   ros2 param get /jaka_robot_driver interpolation_max_extrapolation_time   # 期望 0.1
   ros2 param get /jaka_robot_driver interpolation_frequency                # 期望 500.0
   ```

2. 空运行验证观测链路。两层 `dry_run` 都为 `true` 时适配器只记录将要下发的动作，不向 bridge 发布：

   ```sh
   python -m cloudrobo_r2c.cloudroboclient --robot-config packages/cloudrobo-r2c/examples/jaka_kargo/config/robot_config.yaml <连接参数>
   ```

   日志出现 `connected: ... owner=policy dry_run=True` 即观测链路正常。

3. 回放三组动作。把 `robot_config.yaml` 中 `runtime.dry_run` 与 `hardware.custom_config.dry_run` 改为 `false` 后重启 r2c，再运行云侧示例：

   ```sh
   python packages/cloudrobo-r2c/examples/jaka_kargo/cloud_adapter.py --help
   ```

   示例以 15 Hz 发送关节目标，每组动作在容差内到位后进入下一组，三组完成后停止。

### 启动脚本（Driver / bridge / r2c）

上面的第 1、2、3 步也可以直接用本目录 `scripts/` 下的启动脚本（在机器人主机的仓库根目录执行，各自占一个终端，前台运行、Ctrl-C 退出）。脚本自动加载 ROS 2 与 k10_R 工作区（`K10_DIR` 可覆盖），默认 `rmw_fastrtps_cpp`、`ROS_DOMAIN_ID=12`、现场 LAN 的 `fastdds_remote_lan.xml`（已设置的 `RMW_IMPLEMENTATION`/`ROS_DOMAIN_ID` 优先）：

```sh
# Driver（rlt 模式：500 Hz policy servo tick、0.1 s 外推、10 帧缓冲；启动即登录、上电、使能机器人）
bash packages/cloudrobo-r2c/examples/jaka_kargo/scripts/start_driver.sh
bash packages/cloudrobo-r2c/examples/jaka_kargo/scripts/start_driver.sh \
    --robot-ip 192.168.3.204 --edg-ip 192.168.3.6 --edg-port 10011   # 现场默认值，可用 JAKA_ROBOT_IP / JAKA_EDG_LOCAL_IP / JAKA_EDG_PORT 代替
# hil_bridge（policy_only、夹爪关闭）
bash packages/cloudrobo-r2c/examples/jaka_kargo/scripts/start_bridge.sh
# r2c 客户端（仓库 .venv；连接参数与配置同第 2、3 步）
bash packages/cloudrobo-r2c/examples/jaka_kargo/scripts/start_r2c.sh          # dry_run，与仓库配置一致
bash packages/cloudrobo-r2c/examples/jaka_kargo/scripts/start_r2c.sh --live   # 下发动作：两层 dry_run 改为 false
bash packages/cloudrobo-r2c/examples/jaka_kargo/scripts/start_r2c.sh --help   # 其余参数透传给 cloudroboclient
```

Driver 脚本使用 `launch/jaka_kargo_rlt_driver.launch.py`，确认现场无人处于运动范围内、急停可用后再运行；检测到 `jaka_rlt_driver_node` 已在运行时拒绝重复启动。bridge 脚本只允许一个实例，已存在 `hil_bridge` 时拒绝启动；其余参数追加在默认 `--ros-args -p policy_only:=true -p enable_gripper:=false` 之后。Driver 与 bridge 需先于 r2c 启动在同一 ROS 2 域内。r2c 脚本用仓库内 `.venv` 启动 `cloudrobo_r2c.cloudroboclient`；`--live` 使用配置同目录的临时副本把两层 `dry_run` 改为 `false`，不改动 `robot_config.yaml`，退出时自动删除临时文件。首次使用前需先完成上面的安装步骤。

## 平滑插值

插值在 robohub Driver 里完成，适配器不重采样：Driver 的 Policy 关节缓冲以 `interpolation_frequency` 的伺服周期下发（launch 默认 500 Hz，即 2 ms），按关键帧时间戳在相邻两帧之间线性插值；时间越过最新一帧后，按最后两帧的斜率线性外推，最长 `interpolation_max_extrapolation_time` 秒。bridge 只接受与当前时钟相差不超过 20 ms 的时间戳，所以适配器每个云端动作步只发一帧（15 Hz，时间戳取当前时钟），帧间的连续运动全部由 Driver 补出。

Driver 默认 `interpolation_max_extrapolation_time=0.0`（不外推）：此时最新一帧一到就过时，伺服周期重复同一目标，15 Hz 的步进退化成"到达即保持"的台阶。`launch/jaka_kargo_rlt_driver.launch.py` 把它默认设为 `0.1 s`（约 1.5 个云端步长，可覆盖步进抖动），并透传 `interpolation_frequency`、`interpolation_buffer_size`。

伺服周期默认改为 500 Hz（Driver 默认 125 Hz，即 8 ms）：每个周期 Driver 调一次 `edg_servo_j(..., step_num=1)`，对 k10_R 的 1 ms 伺服周期只覆盖 1 ms。真机以恒定关节速度回放时，125 Hz 下关节反馈出现约 112 ms 周期的速度纹波（每 8 ms 位移在 0.0002–0.0019 rad 间起伏），500 Hz 下反馈速度曲线平坦，现场确认运动平滑。

适配器侧两项保护让外推始终可控：

| 配置项 | 默认 | 说明 |
| --- | --- | --- |
| `action_rate_hz` | `15.0` | 云端动作步频，与 `runtime.publish_hz` 保持一致；相邻两帧间隔小于半个步长时合并、延后到最近可用时刻发布，避免两帧过近导致外推斜率过大 |
| `hold_after_s` | `0.075` | 超过该时长没有新动作时补发一帧保持目标（重复最后一次目标），使 Driver 外推斜率归零、不会冲过终点；须大于一个步长 |

动作恢复时从保持目标续接，Driver 仍按最近两帧斜率外推，不需要适配器再插值。

## 其它配置

| 配置项 | 默认 | 说明 |
| --- | --- | --- |
| `feedback_timeout_s` | `1.0` | 关节/TCP/图像反馈超过该时长视为过期，不再上报 |
| `connect_timeout_s` | `5.0` | 连接阶段等待双臂关节反馈的超时 |
| `enable_gripper` | `false` | k10_R HIL 工作区未集成夹爪执行节点，保持 `false` |
| `camera_enabled` / `cameras` | `false` | 开启后按 `cameras` 采集并在本机去畸变，图像以 BGR 上传，`camera_intrinsics` 标记 `already_rectified` |
| `topics` | 见 `DEFAULT_TOPICS` | 覆盖默认 ROS 2 话题名 |

## 本地联调（无硬件）

`config/robot_mock_config.yaml` 使用 `JakaKargoMockAdapter`（不依赖 ROS，把指令关节位置回显为观测），可在开发机上跑通 r2c 与 `cloud_adapter.py` 的完整链路：

```sh
python -m cloudrobo_r2c.cloudroboclient --robot-config packages/cloudrobo-r2c/examples/jaka_kargo/config/robot_mock_config.yaml <连接参数>
python packages/cloudrobo-r2c/examples/jaka_kargo/cloud_adapter.py --max-joint-speed 2.0 <连接参数>
```
