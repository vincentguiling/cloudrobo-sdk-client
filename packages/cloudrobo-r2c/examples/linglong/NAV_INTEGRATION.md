# R2C 导航点下发对接文档（LingLong-H / guodi-nav2）

本文约定 **R2C 通道下发导航目标**与**状态反馈**的接口，供云端/其他端在接入导航能力时遵循。
实现上，设备端（r2c client）接单侧 ROS2 Nav2 栈（guodi-nav2：Nav2 + slam_toolbox），
本文只定义 R2C 与设备端之间的数据契约。

## 1. 架构

```
云端/其他端 ──R2C actions（仅导航指令帧携带 nav_goal）──▶ r2c client ──▶ guodi-nav2（Nav2 NavigateToPose）
云端/其他端 ◀──R2C localization_states（位姿/状态/置信度）──────── r2c client ◀── map→odom→base_link / /map
```

- 导航目标是**异步长任务**（数秒~数分钟），与 30Hz 动作 chunk 相互独立；
- 导航期间动作帧仍可正常执行臂/夹爪动作（两者并行，见 §3 约束）。

## 2. 下发：action + `extensions.nav_goal`

在 action 帧的 `extensions` 中加入自描述扩展：

```yaml
# action.extensions
#   nav_goal = {dtype: FLOAT32, shape: [3], data: <x, y, yaw>}
```

- `x, y`：目标位置（米），`map` 坐标系，**必须落在当前地图范围内**；
- `yaw`：目标朝向（弧度）；
- **goal_id = 该 action 帧的 `timestamp`（ms）**；客户端以它去重与关联状态；
- **只有"导航指令帧"携带 `nav_goal`**，普通动作帧不带——否则每帧都会被当作新目标
  （会不断抢占，机器人抖动、无法到达）；
- 客户端收到带 `nav_goal` 的帧时：若 `goal_id` 与当前 active 相同则忽略；
  否则先取消旧目标（等待终态，上限 1~2s；超时由 Nav2 preempt），再下发新目标。

## 3. 反馈：`{project_id}/{device_id}/state/localization_states`

使用 `LocalizationState`（`common/protos/localization_state.proto`），
`hardware.topics` 以 publish 绑定 + collector 发布：

| 字段 | 含义 |
|---|---|
| `timestamp` | 状态时间（ms） |
| `source` | 如 `"guodi-nav2"` |
| `status` | 定位状态：`LOCALIZED` / `LOST` / `INITIALIZING`；可在末尾追加 `|goal_id=<id>` 作为临时关联（见下） |
| `frame_id` | `"map"` |
| `odom_pose` | odom 系位姿（PoseWithCovariance） |
| `map_pose` | map 系位姿（PoseWithCovariance）——到达判断主要依据 |
| `confidence` | 定位置信度 0~1 |

**到达判定（云端负责）**：`distance(map_pose, goal_xy) < 阈值`（建议 0.05~0.1 m）且
`|yaw 误差| < 0.1 rad`。

**goal_id 关联**：当前 `status` 为字符串字段，临时方案可写
`"LOCALIZED|goal_id=1754...|state=RUNNING"`；**正式方案建议**扩展 proto 增加可选字段
（`goal_id`、`nav_state`、`distance_remaining`），protobuf 加字段向后兼容，旧端可忽略。

任务级状态（取消/失败原因/恢复次数）当前不在 `LocalizationState` 中；
如需完整闭环，扩展字段或另建 `{pid}/{did}/nav/status` topic。

## 4. 地图与坐标（触发端需要什么）

- **地图存在机器人上位机上**，不在触发端：`~/guodi-nav2/runtime/maps/<id>/map.data` +
  `map.posegraph`（slam_toolbox 序列化），`runtime/MAP_RESTORE.json` 记录最近恢复的
  地图前缀、位姿种子与文件哈希；容器内对应 `/runtime/maps`。
- 触发端**不需要保存地图或记录坐标文件**：只要下发目标点（map 坐标系 x/y/yaw），
  且目标在当前地图覆盖范围内；地图与定位会话（`map_id`、位姿种子）在设备端维护。
- 若触发端需要展示地图，可订阅 `/map`（`nav_msgs/OccupancyGrid`，内部 ROS2），
  或使用设备端地图 Web 页面（loopback + token）。
- 换图/重定位后坐标系会变化：跨会话接入前先确认当前 `map_id` 与定位状态
  （`status=LOCALIZED`、`confidence` 足够）。

## 5. 安全与约束

- 速度上限由设备端 nav 栈固定（当前 0.2 m/s、0.1745 rad/s），R2C 侧不可调；
- 物理输出默认关闭：guodi-nav2 的 `velocity_bridge` 需显式 `--execute` + 现场确认才开车；
- 与 `/motion-owner` 排他锁协调：VR 遥操/手控占用时导航不可抢占运动权；
- 取消/替换期间应停车（velocity_bridge gate 关闭、零速），确认停车后再下发新目标；
- 导航目标仅在定位有效（`LOCALIZED`）时下发；`LOST` 时拒绝并回报失败；
- R2C 侧 `runtime.dry_run`/`hardware.config.dry_run` 与导航无关：动作 dry_run 不阻止导航
  执行，测试导航时请单独确认物理输出桥状态。

## 6. 示例（云端适配器伪代码）

```python
# 1) 发目标：仅在指令帧携带 nav_goal，goal_id = 该帧 timestamp
action = Actions.from_dict({...})
action.extensions["nav_goal"] = ExtensionValue(
    dtype=FLOAT32, shape=[3], data=[x, y, yaw]
)
client.publish_actions(action)

# 2) 跟踪：订阅 localization_states，按 status 中的 goal_id 过滤
#    到达判断：distance(map_pose.xyz, goal_xy) < 0.1
```

## 7. 状态机（客户端侧）

| 事件 | 行为 |
|---|---|
| 收到带 `nav_goal` 的帧（新 goal_id） | 若有 active → cancel 旧目标并等待终态（≤2s）→ 下发新目标 → 立即上报 `RUNNING|goal_id=新` |
| 同一 goal_id 重复帧 | 忽略（幂等） |
| 取消请求（如"停车"） | cancel 当前目标 → 上报 `STOPPING`/`IDLE` |
| 目标成功/失败/取消 | 上报终态并携带 goal_id；丢弃旧 goal 的迟到状态 |
| 定位丢失（LOST） | 拒绝新目标并上报失败原因 |