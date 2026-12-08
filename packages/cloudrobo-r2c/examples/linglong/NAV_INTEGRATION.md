# R2C 站点导航对接文档（LingLong-H / SEER）

本文约定 **R2C 通道下发站点名导航**与**状态反馈**的字段，供云端/其他端接入时
遵循。设计背景与现场证据见 [`NAV_DESIGN.md`](NAV_DESIGN.md)。

## 1. 架构

```
云端/其他端 ──R2C action（extensions.nav_goal / nav_route / nav_command）──▶ r2c client
r2c client ──TCP 19206（3051/3066/3001/3002/3003）──▶ SEER 原厂控制器
r2c client ──TCP 19204（1100/1060/1301/1000）──▶ SEER 状态/地图
云端/其他端 ◀──R2C observation.extensions.nav（JSON 状态）── r2c client
```

- 云端**只发站点名**，不发坐标、不换算地图、不调 Nav2。
- 导航是异步长任务（数秒~数分钟），与 30 Hz 动作 chunk 独立；导航期间动作帧
  仍可正常控制上身。
- 站点名、地图和到站判定都以 SEER 当前地图为准。

## 2. 下发：action + 扩展字段

在 action 帧的 `extensions` 中加入下列任一字段（均为 `STRING` 标量）：

```yaml
# 单站
extensions.nav_goal = {dtype: STRING, shape: [], data: "LM1"}

# 多点固定路径（JSON 数组字符串）；给出时优先于 nav_goal
extensions.nav_route = {dtype: STRING, shape: [], data: '["LM4","LM7","LM1"]'}

# 可选控制命令
extensions.nav_command = {dtype: STRING, shape: [], data: "cancel"}  # cancel/pause/resume
```

约束：

- **goal_id = 该 action 帧的 `timestamp`（ms）**。同一个 chunk 的每一步 timestamp
  相同，适配器据此幂等去重；云端不要为同一目标反复发送带新 timestamp 的帧。
- **只有“导航指令帧”携带导航扩展**，普通动作帧不带；否则每帧都会被当成新目标。
- `nav_route` 的站点顺序即执行顺序；第一站必须等于机器人当前站
  （1100 的 `current_station`），长度 2~16，不能重复中间站。
- 新目标到达时：若有在途任务，先 3003 取消，等待停车/终态（上限 2 s），
  再预检并下发；等待超时则拒绝新目标并回报 `rejected`。
- `cancel` / `pause` / `resume` 分别对应原厂 3003 / 3001 / 3002；只对当前
  关联任务生效。

## 3. 反馈：`{project_id}/{device_id}/state/observations` 的扩展字段

设备端在每条 Observation 上带：

```yaml
extensions.nav = {dtype: STRING, shape: [], data: "<JSON>"}
```

JSON 字段：

| 字段 | 类型 | 含义 |
|---|---|---|
| `goal_id` | int/null | 当前/最近一次导航指令的 action timestamp |
| `task_id` | string/null | SEER 原厂任务 ID（单站 3051 或路线最后一段） |
| `target` | string/null | 单站目标；多点时为最后一站 |
| `route` | list/null | 多点路线站点名 |
| `state` | string | `unknown/idle/precheck/dispatching/running/paused/completed/failed/canceled/rejected` |
| `task_status` | int/null | 1100 原始 `task_status`：0 空闲、1/2 运行、3 暂停、4 成功、5 失败、6 取消 |
| `current_station` | string/null | 1100 当前站 |
| `arrived` | bool | 已到站且满足停稳/定位/误差条件 |
| `confidence` | float/null | 1100 定位置信度 |
| `position_error_m` | float/null | 与目标站坐标距离 |
| `yaw_error_rad` | float/null | 与目标站朝向误差 |
| `error` | string/null | 失败/拒绝原因 |
| `updated_at` | string | 状态采集时间（带时区） |

示例：

```json
{
  "goal_id": 1765000000000,
  "task_id": "8f3c...",
  "target": "LM1",
  "route": null,
  "state": "running",
  "task_status": 1,
  "current_station": "LM4",
  "arrived": false,
  "confidence": 0.988,
  "position_error_m": 3.42,
  "yaw_error_rad": 0.02,
  "error": null,
  "updated_at": "2026-12-08T19:27:49+08:00"
}
```

**到站判定**由设备端计算并在 `arrived` 给出，云端可复核：
任务 ID/目标匹配、`task_status=4`、`current_station=target`、`is_stop=true`、
速度接近 0、`position_error_m <= 0.1`、`yaw_error_rad <= 0.1`、
`confidence >= 0.8`。

## 4. 站点与地图

- **站点表以 1301 为准**：当前现场为 `LM1`–`LM13`。目标站不在表中时拒绝。
  巡视路线中的 `LM14` 当前未出现在 1301，按现场助手意见先从待执行方案排除；
  需现场确认地图/站点部署后再使用。
- **地图名称**：1100 的 `current_map`，当前为 `20261110094929257`。
- **地图 MD5**：1100 的 `current_map_md5` 与 `.smap` 文件 MD5 口径不同
  （现场分别为 `27b1da...` 与 `5275c8...`）。现场助手建议先暂停并核对版本；
  实现默认严格：配置了 `nav.map_md5` 时必须与 1100 一致，否则拒绝下发。
  只有把 `map_md5` 留空、现场确认当前加载版本后，才仅校验地图名称。
- **多点路线起点**：3066 第一段必须从已核实、停稳的具名站开始；实现要求
  `current_station == route[0]`，不假设首段可用 `SELF_POSITION`。
- 云端不需要保存地图或坐标文件；换图/重定位由现场 SEER 负责。

## 5. 安全与错误

- **execute 门**：设备端 `nav.execute` 默认 `false`，只允许只读查询；
  现场确认后显式开启才允许 3051/3066/3001/3002/3003。
- **控制权**：1060 `locked=true` 且 owner 不是允许值时拒绝。
- **预检**：地图名称一致；配置了 `map_md5` 时必须与 1100 一致；
  `emergency=false`、`blocked=false`、`errors/fatals` 为空、
  `confidence>=0.8`、空闲且停稳；多点路线还要求当前站等于路线首站。
- **不重发**：3051/3066 回执超时置 `unknown`，记录 `task_id`；不得自动重发，
  先查 1100 原任务，再由操作员/云端决定取消或重试。
- **断开**：R2C 断开时发送 3003，取消在途任务。
- **与速度通道互斥**：不要在 SEER 站点同时使用 `extensions.chassis_vel`；
  导航与遥操/手控的运动 owner 由现场约定。

## 6. 云端示例（伪代码）

```python
import json
from cloudrobo_r2c.common.models import Actions

# 单站：只发一帧，chunk_size 可为 1；goal_id = timestamp
action = Actions.from_dict({
    "timestamp": 1765000000000,
    "chunk_size": 1,
    "joint_states": {"names": [], "position": [], "velocity": [], "torque": []},
    "end_effector_poses": {},
    "end_effector_states": {"names": [], "position": []},
    "extensions": {
        "nav_goal": {"dtype": "STRING", "shape": [], "data": b"LM1"},
    },
})
client.publish_actions(action)

# 多点
action.extensions["nav_route"] = {
    "dtype": "STRING", "shape": [], "data": json.dumps(["LM4", "LM7", "LM1"]).encode()
}
```

示例脚本：

```bash
python examples/linglong/cloud_adapter.py --control-mode nav --nav-station LM1
python examples/linglong/cloud_adapter.py --control-mode nav --nav-route LM4,LM7,LM1
```

## 7. 客户端状态机

| 事件 | 行为 |
|---|---|
| 收到新 `nav_goal`/`nav_route`（新 goal_id） | 有在途任务 → 3003 取消并等待终态（≤2 s）→ 预检 → 3051/3066 → 记录 task_id → `dispatching` |
| 同一 goal_id 重复帧 | 忽略（幂等） |
| 3001/3002/3003 | 暂停/恢复/取消当前任务，状态随 1100 更新 |
| 3051/3066 回执超时 | `state=unknown`，不重发；保留 task_id 供核对 |
| 1100 匹配到任务 | `running/paused/completed/failed/canceled`，按 `task_status` 映射 |
| 到站条件满足 | `completed` 且 `arrived=true` |
| 预检失败 | `rejected`，`error` 给出原因 |
| R2C 断开 | 3003 取消在途任务 |