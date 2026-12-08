# R2C 站点导航接入设计（LingLong-H / SEER）

本文是导航接入的**设计说明**；云端到 R2C 的字段契约见
[`NAV_INTEGRATION.md`](NAV_INTEGRATION.md)。

目标是在 R2C 通道上支持「云端下发站点名 → 设备端调用 SEER 原厂任务协议 →
状态回传」。**不使用 Nav2、坐标换算或底盘速度接口**：现场实际执行导航的是
上位机上的 SEER 原厂控制器，站点、地图和到站判定都以 SEER 为准。

## 1. 现场事实（只读核对，2026-12-08）

| 项 | 值 |
|---|---|
| 上位机 / R2C client | `172.30.77.2`，机器人专网地址 `192.168.1.134` |
| SEER 底盘 | `AMB-01`，`192.168.1.204` |
| 状态端口 | TCP `19204`（1000/1004/1020/1060/1100/1301） |
| 任务端口 | TCP `19206`（3051/3066/3001/3002/3003） |
| 地图/配置端口 | TCP `19207`（4011） |
| 当前地图 | `20261110094929257`，1100 返回 `current_map_md5=27b1da...` |
| 当前站点 | `LM4`，`task_status=0`，`is_stop=true`，`confidence≈0.988` |
| 站点表 | 1301 返回 `LM1`–`LM13`（13 个 `LocationMark`） |
| 原厂实现 | `guodi-retail-upper` 的 `navigation/seer_task.py`；现场交接见 `RETAIL_HANDOFF.md` 第 3、4 节 |

已确认的协议要点：

- **3051 单站**：`{"source_id":"SELF_POSITION","id":"LM1","task_id":"<32 hex>"}`。
- **3066 多点/固定路径**：`{"move_task_list":[{"source_id":"LM4","id":"LM7","task_id":"..."}, ...]}`；
  每段独立 `task_id`，第一段 `source_id` 是当前站，机器人必须在路线起点。
- **1100 状态**：`task_status` 为整数；`3/4/5/6` = 暂停/成功/失败/取消；
  `0` 空闲；`1/2` 运行中。回包含 `task_id`、`target_id`、`current_station`、
  `x/y/angle`、`confidence`、`is_stop`、`vx/vy/w`、`emergency`、`blocked`、
  `errors`、`fatals`、`create_on`、`current_map`、`current_map_md5`。
- **控制权**：1060 返回 `locked`/`owner`；导航前要求未被其他 owner 锁定，
  不使用 2010 底盘速度接口。
- **回执不确定**：3051/3066 请求超时后不得重发；先记下 `task_id`，再用 1100
  查原任务，避免同一段执行两次。

### 1.1 已发现的现场差异（已向现场助手确认处理原则）

现场助手 2026-12-08 答复：**先暂停这条路线并核对版本**；在线站点表里查不到的
点先从待执行方案排除；多点路线从已经核实、停稳的具名站开始，单点接口接受的
起点写法不能直接推定多点接口也支持。上述三项都可先只读核对。

1. **地图 MD5 不一致**：1100 的 `current_map_md5=27b1da...`，而
   `retail.site.json` 固定的是 `.smap` 文件 MD5 `5275c8...`。按助手意见，
   实现**默认严格校验**：配置了 `nav.map_md5` 时，1100 的
   `current_map_md5` 必须一致，否则拒绝下发并在状态里给出
   `map identity mismatch`。只有把 `map_md5` 留空、现场确认当前加载版本后，
   才只校验 `current_map` 名称；`allow_map_md5_mismatch` 仅用于只读诊断，
   不能作为运动放行条件。
2. **LM14 不在 1301 站点表**：1301 只返回 `LM1`–`LM13`，但巡视路线使用了
   `LM14`。按助手意见，目标站不在当前在线站点表时**从待执行方案排除**；
   实现以 1301 为准，`LM14` 在 1301 出现前不可作为 3051/3066 目标。
3. **3066 起点**：原厂实现要求机器人已在路线第一站；按助手意见，多点路线
   从已核实、停稳的具名站开始，**不假设 3066 首段可用 `SELF_POSITION`**。
   实现显式校验 `current_station == route[0]` 且 `task_status` 为空闲/终态、
   `is_stop=true`。

上述差异意味着：当前现场数据下，单站 3051 只应对 1301 中的站点放行；若
`map_md5` 仍配置为 `5275...`，预检会拒绝并提示核对版本。这是有意的安全行为，
不是实现缺陷。

## 2. 方案对比

| 方案 | 描述 | 结论 |
|---|---|---|
| A. R2C action 扩展 + SEER 3051/3066 | 云端只发站点名；设备端适配器调原厂 TCP | **采用** |
| B. 独立 nav topic / proto | 语义更清晰、状态闭环完整 | 后续演进；本期用 action 扩展 + 观测扩展 |
| C. 云端直接算 x/y/yaw 调 Nav2 | 复用 guodi-nav2 | **不采用**：现场导航执行方是 SEER，Nav2 不是任务 owner；两套地图坐标系也不同 |
| D. 云端直接连 SEER TCP | 少一层转发 | **不采用**：鉴权、审计、现场网络边界都在设备端 |

## 3. 架构

```
云端 / 其他端
  │ R2C action（仅"导航指令帧"携带 extensions.nav_goal / nav_route）
  ▼
r2c client（linglong 适配器，上位机 172.30.77.2）
  │ SeerNavClient（独立线程）
  │   1) 1100/1060/1301/1000 预检
  │   2) 3051 单站，或 3066 固定路径
  │   3) 轮询 1100，按 task_id/target_id 关联
  ▼
SEER 原厂控制器（192.168.1.204:19206 任务 / 19204 状态）
  │ 原厂地图定位、路径、避障、停稳
  ▼
底盘
  └─▶ 状态回传：R2C observation.extensions.nav（JSON 字符串）
```

导航与 30 Hz 上身动作**解耦**：导航指令帧可以只带导航扩展；导航期间普通
动作帧继续控制臂/夹爪/腰/头。`SeerNavClient` 在独立线程中做阻塞 TCP 请求，
避免 1 s 级网络超时卡住动作控制线程。

## 4. R2C 字段契约（摘要）

下发（action.extensions，均为 STRING 标量）：

| 字段 | 含义 |
|---|---|
| `nav_goal` | 单站站点名，如 `LM1` |
| `nav_route` | 多点固定路径，JSON 数组字符串，如 `["LM4","LM7","LM1"]`；给出时优先于 `nav_goal` |
| `nav_command` | 可选：`cancel` / `pause` / `resume`，分别对应 3003/3001/3002 |

- **goal_id = action 帧的 `timestamp`**；同一 chunk 的每一步 timestamp 相同，
  适配器按 goal_id 幂等去重。
- 只有导航指令帧携带上述扩展；普通动作帧不带，避免每帧抢占。
- 新目标到达时，若已有在途任务：先 3003 取消，等待停车/终态（上限 2 s），
  再预检并下发；超时则拒绝新目标并回报失败。

回传（observation.extensions.nav，STRING 标量，JSON）：

```json
{
  "goal_id": 1765000000000,
  "task_id": "…",
  "target": "LM1",
  "route": null,
  "state": "running",
  "task_status": 1,
  "current_station": "LM4",
  "arrived": false,
  "confidence": 0.988,
  "position_error_m": 0.0,
  "yaw_error_rad": 0.0,
  "error": null,
  "updated_at": "2026-12-08T19:27:49+08:00"
}
```

`state`: `unknown` / `idle` / `precheck` / `dispatching` / `running` /
`paused` / `completed` / `failed` / `canceled` / `rejected`。

到站判定（适配器计算，云端可复核）：任务与 `task_id`/`target_id` 匹配、
`task_status=success`、`current_station=target`、`is_stop=true`、速度接近 0、
位置/朝向误差在容差内、`confidence >= min_confidence`。

## 5. 安全设计

- **execute 门**：`nav.execute` 默认 `false`；为 false 时只允许 1100/1301 等
  只读查询，3051/3066/3001/3002/3003 一律拒绝。现场确认后显式改为 `true`。
- **控制权**：预检 1060；`locked=true` 且 owner 不是允许值时拒绝。
- **地图与定位**：校验 `current_map`；配置了 `map_md5` 时严格比对
  1100 的 `current_map_md5`，不一致直接拒绝（先核对地图版本）；校验
  `confidence`、`emergency=false`、`blocked=false`、`errors/fatals` 为空。
- **空闲与停稳**：启动前要求 `task_status` 为空闲/成功/取消且 `is_stop=true`、
  速度接近 0；多点路线还要求 `current_station == route[0]`。
- **回执不确定不重发**：发送前记录 `task_id`；请求异常时状态置
  `unknown`，由云端/操作员用 1100 核对原任务。
- **断开/停止**：R2C 断开时向 SEER 发 3003 取消在途任务；不自动重试运动指令。
- **与遥操互斥**：导航只走 SEER，不能与 `base_vel` 速度帧同时使用；配置中
  建议在 SEER 站点关闭 `chassis` 速度通道，或由现场约定运动 owner。

## 6. 落地步骤

1. 新增 `linglong_robot/seer_nav.py`：协议帧、3051/3066/1100/1060/1301、
   预检、任务关联、状态快照、取消/暂停/恢复。
2. `linglong_adapter.py`：`nav` 配置、独立线程生命周期、`send_action`
   处理 `nav_goal`/`nav_route`/`nav_command`、观测增加 `extensions.nav`。
3. 配置：`examples/linglong/config/robot_config.yaml` 增加 `nav` 段和
   `r2c_to_device` / `device_to_r2c` 映射；`execute` 默认 `false`。
4. 云端示例：`cloud_adapter.py` 增加 `--control-mode nav`、
   `--nav-station` / `--nav-route`，只发一次导航指令帧并打印状态。
5. 测试：协议帧/回包校验、3051/3066 载荷、状态映射、预检拒绝、
   `execute=false` 拒绝、适配器动作拆分；真机只做只读 1100/1301 验证。

## 7. 验证边界

- 本期可验证：1100/1060/1301 只读、3051/3066 请求构造、状态解析、
  配置映射、单元测试。
- **未验证**：真实底盘运动、到站精度、3066 多点、LM14、地图 MD5 口径；
  这些需要现场确认并在 `execute=true` 下单独验收。

## 8. 参考

- `guodi-retail-upper/current/src/guodi_eval/navigation/seer_task.py`
- `guodi-retail-upper/current/docs/RETAIL_RUNTIME.md` 第 87–91 行
- `RETAIL_HANDOFF.md` 第 3、4 节
- 现场只读探测：1100 当前站点 `LM4`，地图 `20261110094929257`，
  1060 `locked=false`，1301 返回 `LM1`–`LM13`。