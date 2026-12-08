# R2C 导航下发设计方案（LingLong-H）

本文是导航接入的**设计说明**（对接契约见 `NAV_INTEGRATION.md`）。目标是在 R2C 通道上
支持「云端/其他端下发导航目标 → 设备端执行 → 状态反馈」，并给出方案选型与落地步骤。

## 1. 目标与约束

**目标**
- 云端/其他端能下发导航目标（地图坐标 x/y/yaw），并获得可追踪的执行状态；
- 与现有动作链路（30Hz actions）解耦，可并行（边走边动臂）；
- 复用设备端已有导航栈（guodi-nav2：ROS2 Humble + Nav2 + slam_toolbox），不重造规划器。

**约束**
- 导航是长任务，状态异步（数秒~数分钟），不能塞进 control chunk；
- 设备端物理输出默认关闭（velocity_bridge 需显式确认），且受 motion-owner 排他锁保护；
- 目标必须在当前地图（map 坐标系）内，且定位有效（LOCALIZED）才可执行；
- R2C 侧 dry_run 与导航无关，导航测试需单独确认物理桥 armed。

## 2. 方案对比

| 方案 | 描述 | 优点 | 缺点 | 结论 |
|---|---|---|---|---|
| A. action.extensions.nav_goal | 目标随 action 帧携带 | 复用现有 action 链路、零新 topic | 30Hz 重复携带、需"仅指令帧"约定、无任务状态闭环 | **采用**（主通道，见 §3） |
| B. 自定义 topic（nav/goal + nav/status） | 独立语义 topic | 语义清晰、状态闭环完整、可独立取消 | 需新增 proto/topic 与云端配合 | 备选/演进方向 |
| C. 直接调 nav 栈 HTTP（map_viewer 8767） | 适配器 HTTP 调用 | 零改动 nav 栈、快速验证 | 依赖 UI 服务、loopback+token、非长期契约 | 仅实现细节（可先用 HTTP 桥，再升级 ROS2 action） |
| D. r2c 自研规划 | 在 r2c 实现路径规划 | 无外部依赖 | 重复造轮子、缺 costmap/恢复行为 | 不采用 |

## 3. 选定架构（方案 A + 现有反馈通道）

```
云端/其他端
  │  actions（仅"导航指令帧"携带 extensions.nav_goal = [x, y, yaw]）
  ▼
r2c client（设备端适配器）
  │  1) goal_id = action.timestamp；幂等去重
  │  2) 有在途目标 → cancel 旧目标（等终态 ≤2s）→ 下发新目标
  │  3) 立即上报 RUNNING|goal_id=<new>
  ▼
guodi-nav2（Nav2 NavigateToPose / map_viewer HTTP）
  │  Nav2 规划 + 局部控制 + costmap + 恢复行为（BT：navigate_recovery.xml）
  ▼
velocity_bridge（gate + 150ms lease + motion-owner 锁）→ 控制器
  │
  └─▶ 反馈：localization_states（map_pose/status/confidence）
        云端按 goal 与 map_pose 距离判定到达
```

**数据契约**（详见 `NAV_INTEGRATION.md`）
- 下发：`actions.extensions.nav_goal`（FLOAT32[3] x/y/yaw），goal_id = 帧 timestamp；
- 反馈：`{pid}/{did}/state/localization_states`（LocalizationState），status 可附加
  `|goal_id=<id>`；正式建议扩展 proto（goal_id/nav_state/distance_remaining）。

## 4. 状态机（设备端适配器）

```
IDLE --(收到带 nav_goal 的帧)--> CANCELING(若有旧目标) --> RUNNING(active_goal=new)
RUNNING --(新目标帧)--> CANCELING --> RUNNING(new)
RUNNING --(成功/失败/取消)--> IDLE（上报终态 + goal_id）
任意状态 --(LOCALIZED 丢失)--> REJECT（拒绝新目标并上报失败）
```
规则：
- 同一 goal_id 重复帧忽略（幂等）；
- 旧目标迟到终态按 goal_id 丢弃；
- 取消期间停车（gate 关闭/零速）后才下发新目标。

## 5. 安全设计

- 速度上限由 nav 栈固定（0.2 m/s / 0.1745 rad/s），r2c 不可调；
- 物理输出桥默认关闭，需 `--execute` + 现场确认 + `motion-owner` 排他锁；
- 目标越界/未知区域交给 Nav2 planner 与 costmap 判定（不当作空闲格）；
- 与 VR 遥操/手控冲突时，motion-owner 锁持有方优先，导航不抢占；
- LOST/低置信度拒绝执行；R2C 侧记录目标与结果（便于审计）。

## 6. 落地步骤

1. 设备端适配器实现 `on_nav_goal`（从 action.extensions 解出 x/y/yaw + goal_id）；
2. 桥接 nav 栈：先用 map_viewer HTTP（127.0.0.1:8767，loopback+token）验证，
   再升级为 rclpy `NavigateToPose`（独立 ROS2 进程桥，避免 venv 依赖 rclpy）；
3. 反馈：`hardware.topics` 增加 `state/localization_states` 绑定（collector 读 nav 栈
   map_pose/status/confidence）；
4. 云端示例：cloud_adapter 增加 `--nav-goal x,y,yaw` 指令帧示例；
5. 现场联调：先 dry-run（不下发物理），确认 map_id/定位有效后开物理桥。

## 7. 待办 / 演进

- [ ] `LocalizationState` 扩展 `goal_id`/`nav_state`/`distance_remaining`（或新增
      `{pid}/{did}/nav/status` topic）以获得任务级闭环（取消/失败原因/进度）；
- [ ] 导航目标 proto 化（`NavGoal`），替代 extensions 裸数组（可读性与演进性更好）；
- [ ] 多目标队列/排队语义（当前"新目标抢占旧目标"）；
- [ ] 与云端任务编排（job/task）整合：把导航目标作为任务步骤之一。

## 8. 结论

导航下发采用 **actions.extensions.nav_goal（仅指令帧携带、goal_id=timestamp）+
localization_states 反馈** 的最小方案；设备端适配器负责「取消旧→激活新→立即反馈」
与状态过滤；导航执行完全复用 guodi-nav2（Nav2 + slam_toolbox + velocity_bridge 安全门控）。
该方案不改动 nav 栈，后续可平滑演进为独立 nav topic 与 protobuf 化。