# 遥操端部署到机器人（linglong）——用户级 systemd 自启

本目录提供在机器人主机（Linux，如 "linglong"）上部署遥操操作端（`cloudrobo r2c teleop gateway`）的脚本与说明。
目标形态：**用户级 systemd 服务**（`systemctl --user`），开机自启（需 `loginctl enable-linger`），
且**等待机器人端 `r2c client` 就绪后再启动遥操**。

## 前置条件（在机器人主机上）

- Linux + systemd（用户级服务）；Python ≥ 3.10 与 `python3-venv`；
- 机器人端 `r2c client` 已按原方式部署/启动（遥操端只依赖它发布的 `state/current` 与接收 `teleop/actions`）；
- 平台签发的 **bundle 凭据包**（遥操端专用凭证）已放到机器人主机（本脚本不生成 bundle，只生成 HTTPS 自签证书）；
- 能 pip 安装 `hw-cloudrobo-r2c[teleop]`（内网/离线环境可用 `--package <whl>` 指定本地 wheel）。

## 一键部署

```bash
# 在机器人主机上，以登录用户运行（示例路径按实际调整）
./install.sh --bundle /home/<user>/teleop_bundle --port 8000
# 可选：--client-unit cloudrobo-client.service（若 r2c client 也是用户级 systemd 服务）
```

脚本会：

1. 在 `~/cloudrobo-teleop/venv` 创建虚拟环境并安装 `hw-cloudrobo-r2c[teleop]`；
2. 准备 `teleop-operator.yaml` 默认配置（不覆盖已有配置）；
3. 生成 HTTPS 自签证书到 `~/cloudrobo-teleop/tls/`（WebXR secure context；`cert --all-local-ips`）；
4. 安装 `~/.config/systemd/user/teleop-gateway.service`：
   - `ExecStartPre` 运行 `bin/wait_for_client.py`：等待 `r2c client` 进程出现或 7447 端口可连（最长 120s，超时仅告警后继续）；
   - 启动 `cloudrobo r2c teleop gateway --config … --port 8000 --ssl-cert … --ssl-key … [--bundle …]`；
   - `Restart=on-failure`；
5. `systemctl --user enable`（不开机自启，需下一步 linger）。

**开机自启**（用户级服务需要 linger，否则登录会话结束即停止）：

```bash
loginctl enable-linger "$USER"
sudo systemctl enable --now "user@$(id -u).service"   # 一般系统已自动处理；若未处理再执行
```

启动/查看：

```bash
systemctl --user start teleop-gateway.service
systemctl --user status teleop-gateway.service
journalctl --user -u teleop-gateway.service -f
```

## 证书配置（见《R2C 遥操证书区分与使用说明》）

- **bundle**（连云 mTLS 身份）：遥操端专用凭据包，放 `~/teleop_bundle`（目录或 zip），由 `--bundle` 使用；
- **HTTPS 自签证书**（浏览器安全访问）：脚本生成在 `~/cloudrobo-teleop/tls/`，由 `--ssl-cert/--ssl-key` 使用；
- 两者不要混放（`bundle/` vs `tls/`）。

## state/current 适配（linglong 示例）

遥操端从机器人 `state/current` 读取末端位姿作为相对控制基准。不同机器人发布格式不同：

```yaml
# linglong：末端位姿名 left_ee/right_ee，6 维 xyzrpy（ZYX 内旋欧拉角，弧度）
state_current:
  source: end_effector_poses
  effector_names: [left_ee, right_ee]
  format: euler
  euler_order: zyx
# 其他机器人若发布 7 维四元数位姿：format: quat（默认）
```

**注意**：`euler_order` 必须与机器人端 RPY 约定一致——linglong 的适配器
（`examples/linglong/robot/linglong_adapter.py::_pose7_to_xyzrpy`）输出的是
**ZYX 内旋 RPY**，因此配 `zyx`；按 `xyz` 解析会导致基准姿态错误（手柄增量
方向看上去与 .NET 版不一致）。

## 验证

1. `systemctl --user status teleop-gateway` 为 active；
2. 网关日志出现 `[gateway] https://localhost:8000 (static page + /ws)`；
3. 头显访问 `https://<robot-ip>:8000`（信任自签证书）→ HUD 状态位姿显示、会话可 start；
4. `cloudrobo r2c teleop bench`（在另一端或本机）可看到动作帧。

## 说明

- 若 `r2c client` 不是 systemd 服务、而是手动/其他方式启动：`wait_for_client.py` 仍会按进程检测等待；
  也可把 `--client-unit` 换成实际单元名，利用 systemd 的 `After=/Wants=` 强制顺序。
- 机器人端 client 启动较慢时，可调大 `ExecStartPre` 的 `--timeout`。`install.sh` 里默认 120s。