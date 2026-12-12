#!/usr/bin/env bash
# Install the CloudRobo teleop operator gateway on a Linux robot host
# (e.g. "linglong") as a systemd *user* service that starts after the robot
# client is ready.
#
# Usage (run as the login user on the robot host):
#   ./install.sh [--bundle <zip|dir>] [--port 8000] [--package <whl|name>]
#                [--workdir ~/cloudrobo-teleop] [--client-unit <unit>]
#
# What it does:
#   1. creates a venv under <workdir>/venv and installs hw-cloudrobo-r2c[teleop]
#      (or the given wheel / package spec);
#   2. prepares <workdir>/{config,tls,logs} and a teleop-operator.yaml default;
#   3. generates a self-signed HTTPS certificate under tls/ (WebXR secure
#      context; the bundle credential package is separate and NOT generated here);
#   4. installs and enables the user-level systemd unit teleop-gateway.service
#      whose ExecStartPre waits for the robot client to be ready;
#   5. reminds you to enable linger so the service starts at boot:
#        loginctl enable-linger "$USER"
set -euo pipefail

WORKDIR="${HOME}/cloudrobo-teleop"
PORT="8000"
BUNDLE=""
PACKAGE="hw-cloudrobo-r2c[teleop]"
CLIENT_UNIT=""
VENV_PY="python3"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --bundle) BUNDLE="$2"; shift 2 ;;
    --port) PORT="$2"; shift 2 ;;
    --package) PACKAGE="$2"; shift 2 ;;
    --workdir) WORKDIR="$2"; shift 2 ;;
    --client-unit) CLIENT_UNIT="$2"; shift 2 ;;
    --venv-python) VENV_PY="$2"; shift 2 ;;
    -h|--help) sed -n '2,25p' "$0"; exit 0 ;;
    *) echo "unknown option: $1" >&2; exit 2 ;;
  esac
done

echo "[install] workdir: ${WORKDIR}"
mkdir -p "${WORKDIR}"/{config,tls,logs,bin}

# ── 1. venv + package ─────────────────────────────────────────────────────
if [[ ! -x "${WORKDIR}/venv/bin/python" ]]; then
  echo "[install] creating venv"
  "${VENV_PY}" -m venv "${WORKDIR}/venv"
fi
VENV="${WORKDIR}/venv"
"${VENV}/bin/pip" install --upgrade pip >/dev/null
echo "[install] installing ${PACKAGE}"
"${VENV}/bin/pip" install "${PACKAGE}"
# The teleop runtime also needs: numpy (models wrappers), cryptography
# (HTTPS cert helper), and protobuf >= the gencode of the built wheel.
"${VENV}/bin/pip" install --upgrade "protobuf>=7.36.2" numpy cryptography

# ── 2. operator config (do not overwrite an existing one) ────────────────
CONFIG="${WORKDIR}/teleop-operator.yaml"
if [[ ! -f "${CONFIG}" ]]; then
  cat > "${CONFIG}" <<'YAML'
# Teleop operator config — edit as needed.
zenoh:
  mode: client
  endpoints: ["tcp/127.0.0.1:7447"]
teleop:
  input:
    source: webxr          # VR device; use "mock" for headset-free tests
    params: {}
  actions_rate_hz: 20
gateway:
  http_host: 0.0.0.0
  http_port: 8000
YAML
  echo "[install] wrote default config: ${CONFIG}"
fi

# ── 3. HTTPS self-signed certificate (WebXR secure context) ──────────────
if [[ ! -f "${WORKDIR}/tls/server_cert.pem" || ! -f "${WORKDIR}/tls/server_key.pem" ]]; then
  echo "[install] generating HTTPS self-signed certificate under tls/"
  "${VENV}/bin/cloudrobo" r2c teleop cert --all-local-ips --out-dir "${WORKDIR}/tls"
fi

# ── 4. wait-for-client helper ────────────────────────────────────────────
cat > "${WORKDIR}/bin/wait_for_client.py" <<'PY'
#!/usr/bin/env python3
"""Wait until the robot r2c client looks ready (process or zenoh router)."""
import argparse
import os
import socket
import sys
import time


def r2c_client_running() -> bool:
    try:
        for pid in os.listdir("/proc"):
            if not pid.isdigit():
                continue
            try:
                with open(f"/proc/{pid}/cmdline", "rb") as f:
                    cmd = f.read().replace(b"\x00", b" ").decode("utf-8", "ignore")
            except OSError:
                continue
            if "cloudrobo" in cmd and "r2c" in cmd and "client" in cmd:
                return True
    except OSError:
        return False
    return False


def port_open(host: str, port: int) -> bool:
    try:
        with socket.create_connection((host, port), timeout=1.0):
            return True
    except OSError:
        return False


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--timeout", type=float, default=120.0)
    ap.add_argument("--interval", type=float, default=2.0)
    ap.add_argument("--endpoint-port", type=int, default=7447)
    args = ap.parse_args()
    deadline = time.monotonic() + args.timeout
    while time.monotonic() < deadline:
        if r2c_client_running() or port_open("127.0.0.1", args.endpoint_port):
            print("[wait] robot client looks ready", flush=True)
            return 0
        time.sleep(args.interval)
    print("[wait] robot client not detected before timeout; starting anyway", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
PY
chmod +x "${WORKDIR}/bin/wait_for_client.py"

# ── 5. systemd user unit ──────────────────────────────────────────────────
UNIT_DIR="${HOME}/.config/systemd/user"
mkdir -p "${UNIT_DIR}"
UNIT="${UNIT_DIR}/teleop-gateway.service"
BUNDLE_ARG=""
if [[ -n "${BUNDLE}" ]]; then
  BUNDLE_ARG="--bundle ${BUNDLE}"
fi
AFTER_LINE=""
if [[ -n "${CLIENT_UNIT}" ]]; then
  AFTER_LINE="After=${CLIENT_UNIT}
Wants=${CLIENT_UNIT}"
fi
cat > "${UNIT}" <<UNITEOF
[Unit]
Description=CloudRobo teleop operator gateway (WebXR HUD + Zenoh)
${AFTER_LINE}
StartLimitIntervalSec=0

[Service]
# ExecStartPre may wait up to 120 s for the r2c client; allow it.
TimeoutStartSec=infinity
Type=simple
WorkingDirectory=${WORKDIR}
Environment=PYTHONUNBUFFERED=1
ExecStartPre=${VENV}/bin/python ${WORKDIR}/bin/wait_for_client.py --timeout 120
ExecStart=${VENV}/bin/cloudrobo r2c teleop gateway --config ${WORKDIR}/teleop-operator.yaml --port ${PORT} --ssl-cert ${WORKDIR}/tls/server_cert.pem --ssl-key ${WORKDIR}/tls/server_key.pem ${BUNDLE_ARG}
Restart=on-failure
RestartSec=5

[Install]
WantedBy=default.target
UNITEOF
echo "[install] wrote systemd user unit: ${UNIT}"

systemctl --user daemon-reload
systemctl --user enable teleop-gateway.service
echo "[install] enabled. Start now:  systemctl --user start teleop-gateway.service"
echo "[install] at boot (user session):  loginctl enable-linger \"${USER}\""
echo "[install] status:  systemctl --user status teleop-gateway.service"
echo "[install] logs:    journalctl --user -u teleop-gateway.service -f"
echo "[install] HUD:     https://<robot-ip>:${PORT}/  (headset must trust the cert)"