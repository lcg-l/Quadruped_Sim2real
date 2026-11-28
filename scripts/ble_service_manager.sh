#!/usr/bin/env bash
# 安装和管理独立的四足机器人 BLE systemd 服务。
set -Eeuo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
SERVICE_NAME="quadruped-ble.service"
UNIT_PATH="/etc/systemd/system/$SERVICE_NAME"
UNIT_MARKER="# 由 ble_service_manager.sh 自动管理,请勿手动修改！"
DEPLOY_UNIT_PATH="/etc/systemd/system/quadruped-deploy.service"

usage() {
  printf '用法：%s install|uninstall|start|stop|restart|status\n' "$0"
}

as_root() {
  if (( EUID == 0 )); then
    "$@"
  else
    sudo "$@"
  fi
}

require_managed_unit() {
  [[ -f "$UNIT_PATH" ]] || { echo "ERROR: 服务尚未安装：$SERVICE_NAME" >&2; exit 1; }
  grep -Fqx "$UNIT_MARKER" "$UNIT_PATH" || {
    echo "ERROR: 拒绝修改非本脚本管理的服务：$UNIT_PATH" >&2
    exit 1
  }
}

install_service() {
  command -v openssl >/dev/null 2>&1 || { echo "ERROR: 缺少 openssl" >&2; exit 1; }
  [[ -x "$SCRIPT_DIR/ble_start.sh" ]] || { echo "ERROR: 缺少 ble_start.sh" >&2; exit 1; }
  [[ -f "$REPO_ROOT/install/setup.bash" ]] || {
    echo "ERROR: 请先构建工作区：$REPO_ROOT/install/setup.bash 不存在" >&2
    exit 1
  }
  if [[ -e "$UNIT_PATH" ]] && ! grep -Fqx "$UNIT_MARKER" "$UNIT_PATH"; then
    echo "ERROR: 同名服务已存在且不由本脚本管理：$UNIT_PATH" >&2
    exit 1
  fi
  [[ -f "$DEPLOY_UNIT_PATH" ]] || {
    echo "ERROR: 请先使用 ./scripts/service_manager.sh install -cpu|npu --ble 安装部署服务" >&2
    exit 1
  }
  grep -Eq '^ExecStart=.*deploy\.sh (cpu|npu) control_input:=ble$' "$DEPLOY_UNIT_PATH" || {
    echo "ERROR: quadruped-deploy.service 未配置 control_input:=ble" >&2
    exit 1
  }
  local temporary
  temporary="$(mktemp)"
  trap 'rm -f "$temporary"' RETURN
  cat >"$temporary" <<EOF
$UNIT_MARKER
[Unit]
Description=四足机器人小程序 BLE GATT 服务
After=bluetooth.service quadruped-deploy.service
Wants=bluetooth.service

[Service]
Type=simple
User=root
WorkingDirectory=$REPO_ROOT
ExecStart=$SCRIPT_DIR/ble_start.sh
KillSignal=SIGINT
TimeoutStopSec=10s
Restart=on-failure
RestartSec=3s

[Install]
WantedBy=multi-user.target
EOF
  as_root install -o root -g root -m 0644 "$temporary" "$UNIT_PATH"
  as_root install -d -o root -g root -m 0755 /var/lib/quadruped_ble
  if ! as_root test -f /var/lib/quadruped_ble/control_token; then
    local token_file
    token_file="$(mktemp)"
    openssl rand -hex 32 >"$token_file"
    as_root install -o root -g root -m 0600 "$token_file" /var/lib/quadruped_ble/control_token
    rm -f "$token_file"
  fi
  as_root systemctl daemon-reload
  as_root systemctl enable "$SERVICE_NAME"
  echo "[info] 服务已安装并启用，但尚未启动：$SERVICE_NAME"
  echo "[info] 小程序控制令牌仅 root 可读：/var/lib/quadruped_ble/control_token"
}

uninstall_service() {
  require_managed_unit
  as_root systemctl stop "$SERVICE_NAME" || true
  as_root systemctl disable "$SERVICE_NAME" || true
  as_root rm -f "$UNIT_PATH"
  as_root systemctl daemon-reload
  echo "[info] 服务已卸载：$SERVICE_NAME"
}

main() {
  case "${1:-}" in
    install) install_service ;;
    uninstall) uninstall_service ;;
    start|stop|restart)
      require_managed_unit
      as_root systemctl "$1" "$SERVICE_NAME"
      ;;
    status)
      require_managed_unit
      systemctl --no-pager --full status "$SERVICE_NAME"
      ;;
    *) usage; exit 2 ;;
  esac
}

main "$@"
