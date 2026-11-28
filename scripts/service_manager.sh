#!/usr/bin/env bash
# 将 ROS 2 部署脚本安装并管理为 systemd 服务。
# 文件编码：UTF-8
set -Eeuo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
SERVICE_NAME="quadruped-deploy.service"
UNIT_PATH="/etc/systemd/system/$SERVICE_NAME"
UNIT_MARKER="# 由 service_manager.sh 自动管理,请勿手动修改！"
FORCE=0
POLICY_BACKEND=""
CONTROL_INPUT="physical"

if [[ -t 1 && -t 2 && -z "${NO_COLOR:-}" ]]; then
  COLOR_RESET=$'\033[0m'
  COLOR_INFO=$'\033[32m'
  COLOR_WARN=$'\033[33m'
  COLOR_ERROR=$'\033[31m'
else
  COLOR_RESET=''
  COLOR_INFO=''
  COLOR_WARN=''
  COLOR_ERROR=''
fi

log_info() {
  printf '%s[info]%s %s\n' "$COLOR_INFO" "$COLOR_RESET" "$*"
}

log_warn() {
  printf '%s[warn]%s %s\n' "$COLOR_WARN" "$COLOR_RESET" "$*" >&2
}

log_error() {
  printf '%s[error]%s %s\n' "$COLOR_ERROR" "$COLOR_RESET" "$*" >&2
}

usage() {
  cat <<EOF
用法：$0 [--force] <命令> [后端]
  或：$0 <命令> [后端] [--force]

命令：
  install -cpu|install cpu
             安装 CPU 推理部署服务，但不会启动服务
  install -npu|install npu
             安装 NPU 推理部署服务，但不会启动服务
  uninstall  停止、禁用并卸载部署服务
  status     检查服务安装、启用和运行状态
  start      启动已安装的部署服务
  stop       停止部署服务(通过 scripts/stop.sh)
  restart    重启部署服务

选项：
  --force    install 时强制接管并覆盖非本脚本管理的同名 unit/service；
             uninstall 时强制停止、禁用并删除同名服务配置。
             如果该服务正在运行，会先停止服务。
  --ble      install 时禁用实体手柄节点，使用 quadruped_ble 发布 /joy_msg
EOF
}

die() {
  log_error "$*"
  exit 1
}

as_root() {
  if (( EUID == 0 )); then
    "$@"
  elif command -v sudo >/dev/null 2>&1; then
    sudo "$@"
  else
    die "需要 root 权限，请使用 root 用户执行或安装 sudo。"
  fi
}

require_command() {
  command -v "$1" >/dev/null 2>&1 || die "找不到必要命令：$1"
}

is_managed_unit() {
  [[ -f "$UNIT_PATH" ]] && grep -Fqx "$UNIT_MARKER" "$UNIT_PATH"
}

service_fragment_path() {
  systemctl show "$SERVICE_NAME" --property=FragmentPath --value 2>/dev/null || true
}

has_existing_service() {
  local fragment_path
  [[ -e "$UNIT_PATH" ]] && return 0
  fragment_path="$(service_fragment_path)"
  [[ -n "$fragment_path" && "$fragment_path" != "[NotFound]" ]]
}

require_managed_unit() {
  [[ -f "$UNIT_PATH" ]] || die "服务尚未安装：$SERVICE_NAME"
  is_managed_unit || die "$UNIT_PATH 已存在，但不是由本脚本管理，拒绝修改。"
}

service_user() {
  printf '%s\n' "${SIM2REAL_SERVICE_USER:-${SUDO_USER:-$(id -un)}}"
}

validate_install_inputs() {
  require_command systemctl
  [[ -x "$SCRIPT_DIR/deploy.sh" ]] || die "deploy.sh 不存在或不可执行：$SCRIPT_DIR/deploy.sh"
  [[ -x "$SCRIPT_DIR/stop.sh" ]] || die "stop.sh 不存在或不可执行：$SCRIPT_DIR/stop.sh"
  [[ -f "$REPO_ROOT/install/setup.bash" ]] || die "缺少 $REPO_ROOT/install/setup.bash，请先构建工作区。"
  case "${POLICY_BACKEND,,}" in
    cpu|npu) POLICY_BACKEND="${POLICY_BACKEND,,}" ;;
    *) die "安装 systemd 服务时必须显式指定后端：install -cpu 或 install -npu。" ;;
  esac

  local user
  user="$(service_user)"
  id "$user" >/dev/null 2>&1 || die "服务运行用户不存在：$user"
  [[ -r "$REPO_ROOT" && -x "$REPO_ROOT" ]] || die "服务运行用户无法访问工作区：$REPO_ROOT"
}

write_unit() {
  local user="$1"
  local temp_unit
  temp_unit="$(mktemp)"
  trap 'rm -f "$temp_unit"' RETURN

  cat >"$temp_unit" <<EOF
$UNIT_MARKER
[Unit]
Description=四足机器人 ROS 2 部署服务
After=network-online.target
Wants=network-online.target

[Service]
Type=simple
User=$user
WorkingDirectory=$REPO_ROOT
ExecStart=$SCRIPT_DIR/deploy.sh $POLICY_BACKEND control_input:=$CONTROL_INPUT
ExecStop=$SCRIPT_DIR/stop.sh
KillSignal=SIGINT
KillMode=control-group
TimeoutStopSec=20s
SendSIGKILL=no
Restart=no

[Install]
WantedBy=multi-user.target
EOF

  as_root install -o root -g root -m 0644 "$temp_unit" "$UNIT_PATH"
  rm -f "$temp_unit"
  trap - RETURN
}

install_service() {
  validate_install_inputs
  if has_existing_service && ! is_managed_unit; then
    if (( ! FORCE )); then
      die "同名 unit/service 已存在，但不是由本脚本管理；如需强制接管，请使用 --force。"
    fi
    log_warn "检测到非本脚本管理的同名 unit/service，将执行强制接管。"
    if service_is_active; then
      log_warn "同名服务正在运行，先停止服务：$SERVICE_NAME"
      as_root systemctl stop "$SERVICE_NAME" || die "无法停止现有服务，未覆盖服务配置：$SERVICE_NAME"
      service_is_active && die "现有服务停止失败，未覆盖服务配置：$SERVICE_NAME"
    fi
  fi

  local user
  user="$(service_user)"
  write_unit "$user"
  as_root systemctl daemon-reload
  as_root systemctl enable "$SERVICE_NAME"

  log_info "服务安装成功：$SERVICE_NAME"
  log_info "服务已启用开机自启动，但尚未启动部署程序。"
  log_info "需要启动时执行：$0 start"
  printf '%s[info]%s %s %s\n' "$COLOR_INFO"  "$COLOR_WARN" "手动 ./scripts/deploy.sh 与 systemd 服务不能同时运行，请二选一。" "$COLOR_RESET"
}

service_is_active() {
  systemctl is-active --quiet "$SERVICE_NAME"
}

registered_policy_backend() {
  local exec_start
  exec_start="$(grep -E '^ExecStart=' "$UNIT_PATH" | head -n 1 || true)"
  if [[ "$exec_start" =~ deploy\.sh[[:space:]]+(cpu|npu)([[:space:]]|$) ]]; then
    printf '%s\n' "${BASH_REMATCH[1]}"
    return 0
  fi
  printf '%s\n' '未知'
}

stop_service() {
  require_managed_unit
  log_info "正在停止服务：$SERVICE_NAME"
  as_root systemctl stop "$SERVICE_NAME"
  if service_is_active; then
    die "$SERVICE_NAME 停止后仍处于运行状态，拒绝继续操作。"
  fi
  log_info "服务已停止：$SERVICE_NAME"
}

uninstall_service() {
  if [[ ! -f "$UNIT_PATH" ]]; then
    if (( FORCE )); then
      if has_existing_service; then
        die "同名服务的 unit 不在 $UNIT_PATH，拒绝删除外部系统 unit 文件。"
      fi
      log_warn "服务未安装：$SERVICE_NAME"
      return 0
    fi
    require_managed_unit
  elif ! is_managed_unit && (( ! FORCE )); then
    require_managed_unit
  elif ! is_managed_unit; then
    log_warn "检测到非本脚本管理的同名 unit，将执行强制卸载。"
  fi

  if service_is_active; then
    log_info "卸载前先停止服务：$SERVICE_NAME"
    as_root systemctl stop "$SERVICE_NAME" || die "服务停止失败，未删除服务配置：$SERVICE_NAME"
    service_is_active && die "服务仍处于运行状态，未删除服务配置：$SERVICE_NAME"
  fi

  as_root systemctl disable "$SERVICE_NAME" >/dev/null 2>&1 || true
  as_root rm -f "$UNIT_PATH"
  as_root systemctl daemon-reload
  log_info "服务卸载成功：$SERVICE_NAME"
}

status_service() {
  require_command systemctl
  if [[ ! -f "$UNIT_PATH" ]]; then
    log_warn "服务未安装：$SERVICE_NAME"
    return 1
  fi
  if ! is_managed_unit; then
    log_warn "服务已安装，但不是由本脚本管理：$UNIT_PATH"
    return 2
  fi

  local enabled active registered_backend
  enabled="$(systemctl is-enabled "$SERVICE_NAME" 2>/dev/null || true)"
  active="$(systemctl is-active "$SERVICE_NAME" 2>/dev/null || true)"
  registered_backend="$(registered_policy_backend)"
  log_info "服务已安装：$SERVICE_NAME"
  log_info "注册推理后端：$registered_backend"
  log_info "启用状态：${enabled:-未知}"
  log_info "运行状态：${active:-未知}"
  systemctl --no-pager --full status "$SERVICE_NAME" || true
}

start_service() {
  require_managed_unit
  as_root systemctl start "$SERVICE_NAME"
  log_info "服务启动成功：$SERVICE_NAME"
}

restart_service() {
  require_managed_unit
  as_root systemctl restart "$SERVICE_NAME"
  log_info "服务重启成功：$SERVICE_NAME"
}

main() {
  local command=''
  local argument
  for argument in "$@"; do
    case "$argument" in
      --force)
        FORCE=1
        ;;
      --ble)
        CONTROL_INPUT="ble"
        ;;
      -h|--help|help)
        usage
        return 0
        ;;
      install|uninstall|status|start|stop|restart)
        [[ -z "$command" ]] || { log_error "只能指定一个命令。"; usage >&2; exit 2; }
        command="$argument"
        ;;
      -cpu|cpu)
        [[ -z "$POLICY_BACKEND" ]] || { log_error "只能指定一个推理后端。"; usage >&2; exit 2; }
        POLICY_BACKEND="cpu"
        ;;
      -npu|npu)
        [[ -z "$POLICY_BACKEND" ]] || { log_error "只能指定一个推理后端。"; usage >&2; exit 2; }
        POLICY_BACKEND="npu"
        ;;
      *)
        log_error "未知参数或命令：$argument"
        usage >&2
        exit 2
        ;;
    esac
  done

  [[ -n "$command" ]] || { log_error "缺少命令。"; usage >&2; exit 2; }
  if [[ "$command" == install && -z "$POLICY_BACKEND" ]]; then
    log_error "install 必须显式指定后端：install -cpu 或 install -npu。"
    usage >&2
    exit 2
  fi
  if [[ "$command" != install && -n "$POLICY_BACKEND" ]]; then
    log_error "只有 install 命令可以指定推理后端。"
    usage >&2
    exit 2
  fi
  if [[ "$command" != install && "$CONTROL_INPUT" != physical ]]; then
    log_error "--ble 只能与 install 命令一起使用。"
    exit 2
  fi
  if (( FORCE )) && [[ "$command" != install && "$command" != uninstall ]]; then
    log_error "--force 只能与 install 或 uninstall 命令一起使用。"
    exit 2
  fi

  require_command systemctl
  case "$command" in
    install) install_service ;;
    uninstall) uninstall_service ;;
    status) status_service ;;
    start) start_service ;;
    stop) stop_service ;;
    restart) restart_service ;;
  esac
}

main "$@"
