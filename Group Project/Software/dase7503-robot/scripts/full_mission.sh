#!/usr/bin/env bash
# Pi entry for ABCD only. Uses separate services/install; never stops the D task.
set -eo pipefail
repo=$(cd -- "$(dirname -- "$0")/.." && pwd)
self="$repo/scripts/full_mission.sh"
runtime="$repo/tools/full_mission/runtime.py"
full_workspace=${DASE_FULL_WORKSPACE:-"$HOME/dase7503_full_mission"}
full_install="$full_workspace/install"
settings="$HOME/dase7503_data/full_mission/stack_settings"
action=${1:-help}
case "$action" in
  status)
    systemctl --user --no-pager status dase7503-full-stack.service dase7503-full-run.service || true
    journalctl --user -u dase7503-full-stack.service -u dase7503-full-run.service -n 25 --no-pager
    exit 0 ;;
  help|-h|--help)
    echo "用法: $0 prepare | run | run-no-qr | resume-a-no-qr | stop | status | reset | shutdown"
    exit 0 ;;
  prepare|run|run-no-qr|resume-a-no-qr|stop|reset|shutdown|_stack|_run) ;;
  *) echo "未知操作: $action" >&2; exit 2 ;;
esac
source /opt/ros/jazzy/setup.bash
source "$HOME/dase7503_lab_20261124/install/setup.bash"
source "$HOME/camera_ws/install/local_setup.bash"
source "$HOME/dase7503_ms200_check/install/local_setup.bash"
if [[ ! -f "$full_install/setup.bash" ]]; then
  echo '尚未安装完整流程；先从 Mac 执行 full_mission_remote.py deploy。' >&2
  exit 1
fi
source "$full_install/local_setup.bash"
export ROS_DOMAIN_ID=75 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST OPENBLAS_NUM_THREADS=1

stop_full() {
  systemctl --user stop dase7503-full-run.service 2>/dev/null || true
  # All stacks use the same physical ROS endpoints. Do not call the D stack.
  if systemctl --user is-active --quiet dase7503-full-stack.service; then
    python3 "$runtime" stop
  fi
}

case "$action" in
  prepare)
    if systemctl --user is-active --quiet dase7503-full-run.service; then
      echo '完整流程正在运行。' >&2; exit 1
    fi
    if systemctl --user is-active --quiet dase7503-full-stack.service; then
      echo '完整流程的传感器与导航已启动。'; exit 0
    fi
    for unit in dase7503-field-stack dase7503-field-run dase7503-queue-prep dase7503-navigation-standby; do
      if systemctl --user is-active --quiet "$unit.service"; then
        echo "现有程序 $unit 正在使用小车；请先退出它，再启动完整流程。" >&2
        exit 1
      fi
    done
    mkdir -p "$(dirname "$settings")"
    printf '%s\n%s\n' "${DASE_SPEED_PROFILE:-commissioning}" "${DASE_CAMERA_ORIENTATION:-180}" > "$settings"
    systemd-run --user --collect --unit=dase7503-full-stack \
      --property=KillSignal=SIGINT --property=TimeoutStopSec=15 \
      --setenv=DASE_FULL_WORKSPACE="$full_workspace" \
      --setenv=DASE_SPEED_PROFILE="${DASE_SPEED_PROFILE:-commissioning}" \
      --setenv=DASE_CAMERA_ORIENTATION="${DASE_CAMERA_ORIENTATION:-180}" \
      /bin/bash "$self" _stack
    echo '完整流程准备服务已启动，底盘停用。放到 START 后执行 run；status 可查看启动结果。'
    ;;
  run|run-no-qr|resume-a-no-qr)
    systemctl --user is-active --quiet dase7503-full-stack.service || {
      echo '请先执行 prepare。' >&2; exit 1;
    }
    if systemctl --user is-active --quiet dase7503-full-run.service; then
      echo '完整流程已经在运行。' >&2; exit 1
    fi
    if [[ ! -f "$settings" ]]; then
      echo '找不到本次 prepare 的速度配置；请 shutdown 后重新 prepare。' >&2; exit 1
    fi
    run_profile=$(sed -n '1p' "$settings")
    run_motion_profile=${DASE_MOTION_PROFILE:-efficient}
    case "$run_motion_profile" in
      baseline|efficient) ;;
      *) echo '未知短动作控制档；必须为 baseline 或 efficient。' >&2; exit 2 ;;
    esac
    trap 'stop_full || true' EXIT
    trap 'exit 130' INT
    trap 'exit 143' TERM
    trap 'exit 129' HUP
    systemd-run --user --wait --pipe --collect --unit=dase7503-full-run \
      --property=KillSignal=SIGINT --property=TimeoutStopSec=10 \
      --setenv=DASE_SPEED_PROFILE="$run_profile" \
      --setenv=DASE_MOTION_PROFILE="$run_motion_profile" \
      --setenv=DASE_FULL_WORKSPACE="$full_workspace" \
      /bin/bash "$self" _run "$action"
    ;;
  stop) stop_full ;;
  reset)
    systemctl --user is-active --quiet dase7503-full-stack.service || {
      echo '完整流程未启动，没有向其他程序发送 reset。' >&2; exit 1;
    }
    python3 "$runtime" reset
    ;;
  shutdown)
    stop_full
    systemctl --user stop dase7503-full-stack.service
    ;;
  _stack) exec python3 -u "$runtime" stack ;;
  _run)
    case "${2:-run}" in
      run) exec python3 -u "$runtime" run ;;
      run-no-qr) exec python3 -u "$runtime" run --skip-qr ;;
      resume-a-no-qr) exec python3 -u "$runtime" run --resume-rack A --skip-qr ;;
      *) echo "未知内部运行模式: $2" >&2; exit 2 ;;
    esac
    ;;
esac
