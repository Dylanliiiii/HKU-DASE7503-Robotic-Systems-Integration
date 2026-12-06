#!/usr/bin/env bash
# Run on the Pi. prepare starts disabled hardware; run is the explicit motion command.
set -eo pipefail
repo=$(cd -- "$(dirname -- "$0")/.." && pwd)
self="$repo/scripts/field_test.sh"
field_install=${DASE_FIELD_INSTALL:-"$HOME/dase7503_operator/install"}
source /opt/ros/jazzy/setup.bash
source "$HOME/camera_ws/install/local_setup.bash"
source "$HOME/dase7503_lab_20261124/install/setup.bash"
source "$HOME/dase7503_ms200_check/install/local_setup.bash"
if [[ ! -f "$field_install/setup.bash" ]]; then
  echo "尚未安装新版本，请先运行 scripts/install_field_test.sh。" >&2
  exit 1
fi
source "$field_install/local_setup.bash"
export ROS_DOMAIN_ID=75 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST OPENBLAS_NUM_THREADS=1
runtime="$repo/tools/field_test/runtime.py"
mode_file="$HOME/dase7503_data/field_operator/stack_mode"
mode=d
[[ "${1:-}" == *-full ]] && mode=full
case "${1:-help}" in
  prepare|prepare-full)
    if systemctl --user is-active --quiet dase7503-field-run.service; then
      echo '测试仍在运行；先执行 stop。' >&2; exit 1
    fi
    if systemctl --user is-active --quiet dase7503-field-stack.service; then
      if [[ -f "$mode_file" && "$(cat "$mode_file")" == "$mode" ]]; then
        echo "传感器与导航已启动，模式 $mode。"; exit 0
      fi
      systemctl --user stop dase7503-field-stack.service
    fi
    systemctl --user stop dase7503-queue-prep.service dase7503-navigation-standby.service 2>/dev/null || true
    systemd-run --user --collect --unit=dase7503-field-stack \
      --property=KillSignal=SIGINT --property=TimeoutStopSec=15 \
      --setenv=DASE_SPEED_PROFILE="${DASE_SPEED_PROFILE:-commissioning}" \
      /bin/bash "$self" _stack "$mode"
    mkdir -p "$(dirname "$mode_file")"
    printf '%s\n' "$mode" > "$mode_file"
    echo "已启动准备服务，模式 $mode，底盘停用。放到起点后执行对应的 run 或 run-full。"
    ;;
  run|run-full)
    systemctl --user is-active --quiet dase7503-field-stack.service || {
      echo '请先执行 prepare。' >&2; exit 1;
    }
    if [[ ! -f "$mode_file" || "$(cat "$mode_file")" != "$mode" ]]; then
      echo "当前导航地图模式不同，请先执行 prepare（D 架）或 prepare-full（四架搬运）。" >&2; exit 1
    fi
    # The foreground terminal owns the run; Ctrl-C also stops the service group.
    trap 'systemctl --user stop dase7503-field-run.service 2>/dev/null || true; python3 "$runtime" stop || true' EXIT
    trap 'exit 130' INT
    trap 'exit 143' TERM
    trap 'exit 129' HUP
    systemd-run --user --wait --pipe --collect --unit=dase7503-field-run \
      --property=KillSignal=SIGINT --property=TimeoutStopSec=10 \
      /bin/bash "$self" _run "$mode"
    ;;
  stop)
    systemctl --user stop dase7503-field-run.service 2>/dev/null || true
    python3 "$runtime" stop
    ;;
  reset)
    python3 "$runtime" reset
    ;;
  status)
    systemctl --user --no-pager status dase7503-field-stack.service dase7503-field-run.service || true
    journalctl --user -u dase7503-field-stack.service -n 15 --no-pager
    ;;
  shutdown)
    /bin/bash "$self" stop
    systemctl --user stop dase7503-field-stack.service
    ;;
  _stack) exec python3 -u "$runtime" stack --mode "${2:-d}" ;;
  _run) exec python3 -u "$runtime" run --mode "${2:-d}" ;;
  *) echo "用法: $0 prepare | run | prepare-full | run-full | stop | status | reset | shutdown" ;;
esac
