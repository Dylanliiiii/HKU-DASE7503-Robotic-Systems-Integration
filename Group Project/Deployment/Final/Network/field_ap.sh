#!/bin/bash
# DASE7503 现场网络：树莓派自己开 AP，Mac 直连树莓派（不依赖手机热点）
# 常用:
#   sudo bash field_ap.sh enable    # 设为开机默认 AP，并立即切到 AP
#   sudo bash field_ap.sh disable   # 切回手机热点（临时上网/apt 更新）
#   sudo bash field_ap.sh start     # 只本次开 AP，不改开机默认
#   sudo bash field_ap.sh stop      # 只本次关 AP，不改开机默认
#   sudo bash field_ap.sh status
set -u

ACTION="${1:-status}"
IFACE="${2:-wlan0}"
BAND="${3:-a}"
SSID="dase7503-pi"
PASS="dase7503pi"
CON="dase7503-ap"
HOTSPOT_CON="DylanLI-onboard"

need_root() {
  if [ "$(id -u)" != "0" ]; then
    echo "请用 sudo 运行: sudo bash $0 $*" >&2
    exit 1
  fi
}
is_wifi_iface() { nmcli -t -f DEVICE,TYPE device 2>/dev/null | grep -qx "$IFACE:wifi"; }
has_conn() { nmcli -t -f NAME connection show 2>/dev/null | grep -qx "$1"; }
is_active_conn() { nmcli -t -f NAME connection show --active 2>/dev/null | grep -qx "$1"; }
ap_ip() { ip -4 -o addr show "$IFACE" 2>/dev/null | awk '{print $4}'; }

ensure_dnsmasq() {
  if ! command -v dnsmasq >/dev/null 2>&1; then
    echo "安装 dnsmasq-base ..."
    apt-get update -qq || true
    DEBIAN_FRONTEND=noninteractive apt-get install -y -qq dnsmasq-base || {
      echo "dnsmasq-base 安装失败；请先连上可上网的网络再试" >&2; exit 1; }
  fi
}

ensure_ap_profile() {
  if has_conn "$CON"; then return 0; fi
  local ch="36"; [ "$BAND" = "bg" ] && ch="11"
  nmcli device wifi hotspot ifname "$IFACE" con-name "$CON" \
    ssid "$SSID" password "$PASS" band "$BAND" channel "$ch" || return 1
  nmcli connection modify "$CON" connection.autoconnect no ipv4.method shared >/dev/null 2>&1 || true
}

activate_ap() {
  ensure_ap_profile || { echo "AP 配置创建失败：该网卡可能不支持 AP 模式或该频段。" >&2; exit 1; }
  if ! is_active_conn "$CON"; then
    nmcli connection up "$CON" || { echo "AP 启动失败。" >&2; exit 1; }
    sleep 2
  fi
  echo
  echo "AP 已启用。"
  echo "  SSID: $SSID"
  echo "  密码: $PASS"
  echo "  树莓派地址: $(ap_ip)"
  echo "  Mac 连接该 Wi-Fi 后: ssh ray@$(ap_ip | cut -d/ -f1)"
}

start() {
  need_root "$@"
  is_wifi_iface || { echo "错误: $IFACE 不是可用的 Wi-Fi 设备。" >&2; nmcli -t -f DEVICE,TYPE device | grep ':wifi' >&2; exit 1; }
  ensure_dnsmasq
  if [ "$IFACE" = "wlan0" ] && ! is_active_conn "$CON"; then
    nmcli device disconnect "$IFACE" >/dev/null 2>&1 || true
    sleep 2
  fi
  activate_ap
}

stop() {
  need_root "$@"
  nmcli connection down "$CON" >/dev/null 2>&1 || true
  if [ "$IFACE" = "wlan0" ]; then
    nmcli device wifi rescan >/dev/null 2>&1 || true
    sleep 2
    nmcli connection up "$HOTSPOT_CON" >/dev/null 2>&1 || \
      echo "热点未恢复：确认 iPhone 热点已开，再执行 nmcli connection up $HOTSPOT_CON"
  fi
  nmcli device status
}

enable() {
  need_root "$@"
  ensure_dnsmasq
  ensure_ap_profile || exit 1
  # 开机默认走 AP；热点不再自动抢连
  nmcli connection modify "$CON" connection.autoconnect yes connection.autoconnect-priority 300 ipv4.method shared
  if has_conn "$HOTSPOT_CON"; then
    nmcli connection modify "$HOTSPOT_CON" connection.autoconnect no
  fi
  if [ "$IFACE" = "wlan0" ] && ! is_active_conn "$CON"; then
    nmcli device disconnect "$IFACE" >/dev/null 2>&1 || true
    sleep 2
  fi
  activate_ap
  echo
  echo "已设为开机默认 AP。重启后仍是 AP；需要热点上网时执行:"
  echo "  sudo bash $0 disable"
}

disable() {
  need_root "$@"
  nmcli connection modify "$CON" connection.autoconnect no
  if has_conn "$HOTSPOT_CON"; then
    nmcli connection modify "$HOTSPOT_CON" connection.autoconnect yes connection.autoconnect-priority 250
  fi
  nmcli connection down "$CON" >/dev/null 2>&1 || true
  sleep 1
  nmcli device wifi rescan >/dev/null 2>&1 || true
  sleep 2
  if ! nmcli connection up "$HOTSPOT_CON" >/dev/null 2>&1; then
    echo "热点连接失败：请确认 iPhone 热点已打开，再执行 sudo nmcli connection up $HOTSPOT_CON" >&2
  fi
  if [ "$IFACE" = "wlan0" ]; then
    nmcli device disconnect "$IFACE" >/dev/null 2>&1 || true
    sleep 1
    nmcli connection up "$HOTSPOT_CON" >/dev/null 2>&1 || true
  fi
  nmcli device status
  echo "已切回热点模式；下次开热点时再执行: sudo bash $0 enable"
}

status() {
  echo "== 设备 =="; nmcli device status
  echo "== $IFACE =="; nmcli -f GENERAL.STATE,GENERAL.CONNECTION,IP4.ADDRESS,IP4.GATEWAY device show "$IFACE" 2>/dev/null || true
  echo "== 开机默认 =="
  for c in "$CON" "$HOTSPOT_CON"; do
    has_conn "$c" && nmcli -f connection.id,connection.autoconnect,connection.autoconnect-priority connection show "$c"
  done
  echo "== 地址 =="; ip -brief addr show "$IFACE" 2>/dev/null || true
}

case "$ACTION" in
  enable)  enable "$@" ;;
  disable) disable "$@" ;;
  start)   start "$@" ;;
  stop)    stop "$@" ;;
  status)  status ;;
  *) echo "用法: sudo bash $0 enable|disable|start|stop|status [iface] [band]" >&2; exit 2 ;;
esac
