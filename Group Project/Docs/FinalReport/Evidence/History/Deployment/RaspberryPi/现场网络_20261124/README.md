# 现场网络：树莓派自己开 AP

2026-11-24 新增。用途：现场测试不再依赖 iPhone 热点（热点侧会 `ASSOC-REJECT status_code=16`，且 2.4 GHz 拥塞时 RTT 100–500 ms、吞吐约 2 Mbps）。

链路：`Mac  ──WiFi──>  树莓派 AP (dase7503-pi)  ──>  Pi 上的 ROS/Nav2`。
默认 AP 地址 `10.42.0.1`（NetworkManager shared），SSID `dase7503-pi`，密码 `dase7503pi`。

## 前置

- NetworkManager 的共享模式需要 `dnsmasq-base`；脚本会自动安装（首次需要联网）。
- 板载 `wlan0`（brcmfmac）建议用 **5 GHz**（`band a`）；USB 网卡 `wlxe89c255da5f5`（ASUS 802.11ac / rtw_8822bu）不一定支持 AP 模式，仅作备选。

## 台架联调（保留热点与上网）

USB 网卡开 AP，`wlan0` 继续连手机热点：

```bash
sudo bash /home/ray/field_ap.sh start wlxe89c255da5f5 bg
```

Mac 连接 Wi-Fi `dase7503-pi` / 密码 `dase7503pi`，然后：

```bash
ssh -i "/Users/dylanli/Education/HKU/Courses/DASE 7503/Environment/raspberry-pi/.ssh/dase7503_pi_ed25519" \
    -o IdentitiesOnly=yes -o HostKeyAlias=10.12.194.1 ray@10.42.0.1
```

## 现场模式（推荐，板载 5 GHz）

`wlan0` 会离开热点、改开 AP，SSH 会断开，属正常：

```bash
sudo systemd-run --unit=dase7503-ap --collect bash /home/ray/field_ap.sh start wlan0 a
```

Mac 连 `dase7503-pi` 后访问 `10.42.0.1`。若 5 GHz 起不来，脚本会自动回退 `band bg channel 11`。

## 设为开机默认 AP（以后固定这样用）

在 Pi 终端执行一次：

```bash
sudo bash /home/ray/field_ap.sh enable
```

之后每次开机 Pi 都会自动开 `dase7503-pi`（`autoconnect=yes`、优先级 300），手机热点配置 `DylanLI-onboard` 改为不自动连接，不会再抢占。
需要临时上网 / `apt` 更新时切回热点，用完再切回来：

```bash
sudo bash /home/ray/field_ap.sh disable   # 切回 DylanLI 热点（有互联网）
sudo bash /home/ray/field_ap.sh enable    # 再切回默认 AP
```

`status` 会同时打印 AP 和热点的开机默认状态。

## 关闭 / 恢复热点

在 Pi 本地终端（或通过 `systemd-run`）执行，避免断线把脚本一起杀掉：

```bash
sudo systemd-run --unit=dase7503-ap-stop --collect bash /home/ray/field_ap.sh stop wlan0
```

或者直接重启 Pi：AP 配置 `autoconnect=no`，重启后会自动回到 `DylanLI-onboard` 热点。
USB 直连 `10.12.194.1` 始终是最后的维护通道。

## Mac 侧：互联网与 Pi 局域网分开（重要）

Pi 的 AP 是纯局域网，没有互联网；而 DSH 等工具需要上网。Mac 同时使用两条链路：

- `en0`（Wi-Fi）→ `dase7503-pi` AP，访问树莓派 `10.42.0.1`；
- `iPhone USB`（en8）→ 个人热点 USB 共享，作为默认路由上网；
- 系统设置 → 网络 →「设定服务顺序」里把 **iPhone USB 排在 Wi-Fi 前面**。

2026-11-24 22:00 实测：服务顺序为 `iPhone USB(1) > RNDIS/Ethernet Gadget(2) > Thunderbolt Bridge(3) > Wi-Fi(4)`，`route` 默认走 `172.20.10.1 / en8`，`curl https://www.hku.hk` 正常。

## 验收

- Mac 上 `ping 10.42.0.1`：无丢包；
- SSH 登录成功，`nmcli device status` 里 AP 连接为 activated；
- `scp` 20 MB 文件应明显快于热点的 ~2 Mbps。

2026-11-24 22:01 实测（板载 5 GHz AP，`dase7503-ap`，ch36 / 5180 MHz，WPA2）：

| 项目 | 手机热点（2.4 GHz ch6） | Pi AP（5 GHz ch36） |
|---|---|---|
| Mac↔Pi RTT | 100–500 ms | 3.8–76 ms，平均约 15 ms |
| 丢包 | 0% | 0% |
| 20 MB SSH 传输 | 105 s（约 1.9 Mbps） | 9.5 s（约 17 Mbps） |

AP 连接配置为 `autoconnect=no`：Pi 重启后不会自动开 AP，而是回到 `DylanLI-onboard` 热点；现场重启后需重新执行 `field_ap.sh start`。

## 2026-11-24 22:10 开机自动 AP 验证通过

- Pi 于 22:09 重启，NetworkManager 日志出现 `policy: auto-activating connection 'dase7503-ap'`，开机后自动进入 AP，无需人工操作；
- `dase7503-ap`：`autoconnect=yes`、优先级 300；`DylanLI-onboard`：`autoconnect=no`（不再抢连热点）；
- Mac：`en0=10.42.0.138`（连 AP），`en8=172.20.10.3`（iPhone USB 共享），默认路由 `172.20.10.1/en8`，上网正常；
- Mac→Pi：5 个包 0 丢包，RTT 8.9–10.3 ms（stddev 0.5 ms）；
- Pi：`wlan0=10.42.0.1/24`，`throttled=0x0`，41.7 °C。

注意：Mac 重启/换网后可能先自动回到 `eduroam`，需要手动点回 `dase7503-pi`；把 eduroam 的「自动加入」关掉可以让 Mac 直接连 Pi AP。
