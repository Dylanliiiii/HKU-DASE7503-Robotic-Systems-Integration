# 手动遥控参数、开机自启与 Demo 流程

2026-11-26 遥控设置更新为平移 0.55 m/s、旋转 1.7 rad/s。沿用现车导航固件，固件只将偏航输入上限从 1600 提高到 1700 mrad/s；导航速度配置和升降逻辑未改。本轮验证为软件回归、固件读回和静态 PLAN 检查，实际地速待现场测试。

## 当前参数

| 项目 | 值 | 说明 |
|---|---|---|
| 平移 | **0.55 m/s**（550 mm/s） | 直行/横移，四轮目标各 550 |
| 旋转 | **1.7 rad/s**（1700 mrad/s） | 原地目标约 97°/s |
| 斜向合成 | 约 **0.549 m/s** | 45° 时每轴 388 mm/s，两个对角轮目标 776 mm/s |
| 单轮上限 | 1000 mm/s | 沿用现车导航固件 `MAX_WHEEL_MM_S` |
| 单轮加速度上限 | 900 mm/s² | 沿用现车导航固件 |
| 电机占空比上限 | 0.70 | 固件 `effort` 上限 |
| 遥控指令上限 | 550 mm/s / 1700 mrad/s | Mac/通用键盘窗口、Pi 桥 `valid_velocity` |
| 固件指令上限 | 700 mm/s / 1700 mrad/s | 保留导航已有平移上限 |
| 升降 | 2 秒输出后保持 | 1200 µs 抬升、2500 µs 下降 |
| 固件 | `DASE7503-PI-KEYS-5 READY`，SHA256 `b1897629…` | 基于已部署的 `a41ca516…` 导航固件，仅调整偏航上限 |

纯斜移已经能接近 0.55 m/s；斜移同时旋转时若任一轮超过 1000 mm/s，仍沿用固件按比例缩放四轮目标的行为。轮速目标不是实测地速。

本轮备份、固件源码与验证记录在 [遥控提速记录](../../../Deployment/RaspberryPi/遥控提速_20261126/)。现车固件源码来自 `full-mission-sim-map` 工作副本；本仓库旧 `firmware/chassis_lift` 不是本次刷写来源，不能直接用于覆盖现车。

## Pi 开机自启

系统服务（`systemctl`）：

- `dase7503-camera.service`：真实相机、`camera_scan` 图像扫码、`observation_monitor`；
- `dase7503-foxglove.service`：Foxglove WebSocket，`ws://10.42.0.1:8765`。

用户服务（`systemctl --user`）：

- `dase7503-qr-logger.service`：扫码结果追加到 `~/.local/share/dase7503/qr_log/observations.jsonl`；
- `teleop-display.service`：把键盘按键和“最近保存的二维码”发布成 `/teleop/*`、`/dashboard/qr_last`、`/dashboard/qr_saved`。

不自动启动：

- `camera-jpeg.service`：实验性的额外低带宽流，已 `disabled`，当前 Foxglove 用的是相机自带的 `/camera/image_raw/compressed`；
- `dase7503-robot.service`：仿真的旧入口，`disabled`。

网络：Pi 开机自动开 AP `dase7503-pi`（密码 `dase7503pi`），地址 `10.42.0.1`。

## Demo 使用遥控的流程

1. 电池充到 6.5 V 以上；低电量会掉线或欠压。
2. 小车和 Pi 上电，等约 40–60 秒；Mac 的 Wi-Fi 连 `dase7503-pi`，确认 `ping 10.42.0.1` 通。
3. 双击 `Environment/raspberry-pi/键盘遥控.command`，点「启用键盘」。
4. 方向：W/S 前后、A/D 横移、Q/E 原地转；升降：1 低位初始化、2 抬升、3 下降；4 停止升降输出、5 复位（仅在故障时用）。
5. Foxglove 连接 `ws://10.42.0.1:8765`，导入 `tools/keyboard_teleop/foxglove/DASE7503 实车手动台.json`；相机面板 topic 用 `/camera/image_raw/compressed`。
6. 扫描货架码后看 `/perception/qr`、`/dashboard/qr_last` 和「已保存」指示；落盘文件是 `~/.local/share/dase7503/qr_log/observations.jsonl`。

导航结束后切回遥控，先在 Pi 执行 `systemctl --user stop dase7503-full-stack.service` 释放串口。Type-C 直连时，Mac 启动脚本加 `--host 10.12.194.1`，Foxglove 也连接该地址。

### 重启后

相机、扫码、Foxglove、键位/扫码状态都会自启；只有 Mac 上的键盘窗口需要重新打开并点「启用键盘」，Foxglove 重新连接即可，布局不用重导。

### 排查

```bash
systemctl status dase7503-camera dase7503-foxglove --no-pager
systemctl --user status dase7503-qr-logger teleop-display --no-pager
tmux ls
```

`teleop-display` 没起来时可以手动：

```bash
bash ~/dase7503-keys-speed250/run_teleop_display.sh
```

`camera-jpeg` 不要启用，否则会和相机自带的压缩流抢同一个 `/camera/image_raw/compressed` 话题。

## 给导航的参考

- 本次只调整遥控输出及固件偏航上限，未改现车导航速度配置；
- 固件保留平移 700 mm/s、单轮 1000 mm/s、单轮加速度 900 mm/s² 和占空比 0.70；
- 0.55 m/s / 1.7 rad/s 已通过静态指令验证，本轮未进行实车行驶测试；
- 实际地速会随电量、负载和地面变化，以上是轮速目标，不是地面速度承诺。

## 已知问题

- `qr_logger` 去重仍是 2 秒，同一个码停留会每 2 秒重复写一条；建议改成 30–60 秒。
- 电池低于约 5 V 时 Pi/ESP32 会掉线，先充电。
- 升降被中断后，按 5 复位、1 初始化、2 重新抬升；若仍报 `output_start_failed`，说明 RMT 通道异常，需要重启 ESP32。
