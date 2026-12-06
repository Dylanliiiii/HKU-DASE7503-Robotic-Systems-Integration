# DASE7503 实车手动台（Foxglove 布局）

实车手动搬运时看相机和扫码保存状态；不包含会发布速度的 Teleop 按钮、升降 Publish 按钮，也不显示键盘按键。

## 使用

1. Pi 上的 `teleop-display.service` 已开机自启（键盘/扫码状态节点，domain 75）；如未运行：`bash ~/dase7503-keys-speed250/run_teleop_display.sh`。
2. Foxglove 连接 `ws://10.42.0.1:8765`（小车 Wi-Fi）；Type-C 直连时用 `ws://10.12.194.1:8765`。
3. 布局菜单 → Import layout → 选择 `DASE7503 实车手动台.json`。

## 面板

- **相机与扫码**：`/camera/image_raw/compressed` 相机画面（1280×720 JPEG，目标 20 FPS、质量 50）；`/perception/qr` 实时解码；`/dashboard/qr_last.data` 最近一条已落盘记录；`已保存` Indicator 在新记录写入 SD 卡后亮 3 秒。
- **原始状态**：`/teleop/keys.data` JSON（保留给调试，不用于显示键位）。

## 说明

- `已保存` Indicator 绑定 `/dashboard/qr_saved`：灰色=当前没有新保存，亮起=刚刚有新记录写入 SD 卡；记录内容看 `/dashboard/qr_last`。
- 扫码落盘文件：`~/.local/share/dase7503/qr_log/observations.jsonl`。
- 布局不发布任何速度或升降命令；真正的控制只在键盘窗口里。

## 实车导航台布局

`DASE7503 实车导航台.json` 与手动台使用**同一个连接** `ws://10.42.0.1:8765`，不需要第二个 Foxglove bridge。

- 3D 面板：固定跟随 `base_link`，显示 `/map`、`/scan`、`/plan`、`/local_costmap/costmap`；
- 右侧：`/mission/cmd_vel`、`/chassis/state`、`/amcl_pose`，以及 `/chassis/status` 诊断；
- 「相机与扫码」页沿用 `/camera/image_raw/compressed`、`/perception/qr` 和已保存记录。

导航栈没启动时 3D 面板会显示无数据，这是正常的；`field_remote.py prepare` 起来后话题才会出现。手动台和导航台是两个布局，用右上角布局菜单切换即可。

## 摄像头延迟设置（2026-11-26）

相机启动文件使用 `FrameDurationLimits: [50000, 50000]` 和 `jpeg_quality: 50`。
JPEG 质量只影响预览；扫码仍订阅 1280×720 原始 RGB 图像，扫码频率保持 5 Hz。
两套实车布局都关闭 `synchronize`，直接显示最新压缩帧。

Bridge 3.6.3 的配置在 [bridge.yaml](bridge.yaml)：发送队列从默认 1024 条缩到 8 条，
仅相机图像订阅使用 Best Effort，其余话题的 QoS 保持原策略。
启动时加载此文件，例如：

```bash
ros2 run foxglove_bridge foxglove_bridge --ros-args \
  --params-file "$HOME/.config/dase7503/foxglove/bridge.yaml"
```

树莓派的 `~/start_foxglove.sh` 已使用上述配置路径。
3.x 应调整 `message_backlog_size`；不能只改旧的 `send_buffer_limit`。
参数在启动时读取，见 [Foxglove Bridge 官方配置](https://github.com/foxglove/foxglove-sdk/blob/main/ros/src/foxglove_bridge/README.md#configuration)。

Type-C 实测为约 20 FPS；两路测量客户端和 Foxglove 同时查看时，采集到 Mac 收到图像
的中位延迟约 28 ms，95% 在 31 ms 内。该数字不含 Foxglove 绘制耗时，也不代表无线实测。
JPEG 码率随场景变化，本轮约 3.9–6.2 Mbps。模拟 8 Mbps 下行限速时为 20 FPS，
接收延迟中位数 69 ms、95% 在 75 ms 内；用户现场确认画面明显流畅、延迟降低。

只读复测工具需 Node.js 22 以上，无 npm 依赖：

```bash
node tools/keyboard_teleop/foxglove/measure_camera.mjs \
  --url ws://10.12.194.1:8765 --ssh ray@10.12.194.1 \
  --identity /path/to/your/ssh-key --seconds 20 --output camera-measurement.json
```

`--ssh` 校正电脑与 Pi 的时钟差；不提供时只报告帧率、码率和 Pi 内部延迟。
输出的 `camera_to_mac_ms` 仅代表接收时间。相机与电脑时钟可能相差数小时，不能直接相减。
程序只订阅图像，不发布控制命令。

本轮系统服务重启需要管理员认证，当前由临时用户服务
`dase7503-foxglove-session.service` 使用相同脚本提供画面；原系统服务仍开机启用。
临时服务不会跨重启保留，下一次开机由原系统服务加载新配置。
若要在本次开机内交回系统服务，先取得 sudo 认证，再停止临时服务并启动系统服务：

```bash
sudo -v && systemctl --user stop dase7503-foxglove-session.service && \
  sudo systemctl start dase7503-foxglove.service
```

Pi 上的原始启动脚本与相机配置备份在
`~/.local/share/dase7503/backups/foxglove-camera-20261126/`。
