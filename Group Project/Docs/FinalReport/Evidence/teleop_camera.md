# Camera Module 3 接入记录

硬件：Raspberry Pi 5、Camera Module 3 / IMX708，用户确认连接 CAM/DISP0。系统：Ubuntu 24.04 ARM64、ROS 2 Jazzy。

## 当前验收

2026-10-19：用户再次断电重新插接后，原自动检测配置成功发现 IMX708，内核读到相机模块 ID `0x0301`，驱动已绑定。libcamera 枚举到真实相机，实际采集成功；camera_ros 连续发布 30 帧 1280×720 图像，接收帧率约 10.01 FPS，ROS 编码 `bgr8`。测试画面已传回 Mac，本地 `captures/` 被 Git 排除。

此前手动 CAM0 诊断报芯片 ID 读取失败（error -5），重新插接后该错误消失。当前恢复 `camera_auto_detect=1`，无需固定传感器 overlay；备份为 `/boot/firmware/config.txt.before-camera0-20261019`。插拔排线前正常关机并断电。

## 独立软件环境

课程材料要求从源码构建 Raspberry Pi 分支 libcamera 和 camera_ros。工作区位于树莓派 `~/camera_ws/`，不包含在每次项目代码部署中。

源码版本：

- https://github.com/raspberrypi/libcamera ：`c682979b50695b93526adb1e66db33743484b63b`（0.7.2）。
- https://github.com/christianrauch/camera_ros ：`73bc59749f453cd2ddc5dc25f49a1dedf4415f13`（0.7.0）。
- libcamera 自动获取的 libpisp 版本由其源码锁定为 `v1.5.0`。

已安装 ROS 图像桥接、相机参数管理、图像查看，以及 Meson/Ninja 等构建依赖。初次构建只启用 Pi 5 的 `rpi/pisp` 后端和命令行 `cam` 工具；没有构建桌面预览、Python libcamera 绑定或 GStreamer 插件。

libcamera 和 camera_ros 已编译成功。camera_ros 原版本仍使用 libcamera 的旧 Span 接口；仓库保存了最小兼容补丁，将其换成等价的 C++20 `std::span` / `std::dynamic_extent`，编译保留严格警告检查。应用补丁（将路径替换为本仓库实际路径）：

```bash
git -C ~/camera_ws/src/camera_ros apply /path/to/dase7503-robot/patches/camera_ros-libcamera-0.7-std-span.patch
```

仅应用一次，针对上述固定源码版本；不要重复应用。第三方源码保持其原始 MIT 许可。

在树莓派上构建：

```bash
source /opt/ros/jazzy/setup.bash
cd ~/camera_ws
colcon build --packages-select libcamera --event-handlers console_direct+ \
  --meson-args -Dpipelines=rpi/pisp -Dipas=rpi/pisp -Dcam=enabled \
  -Dpycamera=disabled -Dgstreamer=disabled -Dtest=false \
  -Ddocumentation=disabled -Dqcam=disabled -Dlc-compliance=disabled -Dwerror=false
source install/setup.bash
colcon build --packages-select camera_ros --event-handlers console_direct+ \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DCMAKE_CXX_FLAGS=
source install/setup.bash
cam -l
```

日志在 `~/.cache/dase7503-setup/camera-diagnostics/`。当前项目后台服务仍仅运行模拟扫码。真实扫码单独启动，避免与模拟消息混用：

```bash
source /opt/ros/jazzy/setup.bash
source ~/camera_ws/install/setup.bash
source ~/.local/share/dase7503/current/source/ros_ws/install/setup.bash
export ROS_DOMAIN_ID=75 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch robot_bringup camera.launch.py orientation:=0
```

旋转角按安装方向选择。2026-11-24 当前装车方向使用 0：已取消旧安装方式的 180 度旋转，并验证原始与压缩画面正向；独立预览脚本也默认 0。自动对焦开启，1280×720、目标 20 FPS，WeChat QRCode 图像扫码最多 5 次/秒。查看 `/perception/qr` 获取结构化结果，`/perception/qr_status` 获取有图无二维码/失联状态。此入口会启动相机、扫码和只记录消息的接收示例，不控制执行器。已实拍识别 RACKA_4X6M，全部课程码的截图留存待完成。当前未做相机内参标定；文本解码已正常运行，后续若要估计距离或位姿需另行标定。

参考：[树莓派接线说明](https://www.raspberrypi.com/documentation/accessories/camera.html#install-a-raspberry-pi-camera)、[camera_ros 官方构建与排障说明](https://github.com/christianrauch/camera_ros)。

## Mac 浏览器实时预览

Foxglove 实车预览的独立配置见[实车布局说明](../tools/keyboard_teleop/foxglove/README.md#摄像头延迟设置2026-11-26)。
2026-11-26 已将设备端旧的 10 FPS/质量 95 改为 20 FPS/质量 50，并限制 Bridge 的发送队列；
扫码仍使用原始 1280×720 RGB 图像。以下 HTTP/MJPEG 网页预览入口保持自己的尺寸与质量设置。

在 Mac 的本仓库目录运行（Mac 只需要 Python 3 和已配置的 SSH）：

```bash
python3 scripts/preview.py
```

打开 http://127.0.0.1:8765 。终端保持运行，按 Ctrl-C 结束时自动关闭本次摄像头、扫码和预览进程；临时服务最长运行 2 小时。关闭网页本身不会关闭相机。异常退出后，可用 `ssh dase7503-pi 'systemctl --user stop dase7503-preview'` 停止设备侧预览。

页面左侧为 MJPEG 实时画面，右侧为 ROS 最近一次二维码结果及识别距今时间，可保存当前画面。相机或扫码话题超过 3 秒未更新时提示异常；页面无法联系服务器时覆盖旧画面。

预览缩小到 960×540、JPEG 质量 75。2026-10-19 将预览启动使用的相机目标帧率调为 20 FPS，移除预览端 120 毫秒的重复限速；网页一次实测为 17.4 FPS，启动期间曾为 11.4 FPS，实际值随负载变化。扫码仍使用原始 1280×720 图像。网页与扫码订阅同一个 camera_ros 图像源，不再独立打开相机。HTTP 服务仅监听树莓派回环地址，Mac 通过 SSH 本地端口转发查看，不向酒店局域网开放 HTTP 端口。

对比入口为 `python3 scripts/preview.py --compare`。两种算法轮流处理同一帧原图，最多每秒采样两次，预览独立更新。官方固定版本模型、校验清单和原始许可随 `camera_scan/models/` 安装。正常预览使用 WeChat 单路解码；只有显式添加 `--compare` 才运行旧版 OpenCV 对照。网页显示最近 30 帧的读码比例和耗时，可清零；用户正在测试，尚未保存带距离标注的正式比较结果。比例表示读出非空文本的帧数，不是经过人工标注的正确率。

预览脚本上传并直接启动本地 camera.launch.py 的临时副本，使重启预览时保留 20 FPS 设置；设备已部署版本不受此操作影响。本轮预览、截图和断流检查 3 项通过。

此工具上传临时诊断脚本到 `~/.cache/dase7503-preview/`，不替换部署版本；临时服务 `dase7503-preview.service` 与后台模拟服务分开。组员以后已有整车相机和扫码节点时，使用 `python3 scripts/preview.py --attach --domain <实际ROS域号>` 只启动查看器，避免重复启动相机。组员电脑需先配置各自 SSH 登录；更换电脑可用 `--host 用户名@设备地址`，本地端口冲突用 `--port 8766`。

HTTP、图像尺寸、断流与历史识别状态检查（树莓派上加载 ROS 和项目环境后）：`python3 scripts/test_preview.py`。该测试无需真实相机。实拍课程二维码及移动中的延迟/识别率仍需现场验收；此页面用于观察调试，没有小车控制功能。

## 默认解码器：WeChat QRCode

用户在实时页面比较后选择 WeChat QRCode，认为识别和耗时表现更好。此为现场使用反馈，尚未保存带距离标注的正式识别率数据。生产扫码节点 QrDecoder 默认使用 WeChat；旧 QRCodeDetector 仅保留在 scripts/qr_comparison.py 的诊断基线中。ROS 消息接口保持不变。

四个模型固定于 WeChatCV/opencv_3rdparty 提交 3487ef7cde71d93c6a01bb0b84aa0f22c6128f6b，共约 1 MB，随 ROS 包部署且无需运行时下载。模型来自官方发布，原始 LICENSE 和 SHA256 清单随包保留；缺模型时启动会报明确信息。依赖 Ubuntu 的 python3-opencv（包含 wechat_qrcode）。

## QR 数据落盘

`camera.launch.py` 会额外启动 `camera_scan` 的 `qr_logger` 节点，订阅 `/perception/qr`，把每次解码结果追加写入树莓派本地文件：

```
~/.local/share/dase7503/qr_log/observations.jsonl
```

每行一个 JSON 对象，包含 `timestamp`、`stamp`、`raw_text`、`valid`、`kind`、`rack`、`team_token`、`simulated`。文件位于用户主目录（SD 卡），满足项目要求 "store the decoded QR code data"。同一段文本默认 2 秒内重复出现会去重，可用参数 `dedup_seconds` 调整；`output_path` 可改写到其他路径。
