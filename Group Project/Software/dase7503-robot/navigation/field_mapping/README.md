# 实车雷达与手动建图

本次在树莓派的 ROS 2 Jazzy 中启动 MS200、四轮轮速里程计、SLAM Toolbox 与 Foxglove。流程只读扫描和轮速；小车由组员通过 [键盘遥控](../../tools/keyboard_teleop/README.md) 驾驶。

## 雷达

MS200 通过独立 USB 串口转接板接树莓派，230400 波特率。用 `ls -l /dev/serial/by-id/` 区分雷达和负责底盘的 CP210x。将路径填到下面的 `LIDAR_PORT`。在 Raspberry Pi 上，从本仓库根目录构建经过实物测试的驱动：

```bash
mkdir -p ~/oradar_ws/src
git clone https://github.com/enricopisanu/oradar_lidar.git ~/oradar_ws/src/oradar_lidar
git -C ~/oradar_ws/src/oradar_lidar checkout 283534db7e1308ae79c3e30dbc66d1f897f68c98
git -C ~/oradar_ws/src/oradar_lidar apply "$PWD/navigation/field_mapping/ms200-jazzy.patch"
source /opt/ros/jazzy/setup.bash
(cd ~/oradar_ws && colcon build --packages-select oradar_lidar)
source ~/oradar_ws/install/setup.bash
export ROS_DOMAIN_ID=92 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 run oradar_lidar oradar_scan --ros-args -p "port_name:=$LIDAR_PORT" -p device_model:=MS200 -p baudrate:=230400 -p frame_id:=laser -p scan_topic:=/scan -p range_min:=0.03 -p range_max:=12.0
```

补丁启动原有的扫描发布循环，修正扫描耗时并在关闭串口前等接收线程退出。现场 /scan 约 10 Hz，约 450 点/圈。前置雷达相对轮轴中点是 x=0.1209 m、y=0、z=0.03875 m。用正前方和侧面的已知障碍核对实物方向与距离。

## 建图

在树莓派克隆本仓库，进入仓库根目录。分别开终端运行以下四个进程。每个终端均先执行 `source /opt/ros/jazzy/setup.bash`，并设置与雷达一致的 `ROS_DOMAIN_ID=92 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`。如果已经有同一对静态变换的发布者，沿用已有发布者。

```bash
ros2 run tf2_ros static_transform_publisher --x 0.1209 --y 0 --z 0.03875 --roll 0 --pitch 0 --yaw 0 --frame-id base_link --child-frame-id laser
python3 navigation/field_mapping/wheel_odometry.py
python3 navigation/field_mapping/mapping_scan.py
ros2 launch slam_toolbox online_async_launch.py autostart:=true use_lifecycle_manager:=false use_sim_time:=false slam_params_file:="$PWD/navigation/field_mapping/slam.yaml"
```

启动车端进程后，在电脑上用 `keyboard.py --host YOUR_PI --mapping`。保持车在起点静止，等里程计建立原点、出现 `/map` 再走场。里程计使用带树莓派接收时间的 `STATE` 轮速估算；反馈中断超过 250 ms 时停止发布，需重新从已知位置开始一轮。激光过滤固定为 450 个角度并跳过车体回波，/scan_mapping 供 SLAM 消费，/scan 保留给预览。

Foxglove 可在树莓派运行 `ros2 launch foxglove_bridge foxglove_bridge_launch.xml address:=127.0.0.1 port:=8765 capabilities:="[connectionGraph]"`。电脑用 `ssh -N -L 8765:127.0.0.1:8765 YOUR_PI`，浏览器连接 `ws://localhost:8765`。3D 面板先看 /scan（参考系 laser），建图时看 /map（参考系 map）。

停车后另开树莓派终端保存网格和位姿图。替换成这次试验的独立路径：

```bash
ros2 run nav2_map_server map_saver_cli -f field_walk_draft -t /map --fmt pgm --mode trinary
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '/absolute/path/field_walk_draft'}"
```

[第二圈实扫的地图草稿](maps/field_rescan_20261120_175620.yaml) 采用 2 cm 栅格。墙边仍有重影，部分货架腿漏点。轮速里程计需按实测直行与原地转向标定。该草稿供离线对照，运行时需显式选图；Nav2 的车速配置沿用主分支。
