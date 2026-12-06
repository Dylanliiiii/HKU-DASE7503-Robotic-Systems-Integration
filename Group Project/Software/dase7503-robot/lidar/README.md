# 雷达（MS200）部分

本目录记录 DASE7503 小组项目中“激光雷达定位与导航（任务 5b）”的雷达相关工作。

## 本地复查（2026-11-20 网络恢复后）

当时团队仓库 main 为 `7c64110ed20351c58bd0f8cb0e2a17dc38146ebb`。
下文所引用的 `YahboomTechnology/MS200Lidar` 地址再次返回 404，该来源当时未能确认；
本仓库没有该第三方驱动源码。

本地 `navigation/dase7503_nav` 的导航和建图 launch 已按当前新车仿真设置：
`base_link → laser` xyz = `(0.1209, 0, 0.03875)` m，rpy = `(0, 0, 0)`。
实车帧 `laser` 对应仿真 `scan_link` 的位置；`base_link` 是轮轴中点而非地面。
现有新车部署配置使用相同外参。本次仅修改本地文件，未部署或进行实物验证。

## 硬件

- 型号：MS200 LiDAR（Oradar / Yahboom）
- 连接：数据口用 USB-A 转 Type-C 线连树莓派 5；电源口给雷达电机供电，按官方接线图连接
- 官方资料：https://www.yahboom.net/study/MS200

## 驱动

当前实车启动和串口参数以[实验室联调说明](../docs/lab_mission.md)为准，使用 Pi 已构建的 `oradar_lidar`。下列链接与安装笔记保留为早期交接记录，不代表已在新环境验证可重新安装。

- 驱动包：`oradar_ros`（Yahboom 开源，本仓库按依赖引用，不提交第三方源码）
- 源码：https://github.com/YahboomTechnology/MS200Lidar

安装步骤（在树莓派或 Ubuntu + ROS2 的虚拟机里）：

```
# 1. 把 oradar_ros 放到工作区的 src/ 里（官方示例工作区名为 oradar_ws）
cd ~/oradar_ws
colcon build --symlink-install

# 2. 写环境变量
echo "source ~/oradar_ws/install/setup.bash --extend" >> ~/.bashrc

# 3. 装 udev 规则，然后重新插拔雷达
sudo cp oradar.rules /etc/udev/rules.d/
```

## 运行与验证

```
ros2 launch oradar_lidar ms200_scan_view.launch.py
```

另开终端验证：

```
ros2 topic list | grep scan
ros2 topic echo /scan
ros2 topic hz /scan
```

在 rviz2 里添加 LaserScan 显示，确认点云形状正常（是障碍/墙壁轮廓，不是乱点或镜像）。

## 约定（与导航、底盘保持一致）

- 雷达数据话题：`/scan`
- `frame_id`：`laser`
- TF：`base_link -> laser`（静态变换，由 `navigation/dase7503_nav` 的 launch 文件提供）
- 控制链路：Nav2 → `/navigation/cmd_vel_candidate` → 任务节点 → `/mission/cmd_vel` → v5 串口桥。
- 里程计：`wheel_odometry` 发布 `/odom` 和 `odom -> base_link`。

## 参数（实测值，待整车装好后回填）

- 最大量程：TODO
- 扫描频率：TODO
- 角度分辨率：TODO

## 常见问题

- 打不开串口：确认已执行 `sudo cp oradar.rules /etc/udev/rules.d/` 并重新插拔。
- 没数据：确认数据口接对、电源口供电正常。
- 官方教程按 Humble 编写，在 Jazzy 上 `oradar_ros` 一般可编译；如报错，记录到 issues 或联系助教。
