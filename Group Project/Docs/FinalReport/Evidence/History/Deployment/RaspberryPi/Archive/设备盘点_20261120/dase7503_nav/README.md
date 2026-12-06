# DASE7503 第 5b 步：激光雷达定位与导航

这是给“第 5 步 b 项（control a robot's lidar for localisation and
navigation）”用的 Nav2 配置包。它不包含任何自己写的算法，只是把 ROS 2
Jazzy 的 slam_toolbox + AMCL + Nav2 用一套适合你们 30cm 小车的参数串起来。

## 前置条件（都要先跑通）

1. 树莓派上装好 Ubuntu 24.04 + ROS 2 Jazzy。
2. MS200 雷达驱动能发布 `/scan`，在 rviz2 里能看到点。
3. 底盘同学已经实现：订阅 `/cmd_vel`（geometry_msgs/Twist），发布
   `/odom`（nav_msgs/Odometry），并且 TF 里有 `odom -> base_link`。

依赖安装（缺什么补什么）：

```
sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox
```

## 编译

把这个文件夹拷进你的工作区，然后：

```
mkdir -p ~/dase7503_ws/src
cp -r dase7503_nav ~/dase7503_ws/src/
cd ~/dase7503_ws
rosdep install -i --from-path src --rosdistro jazzy -y
colcon build --symlink-install
source install/setup.bash
```

每次开新终端先 `source install/setup.bash`。

## 需要先改的三个地方

- `launch/navigation.launch.py` 和 `launch/slam.launch.py` 里的
  `laser_x / laser_y / laser_z`：雷达相对底盘中心(base_link)的实际安装位置。
- `config/nav2_params.yaml` 里的 `amcl.laser_max_range`、costmap 的
  `raytrace_max_range / obstacle_max_range`：改成 MS200 的真实量程。
- `config/mapper_params_online_async.yaml` 里的 `map_file_name` 和
  `max_laser_range`。

## 建图流程（SLAM）

```
ros2 launch dase7503_nav slam.launch.py
```

另开一个终端遥控小车绕场慢速走（用你们的遥控或手柄），扫完整场后保存地图：

```
ros2 run nav2_map_server map_saver_cli -f ~/dase7503_map
```

会生成 `dase7503_map.yaml` 和 `dase7503_map.pgm`，把它们拷进本包的
`map/` 目录并改名 `map.yaml` / `map.pgm`（或者启动时用 `map:=` 指定路径）。

## 定位 + 导航流程

```
ros2 launch dase7503_nav navigation.launch.py
```

在 rviz2 里：

1. 用 `2D Pose Estimate` 给出初始位姿（点在地图上正确位置、箭头朝机器人朝向）。
2. 等 AMCL 粒子收敛。
3. 用 `2D Goal Pose` 点一个目标点，看机器人自己走过去。

## 和队友的接口约定（不要随便改）

- 你发：`/cmd_vel`（geometry_msgs/Twist）
- 你收：`/odom`（nav_msgs/Odometry）
- TF：`map -> odom -> base_link -> laser`
- 帧名统一：`map`、`odom`、`base_link`、`laser`

检查 TF 链是否完整：

```
ros2 run tf2_tools view_frames
```

## 排错提示

- 如果某个节点报“找不到参数/插件”，先对比官方默认文件：
  `/opt/ros/jazzy/share/nav2_bringup/params/nav2_params.yaml`。
- 机器人原地发抖、到了目标还在微调：把 `xy_goal_tolerance` /
  `yaw_goal_tolerance` 调大一点。
- 总是撞墙：把 `inflation_radius` 调大、`max_vel_x` 调小，并确认
  `footprint` 和真车一致。
- 建议先在 Gazebo 里跑通“建图 → 存图 → AMCL → 点目标”整套流程，再上真机。
