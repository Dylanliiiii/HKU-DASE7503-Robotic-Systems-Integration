# car2025 实车导航配置 — 2026-11-20

本包更新树莓派已有的 `~/dase7503_ws/src/dase7503_nav`，与新 CAD 和最新仿真几何一致。
只配置导航，不含 ESP32 通信、轮速闭环、升降固件或完整搬运状态机。

## 新车几何与坐标

- `base_link` 原点为四轮轴心的中点，x 前、y 左、z 上；距地面约 0.0325 m。
- 轮半径 0.0325 m，前后轮距 0.164 m，左右轮距 0.159 m。
- 空载轮廓 x = [-0.115, 0.140] m，y = ±0.095 m；承载参考轮廓 y = ±0.200 m。
- `base_link → laser` 为 (0.1209, 0, 0.03875) m，roll/pitch/yaw 为零。
  扫描平面距地约 0.07125 m；高度取自 CAD 光窗中点，实际光学平面和扫描方向仍需实测。
- 驱动的 LaserScan `header.frame_id` 必须对应 `laser_frame`。如果后续 URDF 已发布该 TF，
  用 `publish_laser_tf:=false` 避免重复发布。若运控以地面为 base_link，需统一原点并重算高度，不能混用。
- AMCL 改用 `OmniMotionModel`；DWB 允许正负 x/y 平移。局部代价地图使用车体多边形；
  Navfn 全局规划使用外接圆空载 0.175 m / 承载 0.25 m，再加 0.01 m 余量。

## 速度与启动

| 参数 | 默认 commissioning | simulation_reference |
|---|---:|---:|
| 合成平移速度上限 m/s | 0.10 | 0.55 |
| 转速上限 rad/s | 0.30 | 0.65 |
| x/y 加速度 m/s² | 0.20 | 0.80 |
| 角加速度 rad/s² | 0.50 | 1.00 |
| 四轮各自角速度上限 rad/s | 5.0 | 18.0 |

参考档仅保留仿真的速度包络，尚未由电机实测确认。限速器同时约束合成平移速度、
角速度及四轮角速度，并在 0.3 s 没有上游指令时输出零速。碰撞监视器在其后处理雷达数据。
这不是 ESP32 本机失联停车的替代，真实固件仍需自己的看门狗。

```bash
source /opt/ros/jazzy/setup.bash
source ~/dase7503_ws/install/setup.bash
# 传感器/底盘反馈接好后；地图路径需换成实际文件：
ros2 launch dase7503_nav navigation.launch.py map:=/home/ray/dase7503_maps/arena.yaml
# 纯雷达/里程计建图（与上述定位入口二选一）：
ros2 launch dase7503_nav slam.launch.py
```

可选 `cargo:=loaded` 使用承载轮廓。当前是启动时选择，不会随举升自动切换，
真实任务状态机对接时还需同时更新局部/全局轮廓及动作状态。
可选 `speed_profile:=simulation_reference` 加载仿真上限；默认保持低速联调档。
完整货架进出/对准策略尚未接入，不能用普通 Nav2 到点代替精确进架。

节点链路：

```text
map_server + AMCL + /scan + /odom → Nav2
Nav2 → /navigation/cmd_vel_raw → velocity_smoother
     → /navigation/cmd_vel_smoothed → velocity_guard
     → /navigation/cmd_vel_limited → collision_monitor
     → /navigation/cmd_vel_candidate → [待接入的底盘适配器]
```

输出目前为 `geometry_msgs/msg/Twist`；未来运控适配器读取三个分量 vx、vy、wz。
默认不发布 `/cmd_vel`，没有电机或串口连接。`cmd_vel_out` 可在确认真实协议后调整。
需要真实输入 `/scan`、`/odom`、`odom → base_link` TF；地图定位还需设置初始位姿。
实车 ROS domain、底盘参考原点、轮子编号/旋向、里程计 TF 唯一发布者和控制协议待拿到代码后核对。

## 相机职责（按用户本次确认）

相机仅负责二维码解码，保存识别出的原始文本及时间等记录到树莓派 SD 卡。
可以提供 START/END/货架身份给任务流程，但不提供距离、角度、二维码位姿或视觉定位，
不要求为导航新增相机外参/角点/PnP。现有 `/perception/qr` 文本接口即可沿用。
定位与运动依靠路径规划、激光雷达和底盘里程计；进出货架的精确控制也走这条路线。
现有 Gazebo 任务中的真值位姿对准不能直接迁移到实车；实车雷达对位仍待联调实现和验证。

本次未修改现有相机服务。当前相机代码发布二维码消息，观察器打印日志，
不等于已经完成专门的 SD 卡结果文件保存；落盘、重复码处理和保存成功反馈仍需后续核对。

## 验证范围

最新仿真总时长为 89.736 s，仅有 0.264 s 余量。该仿真使用自定义全向跟随器，
这里的 Nav2 DWB 不是同一个控制器，不能由相同速度上限推导实车也能 90 s 内完成。
本次检查限于 Pi 构建、节点配置和隔离 ROS domain 内的合成传感器检查；没有完成实车跑场。

没有自动覆盖现场地图或把仿真绝对坐标用作实车坐标，也没有改动后台相机/模拟扫码服务。
现有地图可以先经尺寸/原点核对后试用；是否需要现场重建图，依据真实定位效果决定。
