# 通信（chassis bridge，v4）

把 Nav2 和 v4 底盘接起来的 ROS2 节点。它负责两件事：

1. 订阅 `/cmd_vel`，校验后转成串口 `V x y yaw` 指令（mm/s、mrad/s）发给 ESP32；
2. 每 20 ms 主动查询一次 `STATUS`，把底盘回传的 `STATE` 轮速带上时间戳转发到
   UDP `127.0.0.1:17503`，给里程计节点 `wheel_odometry.py` 使用。

本节点**不**发布 `/odom` 或 TF，避免和运控组的 `wheel_odometry.py` 重复。里程计由
`navigation/field_mapping/wheel_odometry.py` 读取 UDP 遥测后发布。

## 依赖

- 树莓派 5，Ubuntu 24.04 + ROS 2 Jazzy（`rclpy`、`geometry_msgs`）。
- ESP32-S3 已烧入 `DASE7503-PI-KEYS-4` 固件，CP2102 USB 串口，115200 波特率。
- 串口权限：当前用户在 `dialout` 组（`sudo usermod -aG dialout $USER`）。

## 编译

```
cd ~/dase7503_ws
colcon build --symlink-install
source install/setup.bash
```

## 运行

```
ros2 launch dase7503_comms chassis_bridge.launch.py
```

指定串口（自动发现失败时）：

```
ros2 run dase7503_comms chassis_bridge --ros-args -p port:=/dev/ttyUSB0
```

配合里程计节点一起跑：

```
ros2 run wheel_odometry wheel_odometry   # 或按 navigation/field_mapping 的启动方式
```

## 接口约定

- 订阅：`/cmd_vel`（geometry_msgs/Twist）。`linear.x/linear.y` 单位 m/s，范围 ±0.25，
  且 x²+y² ≤ 0.25²；`angular.z` 单位 rad/s，范围 ±0.7。超范围发 STOP。
- 遥测：UDP `127.0.0.1:17503`，报文格式 `<monotonic_ns> <wall_ns> STATE ...`。
- 看门狗：约 0.3 秒没有新 `/cmd_vel` 就发 STOP。
- 车体坐标系：x 向前、y 向左、逆时针为正（REP-103）。

## 参数

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `port` | 自动发现 | 串口设备，如 `/dev/ttyUSB0` |
| `cmd_vel_timeout` | 0.30 | 无新指令多久后发 STOP，单位 s |
| `status_period` | 0.02 | STATUS 查询周期，单位 s |
| `telemetry_host` | 127.0.0.1 | 遥测 UDP 目标地址 |
| `telemetry_port` | 17503 | 遥测 UDP 端口（与 wheel_odometry 一致） |
| `enable_telemetry` | true | 是否转发 STATE 遥测 |

## 说明

- 串口是单进程独占的，所以 `/cmd_vel` 桥接和 STATUS 遥测转发合并在本节点里，
  不要再同时跑运控组的 `pi_diagnostic_bridge.py`。
- v4 速度上限为 ±0.25 m/s（含横移的圆形约束）和 ±0.7 rad/s；初期建议仍只用
  `linear.x` + `angular.z`（当差速开），横移等标定后再启用。
