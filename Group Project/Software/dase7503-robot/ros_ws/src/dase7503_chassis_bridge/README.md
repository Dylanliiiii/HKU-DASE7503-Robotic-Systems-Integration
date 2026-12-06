# Nav2 → v2 / v4 / v5 串口底盘与升降适配器

复用同学交接包的 v2 协议，接收 `/navigation/cmd_vel_candidate`（Twist），
通过 CP2102 USB UART 115200 发送 `V x_mm_s y_mm_s yaw_mrad_s`。
串口桥没有刷写固件功能；本包独立的 `wheel_odometry` 节点发布 `/odom` 和 TF。v2/v4 不发布升降状态；显式 v5 模式提供升降服务和输出完成反馈。
现场手转已确认 M1/M2/M3/M4 = 左前/左后/右前/右后；距离与侧滑仍未标定。

2026-11-20 路线实测新增显式 `firmware_version=4` 和 `status_period=0.02` 参数。
默认仍为 v2，不会自动接受任意固件；v4 校验合成平移不超过 0.25 m/s、
转向不超过 0.7 rad/s、轮缘目标不超过 0.366 m/s。
`/chassis/state` 新增同机单调接收时间 `received_monotonic_ns`，供独立里程计使用。
新试验部署在 Pi 的 `~/dase7503_field_trial`，没有覆盖现有已安装的 v2 包或键盘桥。
现阶段仅通过软件/虚拟串口检查，尚未自动驾驶实车。

## v5 升降扩展（2026-11-23）

11 月 24 日提速源码更新：v5 合成平移输入上限为 0.30 m/s，状态解析同步支持 300 mm/s；v4 仍为 0.25 m/s。v5 板端需同时刷入 `firmware/chassis_lift` 的新源码，不能仅更新串口桥。导航转速上限为 0.60 rad/s，板端协议角速度包络仍为 0.70 rad/s。

新增 `firmware/chassis_lift` 配套接口：S2、抬升 1200 µs、下降 2500 µs、每次 2 秒。
先人工将平台放到低位并调用 `/lift/initialize_low`，随后用 `/lift/up`、`/lift/down`，
`/lift/stop` 取消。服务返回受理信息，`/lift/state` 才提供按请求编号对应的执行结果；
无实际位置传感器，`position_verified` 始终为 false。
导航 Python helper 为 `dase7503_chassis_bridge.lift_client.LiftClient`。

配套入口：`ros2 launch dase7503_chassis_bridge lift.launch.py port:=/dev/ttyUSB0`。
底盘和升降由同一桥独占串口，升降期间底盘禁用，完成后需明确重新使能。
2026-11-24 已烧录配套 v5 并部署至 Pi 的 `~/dase7503_lab_20261124`，静态初始化及编码器/里程计反馈检查通过；完整搬运仍需现场实测。
完整调用及状态语义见 [升降接口说明](../../../docs/lift.md)。

## 启动与接口

树莓派已安装至 `~/dase7503_ws`，源码主副本在团队仓库 `ros_ws/src/dase7503_chassis_bridge`。

```bash
source /opt/ros/jazzy/setup.bash
source ~/dase7503_ws/install/setup.bash
# 使用与实车导航相同的 ROS domain；串口由该进程独占。
ros2 launch dase7503_chassis_bridge serial.launch.py port:=/dev/ttyUSB0
```

默认只连接并监测，运动保持 disabled。`port:=auto` 仅在唯一 CP2102/ttyUSB 设备时选择；
优先使用稳定的 `/dev/serial/by-id/...` 路径。相机、导航、底盘需使用共同约定的实车 domain。
现有后台模拟扫码服务的 domain 不用于实车底盘对接。

| ROS 接口 | 类型与含义 |
|---|---|
| `/navigation/cmd_vel_candidate` | 输入 Twist，x 前、y 左、yaw 逆时针，m/s 与 rad/s |
| `/chassis/state` | String JSON，v2 原始状态、接收时间、M1–M4 带符号轮缘速度（mm/s 与 m/s） |
| `/chassis/status` | DiagnosticArray，连接/使能/故障锁存、反馈年龄、限幅比例、拒绝计数 |
| `/chassis/command_sent` | TwistStamped，实际写入串口的目标，**不是实测车速** |
| `/chassis/set_enabled` | SetBool，false 停车并禁用，true 要求已识别、最新静止反馈且无锁存故障 |
| `/chassis/stop` | Trigger，清空目标并禁用运动；查看 STATE 才能确认物理静止 |
| `/chassis/reset_fault` | Trigger，明确复位主机锁存故障；需禁用、反馈新鲜且静止，复位后仍禁用 |

准备好实车测试时启用：

```bash
ros2 service call /chassis/set_enabled std_srvs/srv/SetBool '{data: true}'
ros2 service call /chassis/stop std_srvs/srv/Trigger '{}'
```

也可在明确的单次联调启动时设置 `enable_motion:=true`，依然要求固件 ID 和静止反馈，
且必须在就绪后收到新的速度消息。重连/故障后不会自动恢复使能，不重放断线前目标。

## 超时与故障

使用单调时钟，20 Hz 检查。超过 0.22 s 未收到新速度则发送 STOP，约一个 50 ms 检查周期内执行。
反馈超过 0.6 s 未更新则 STOP、禁用并锁存；启动/身份识别最多等待 5 s。
当前 Twist 无原始采样时间戳，因此这里只能检查接收后的新鲜度，订阅队列深度为 1。
上游仍需保证消息新鲜，不能用持续重发旧目标掩盖上游失效。

串口断开会尝试发送 STOP 并禁用；已拔线时无法保证 STOP 到达，轮子实际还依靠固件 300 ms 看门狗；v5 升降另有 750 ms KEEP 超时及 2 秒有限输出。
自动重连只恢复识别和监测，必须明确复位/使能后才能再次接收运动目标。
启动先读取 STATE 捕获已有 fault，再发送 STOP。因为 v2 的 STOP 会清板上故障标志，
主机单独锁存 FAULT/异常，普通零速和后续正常 STATE 不会清除该锁存。

`s1_gpio_level` 只是 GPIO8 电平，不表示升降位置。`received_ros_ns` 是树莓派接收时间，
不是 ESP32 编码器采样时间。2026-11-24 配套 v5 的 STATE 新增 `enc`（M1–M4 带符号累计计数）、`boot`（本次板启动编号）和 `drive_fault`（独立轮控故障）。桥保留对旧格式的解析。新版里程计优先积分累计计数；短缺帧后仅在板未重启、底盘禁用且连续停稳 0.6 秒、累计缺口不超过 2 秒时恢复。旧格式或长缺口不猜测位移，需重新定位。

配套 `/lift/reset_fault` 可复位取消/KEEP 超时的升降故障，不产生动作、不恢复底盘使能。需再复位底盘锁存、人工确认低位和初始化，见升降接口说明。

## 速度目标与当前兼容范围

目标仍为仿真 **0.55 m/s 平移、0.65 rad/s 转向**，参考参数保存在 `config/simulation_target.yaml`。
它不被启动文件自动加载，也未更改交接固件。

当前 v2 接收范围为 x/y 各 ±0.12 m/s、yaw ±0.7 rad/s，单轮 0.125 m/s，转动臂 0.165 m。
超出输入范围或非有限速度会被明确拒绝并 STOP；不会悄悄把 0.55 改成 0.12。
范围内的组合运动若使某轮超限，则等比例缩放三个分量；整数换算向零取整，避免量化后超限。
`last_wheel_scaling` 可观察缩放比例，STATE 则确认固件实际目标和反馈。
这些是低速软件测试值，不代表电机物理极限；提速时应同步固件校验、限幅、反馈和本适配器契约。

## 验证

包内 `test/` 可独立运行：

```bash
python3 -m unittest discover -s test -v
```

另有树莓派隔离 ROS domain 的伪串口端到端测试，覆盖使能、组合运动、超时、故障锁存、
取消、断线重连和退出 STOP。所有测试只打开自身创建的 PTY，不打开实际 ttyUSB。
它们不证明真实轮子、接线、轮位或电机速度性能已通过；后续仍需实物联调。
