# 升降接口与当前标定

2026-11-24 当前源码：用户在当前机构上选定 **低位 2500 µs、抬升位 1200 µs**，舵机接 **S2 / GPIO21**。抬升先输出 50 Hz 信号 2 秒（100 帧），随后继续以 1200 µs 提供保持脉冲；下降输出 2500 µs、2 秒后信号拉低。µs 是微秒，不是毫秒；这里没有定义“3 cm”或精确转角。

机械关节调松后，用户观察到 1800 µs 能明显抬升、2500 µs 能回低位，最后选择 1200 µs 的高度。任务前人工把平台放到最低工作位；在齿轮、法兰连接未松动、未打滑的前提下，把该位置作为低位基准。初始化只记录这一人工操作约定，不发送舵机信号，也不自动寻找机械端点。更换齿轮、拆装对位或改变机构后需重新确认标定。

## 实现与部署状态

- [firmware/chassis_lift](../firmware/chassis_lift)：新增 v5 合并固件，保留现有 v4 四轮控制并加入升降动作与抬升后保持、串口协议和互锁。身份为 `DASE7503-PI-KEYS-5 READY`。
- [ROS 串口桥](../ros_ws/src/dase7503_chassis_bridge)：同一进程拥有 ESP32 串口，支持 v2/v4/v5；v5 才提供升降服务。普通入口仍默认 v2，不会误接测试固件。
- [lift_client.py](../ros_ws/src/dase7503_chassis_bridge/dase7503_chassis_bridge/lift_client.py)：供导航/任务节点调用的异步 Python 接口。

2026-11-24 已烧录配套 v5，并部署到 Pi 的 `~/dase7503_lab_20261124`。包含抬升后保持、仅显示电压、可恢复中断的 RESET、累计编码器反馈。静态实机检查通过：人工低位初始化成功，轮速与舵机输出均为零，里程计持续更新。完整搬运、故障恢复和锁舵退出用隔离软件演练验证；本轮未执行实车 UP/DOWN 或行驶。原固件已备份，部署及检查记录保存在仓库外 `Deployment/RaspberryPi/恢复流程更新_20261124`。

只需同步本仓库中的有效固件、桥、测试和文档。同学参考包、旧板固件、实验固件全集、闪存备份和现场日志均保留在仓库外，不随此模块发布。

## 导航调用

在 ESP32 已安装 v5、Pi 已构建更新后的桥包之后启动（只会连接、查询和停止，不会自动升降）：

```bash
source /opt/ros/jazzy/setup.bash
source ros_ws/install/setup.bash
ros2 launch dase7503_chassis_bridge lift.launch.py port:=/dev/ttyUSB0
```

串口只能由这个桥持有；不要同时开键盘控制、调试控制台或另一个舵机串口进程。显式入口使用 `firmware_version=5`、`status_period=0.2`，底盘默认 disabled。v5 增加了升降串口反馈，状态请求周期不能小于 0.1 秒；旧 v4 的 0.02 秒配置仍保持兼容。

| 操作 | Python helper | ROS 服务（均为 std_srvs/srv/Trigger） |
|---|---|---|
| 每次任务前，人工低位初始化 | `begin_task()` | `/lift/initialize_low` |
| 抬升至已选高度 | `raise_platform()` | `/lift/up` |
| 下降至低位 | `lower_platform()` | `/lift/down` |
| 取消并停止输出 | `stop()` | `/lift/stop` |
| 清除取消/通信超时造成的升降故障 | `reset_fault()` | `/lift/reset_fault` |
| 查看反馈 | `get_status()` | 订阅 `/lift/state`，std_msgs/msg/String JSON |

服务的 `success=true` **仅表示桥接受请求**。初始化、抬升、下降、故障复位服务的 message 为 JSON，包含 `session_id`、`boot_id`、`request_id`、`operation`。要等本次请求结束，请使用 helper 返回的 Future；它按这四个字段关联完成结果，不把旧结果或服务受理当作本次完成。`stop()` 返回的是停止服务的 Future，仍需查看状态中的停止反馈。

任务节点中创建一次 helper，并由现有 ROS executor 持续 spin：

```python
from dase7503_chassis_bridge.lift_client import LiftClient, LiftError

self.lift = LiftClient(self)

# 人工已将平台放到最低工作位，底盘已停止：
initializing = self.lift.begin_task()
# 等 initializing 成功后，才能进入该任务的后续阶段。

# 到达抬升点并停止底盘后，在状态机中只调用一次：
raising = self.lift.raise_platform()
raising.add_done_callback(self.on_lift_finished)

def on_lift_finished(self, future):
    try:
        result = future.result()
    except LiftError as error:
        self.get_logger().error(str(error))
        # 进入任务失败/人工处理状态，不自动重发或继续运输。
        return
    # result.command_completed == True：板上初始动作阶段已结束，UP 继续保持脉冲。
    # result.estimated_position == 'up'；result.position_verified == False。
    # 按当前无位置传感器的任务约定进入下一阶段。
```

这个片段展示不同状态中的调用位置，不能在初始化尚未完成时立刻执行抬升。不要在 ROS 回调里用阻塞 `future.result()` 等待尚未完成的 Future；在完成回调或状态机轮询中取结果。下降同样调用 `lower_platform()` 并等待结果。helper 一次只允许一个请求；取消 Future 会请求底盘停车，8 秒未取得结果会报错并请求底盘停车，保留已建立的抬升保持，不自动重试。

底盘必须已经静止，才能申请升降；板端要求连续静止至少 500 ms。请求受理时桥会清除排队速度并禁用底盘，升降期间无法重新使能。正常完成后底盘仍禁用，任务程序应在进入下一段导航前调用 `/chassis/set_enabled`，随后发送新的速度。不能用旧速度恢复行驶。整车任务已由 `decision run_mission` 调用，入口见 [实验室联调](lab_mission.md)。

## 键盘手动升降（无导航备选）

老师允许遥控完成任务，电脑键盘入口见 [tools/keyboard_teleop/README.md](../tools/keyboard_teleop/README.md)。它只走 SSH + ESP32 串口，不需要 Nav2、雷达或定位，也不启动升降 ROS 服务。

| 键 | 动作 | 板端语义 |
|---|---|---|
| 1 | 低位初始化 | `LIFT INIT`，假定人工已把平台放到最低位 |
| 2 | 抬升 | `LIFT UP`，2 秒后进入保持 |
| 3 | 下降 | `LIFT DOWN`，2 秒后拉低信号 |
| 4 | 停止升降输出 | `LIFT STOP`，取消保持并置可恢复故障 |
| 5 | 复位升降故障 | `LIFT RESET`，需底盘停稳；不发送舵机信号 |

规则由树莓派桥统一处理：按升降键先发 `STOP` 并等 0.9 秒（板端要求静止 500 ms），用递增请求号发 `LIFT <动作> <id>`，升降中每 250 ms 发 `LIFT KEEP`；被 `chassis_not_settled` 拒绝时自动重试一次。键盘窗口在升降动作中丢弃底盘速度，任何升降键都会先停车并禁用键盘，完成后需重新启用。空格停车会保留抬升保持，按 4 才会取消保持。

**验证边界**：本入口已通过电脑侧单元测试、两套伪串口桥测试（含 v5 升降、KEEP、拒绝重试）和窗口构造检查；Pi 和实车尚未架空联调，首次实车必须确认「1 → 2 → 3」的动作方向、2 秒行程、保持高度和 4/5 的故障恢复。

## 状态含义

`/lift/state` 的顶层包括：

| 字段 | 含义 |
|---|---|
| `fresh` | 最近 0.6 秒内收到有效板端升降状态 |
| `initialized` | 本次连接已完成显式人工低位初始化且反馈新鲜 |
| `busy` / `pending` | 板端输出中或本次请求仍等待结果 |
| `estimated_position` | `unknown`、`down`、`up`，当前估计位置 |
| `position_verified` | 当前始终为 false，没有位置传感器 |
| `board` | 板端 boot/id、phase、pulse_us、duration_ms、source、error 等原始信息 |
| `last_result` / `results` | 最近一次/最近 16 次请求结果，均携带关联编号；历史结果不代表当前仍到位 |

人工初始化返回 `source=manual`、`estimated_position=down`、`command_completed=false`。正常运动结束返回 `source=timed`、`command_completed=true`、对应估计位置。`moving`、中断、超时、断线或板子重启时，当前位置为 unknown。

板端完成事件来自 RMT 初始 2 秒输出阶段结束，**没有测量舵机轴、实际高度、5V 电源或负载保持能力**。堵转、传动打滑、保持期间的负载回落不能仅凭此接口发现。电池电压当前仅用于显示与日志，不参与软件启停判定，也不能证明舵机 5V 供电正常。以后若加入上下限位/高度传感器，再扩展实际到位反馈。

## 串口协议与互锁

115200 baud、ASCII 行命令。保留 v4 的 `ID`、`STATUS`、`STOP`、`V x y yaw`、`PLAN` 和 `STATE` 格式；v5 的 `STATUS` 额外给出一行 `LIFT STATE`，空闲也每 200 ms 报告。

```text
LIFT INIT 1
LIFT UP 2
LIFT KEEP 2
LIFT DOWN 3
LIFT STOP
LIFT STATUS
LIFT RESET 4
```

ID 是同一次板端启动中递增的非零 uint32；重复发送相同 ID/操作只返回状态，不重复运动。桥不自动重试动作。`INIT` 记录人工低位；`UP`/`DOWN` 仅接受固定标定参数。运动开始前要求底盘静止、无故障且已初始化。沿用本地版本的电压遥测语义，不设置电池电压启停阈值。

桥在 UP/DOWN 期间每约 200 ms 发一次匹配 ID 的 KEEP，板端超过 750 ms 未收到则终止。桥反馈超时为 0.6 秒，完成超时为 7 秒。`STOP` 停止轮子并中断尚在执行的升降，但保留已完成抬升后的保持输出；显式 `LIFT STOP` / `/lift/stop` 才会切断保持。任务异常退出使用底盘 STOP。桥重连后可先下降已保持的载荷，再重新进行人工低位初始化。断线重连不会重放动作或自动恢复行驶。

升降中断后位置为 unknown。对于 `global_stop`、`cancelled`、`host_timeout`，停稳后调用 `reset_fault()` 并等待对应结果，可清除升降故障，无需重启 ESP32。复位不输出动作脉冲，也不宣称平台已经下降；随后明确复位 `/chassis/reset_fault`，人工确认平台低位，再 `begin_task()`。任务不会自动重复 UP/DOWN。其他输出错误仍需排查，RESET 不会清除；健康的抬升保持状态也不能用 RESET 解除。

舵机使用 RMT 1 MHz 时基，250 帧初始动作后，UP 排队循环单帧保持，DOWN 有限输出后结束；车轮仍使用原有 LEDC。未使用的 S1 / GPIO8 保持低电平。v5 不支持任意脉宽或开机自动回中。

标定常量在 [lift_config.h](../firmware/chassis_lift/lift_config.h)。变更时同步修改桥端 [lift.py](../ros_ws/src/dase7503_chassis_bridge/dase7503_chassis_bridge/lift.py) 的协议校验和相应测试；不同标定不会被静默接受。

## 构建与验证

ESP32 固件已用 Arduino ESP32 core **3.3.12** 编译，板型 ESP32-S3、4 MB flash、default 分区，CDCOnBoot=default。安装匹配的 Arduino 工具链后，在仓库根目录编译：

```bash
arduino-cli compile --fqbn esp32:esp32:esp32s3:CDCOnBoot=default,PartitionScheme=default,FlashSize=4M firmware/chassis_lift
```

这是编译命令，不烧录。部署时要先保留当前可工作的固件备份，并协调同一块板上的底盘/升降以及 Pi 桥版本；没有增加自动更新或刷写逻辑。

本机软件检查（不打开真实 USB 设备、不运动）：

```bash
python3 -m unittest discover -s firmware/test -v
cd ros_ws/src/dase7503_chassis_bridge
python3 -m unittest discover -s test -v
```

软件验收包含桥/协议/客户端/PTY 测试、固件 C++ 场景测试，以及 Jazzy 环境的正常任务、抬升前导航失败和抬升后导航失败演练。最新结果见[项目审核记录](project_audit_20261124.md)。这些测试不证明真实波形、负载能力或实车部署已验收。
