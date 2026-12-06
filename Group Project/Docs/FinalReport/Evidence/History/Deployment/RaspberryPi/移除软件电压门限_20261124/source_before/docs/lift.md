# 升降接口与当前标定

当前机构选定 **低位 2500 µs、抬升位 1200 µs**，舵机接 **S2 / GPIO21**，PWM 为 50 Hz。v5 抬升 5 秒（250 帧）后持续输出 1200 µs。收到有效下降指令后切到 2500 µs，下降 5 秒后将信号拉低。平台没有高度反馈，脉宽对应实测选定的工作位置。

机械关节调松后，用户观察到 1800 µs 能明显抬升、2500 µs 能回低位，最后选择 1200 µs 的高度。任务前人工把平台放到最低工作位；在齿轮、法兰连接未松动、未打滑的前提下，把该位置作为低位基准。初始化只记录这一人工操作约定，不发送舵机信号，也不自动寻找机械端点。更换齿轮、拆装对位或改变机构后需重新确认标定。

## 实现与部署状态

- [firmware/chassis_lift](../firmware/chassis_lift) 提供 v5 四轮控制、升降、高位 PWM 保持和串口互锁。身份为 `DASE7503-PI-KEYS-5 READY`。
- [ROS 串口桥](../ros_ws/src/dase7503_chassis_bridge)：同一进程拥有 ESP32 串口，支持 v2/v4/v5；v5 才提供升降服务。普通入口仍默认 v2，不会误接测试固件。
- [lift_client.py](../ros_ws/src/dase7503_chassis_bridge/dase7503_chassis_bridge/lift_client.py)：供导航/任务节点调用的异步 Python 接口。

2026-11-24 已在 ESP32-S3 上烧录带高位保持的 v5，写入校验和启动检查通过。用电脑直连串口完成一次有防坠支撑的带货架试抬。板端在 5.06 秒报告抬升完成，并继续报告保持状态 5.03 秒，随后按试验安排执行 `LIFT STOP`。现场观察到货架抬起、悬停数秒，切断保持后缓慢回落。日志保存在项目部署目录 `RaspberryPi/v5保持联调_20261124`。树莓派 ROS 实车联调、实际保持波形和长时间带载保持仍待验证。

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
| 查看反馈 | `get_status()` | 订阅 `/lift/state`，std_msgs/msg/String JSON |

服务的 `success=true` **仅表示桥接受请求**。前三个服务的 message 为 JSON，包含 `session_id`、`boot_id`、`request_id`、`operation`。要等本次动作结束，请使用 helper 返回的 Future；它按这四个字段关联完成结果，不把旧结果或服务受理当作本次完成。`stop()` 返回的是停止服务的 Future，仍需查看状态中的停止反馈。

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
    # result.command_completed == True：初始抬升阶段结束，板端继续输出保持 PWM。
    # result.estimated_position == 'up'；result.position_verified == False。
    # 按当前无位置传感器的任务约定进入下一阶段。
```

完成初始化后才执行抬升。在完成回调或状态机轮询中取 Future 的结果。下降同样调用 `lower_platform()` 并等待结果。helper 一次只允许一个请求。取消 Future 或 8 秒未取得结果时会请求普通停车，已经建立的保持继续输出。

底盘必须已经静止，才能申请升降；板端要求连续静止至少 500 ms。请求受理时桥会清除排队速度并禁用底盘，升降期间无法重新使能。正常完成后底盘仍禁用，任务程序应在进入下一段导航前调用 `/chassis/set_enabled`，随后发送新的速度。不能用旧速度恢复行驶。整个真实任务状态机尚未写入 `decision` 的占位节点。

## 状态含义

`/lift/state` 的顶层包括：

| 字段 | 含义 |
|---|---|
| `fresh` | 最近 0.6 秒内收到有效板端升降状态 |
| `initialized` | 本次连接已完成显式人工低位初始化且反馈新鲜 |
| `busy` / `pending` | 板端正在抬升或下降，或本次请求仍等待结果 |
| `estimated_position` | `unknown`、`down`、`up`，当前估计位置 |
| `position_verified` | 当前始终为 false，没有位置传感器 |
| `board` | 板端 boot/id、phase、pulse_us、duration_ms、source、error 等原始信息 |
| `last_result` / `results` | 最近一次/最近 16 次请求结果，均携带关联编号；历史结果不代表当前仍到位 |

人工初始化返回 `source=manual`、`estimated_position=down`、`command_completed=false`。正常运动结束返回 `source=timed`、`command_completed=true`、对应估计位置。`moving`、中断、超时、断线或板子重启时，当前位置为 unknown。

对于带保持功能的 v5，`phase=complete target=up` 表示板端结束初始抬升并进入 PWM 保持，底盘可以运输货架。`phase=complete target=down` 表示下降信号已结束。板端没有测量舵机轴、实际高度、5 V 供电或负载保持能力。旧记录曾将实物认作 360° 连续旋转舵机，轴的表现也尚未完成独立标定。持续施加 1200 µs 前，需先脱开机构确认舵机能稳定停在目标角度，再验证带载时的高度、温升和供电。断电会失去主动保持。

## 串口协议与互锁

115200 baud、ASCII 行命令。保留 v4 的 `ID`、`STATUS`、`STOP`、`V x y yaw`、`PLAN` 和 `STATE` 格式；v5 的 `STATUS` 额外给出一行 `LIFT STATE`，空闲也每 200 ms 报告。

```text
LIFT INIT 1
LIFT UP 2
LIFT KEEP 2
LIFT DOWN 3
LIFT STOP
LIFT STATUS
```

ID 是同一次板端启动中递增的非零 uint32；重复发送相同 ID/操作只返回状态，不重复运动。桥不自动重试动作。`INIT` 记录人工低位；`UP`/`DOWN` 仅接受固定标定参数。运动开始前要求底盘静止、无故障、已初始化且电池 ADC ≥6500 mV；运行中低于 6100 mV 停止。

抬升和下降期间，桥每约 200 ms 发一次匹配 ID 的 KEEP，板端超过 750 ms 未收到则终止。桥反馈超时为 0.6 秒，完成超时为 7 秒。普通 `STOP` 停车并取消仍在进行的升降，已经建立的高位保持继续输出，掉线也不会主动解除保持。重连后可显式下降，再重新记录人工低位。`LIFT STOP` 或 `/lift/stop` 会切断升降 PWM，包括高位保持。切断前应托住载荷。中断后板端锁存故障，恢复需重启板子、复位桥的故障并重新初始化低位。

舵机使用 RMT 1 MHz 时基。抬升时硬件在 250 帧后接续循环输出一帧，下降时结束循环并输出 250 帧。车轮使用原有 LEDC，未使用的 S1 / GPIO8 保持低电平。上电默认没有升降 PWM。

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

已通过 47 项桥、协议、客户端和 PTY 测试，以及使用 GPIO、RMT 和时钟替身的固件状态机测试。覆盖上下请求、互锁、停车时保持、显式停止 PWM、重连后下降、过早完成、超时和低电压。
