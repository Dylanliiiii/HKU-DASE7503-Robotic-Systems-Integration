# 2026-11-24 实验室联调

下一次由操作者自己启动的测试请使用[实车终端入口](field_operator.md)。该入口采用独立 operator 模式，移除任务层反馈年龄门控、额外速度转发/碰撞监视、无进展与整段任务超时；下文保留原 guarded 模式的联调说明。不要混合两套启动命令。

整车任务的入口是 `ros2 run decision run_mission`。Nav2 根据现场地图和位姿导航。相机读取课程码，任务将接受的码及图像时间写入树莓派 SD 卡。升降从 v5 串口桥获取本次请求对应的输出完成反馈。

## 先验证导航和硬件

1. Pi 已有 ROS 2 Jazzy、Camera Module 3、MS200 驱动和 11 月 20 日的实测地图。连接雷达数据和供电，确认实际串口、`/scan` 数据、正前方和 `laser` 坐标。下次连接先读取 ESP32 身份与 Pi 部署版本；若需要更新，按[升降说明](lift.md)同步 v5 与桥，再单测轮序、停车、升降和载荷保持。
2. 小车架空时先验证低速三轴、轮速符号、停止和里程计。放到地面后，在轮速桥禁用状态下确认 AMCL 初始位姿、地图朝向和 `map → odom → base_link → laser`。移动前先单独在 Nav2 验证一个无障碍短目标的规划。
3. 带一个实际货架验证扫码停靠点、车身进架间隙、抬升点、落架点和退出点。任务支持按配置顺序处理多个货架，第一次只填一个。进架位置使用地图位姿并检查距离与朝向，三维间隙和承载仍需实测。承载规划先验证安全轮廓，碰撞检查拒绝路径时重新确认地图、间隙和目标。

仓库根目录运行 `bash scripts/check.sh` 会统一构建 ROS 包与 `navigation/dase7503_nav`。在 Pi 的每个实车终端加载（把仓库路径换成实际部署目录）：

```bash
source /opt/ros/jazzy/setup.bash
source ~/camera_ws/install/local_setup.bash
source /path/to/dase7503-robot/ros_ws/install/setup.bash
export ROS_DOMAIN_ID=75 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

相机和独立扫码落盘服务已在 domain 75，启动前通过 `ros2 topic list` 确认只运行一套相机链路。既有相机扫码文件是 `~/.local/share/dase7503/qr_log/observations.jsonl`。系统时钟需要在现场按实际时间核对，日志保存树莓派的 UTC 时间。

MS200 连好后在独立终端启动驱动。先用 `ls -l /dev/serial/by-id/` 核对两个 USB 串口，给 `LIDAR_PORT` 和 `CHASSIS_PORT` 分别填入实际设备路径。

```bash
source ~/dase7503_ms200_check/install/local_setup.bash
ros2 run oradar_lidar oradar_scan --ros-args -p device_model:=MS200 \
  -p port_name:="$LIDAR_PORT" -p baudrate:=230400 -p scan_topic:=/scan \
  -p frame_id:=laser -p clockwise:=false -p motor_speed:=10
```

在其他终端分别启动桥和里程计。桥的专用输入话题由任务进程控制，进程退出或断联时串口桥和固件各自有速度超时。

```bash
ros2 launch dase7503_chassis_bridge lift.launch.py port:="$CHASSIS_PORT" \
  cmd_vel_topic:=/mission/cmd_vel status_period:=0.1
ros2 run dase7503_chassis_bridge wheel_odometry
```

在独立终端启动 Nav2。优先检查 11 月 20 日场地重扫的 YAML 是否仍匹配现场。如果摆位有变化，重新测量目标点和确认地图。初次只做规划时，可以把候选输出改到 `cmd_vel_out:=/navigation/preview_only`。闭环联调时恢复默认候选输出。

```bash
ros2 launch dase7503_nav navigation.launch.py \
  map:="$HOME/dase7503_field_mapping/maps/field_rescan_20261120_175620.yaml" \
  speed_profile:=commissioning cargo:=loaded
```

`cargo:=loaded` 会在整个任务使用承载参考轮廓，现场确认进架也有足够空间。轮廓切换和货架移走后的地图更新仍待现场联调。用 RViz 的 **2D Pose Estimate** 或在 Pi 发布 `/initialpose`，按实物地图设置起点。开始任务前确认 `/scan` 和 `/odom` 持续更新，`/amcl_pose` 的位置与车一致。

## 运行一架

创建一个 JSON 计划，`racks` 包含一项或多项。每项填写 `rack`（A/B/C/D）、`scan`、`pickup`、`drop`、`exit`。可选 `approach` 为位姿数组，按给定顺序导航后再到 `scan`；当前四架计划用它从下方绕行接近 C 架。任务到指定货架后现场读取合法完整码，核对字母并保存完整原文，不要求预先知道四位后缀。需要固定码的特定测试可填写 `qr` 代替 `rack`，此时严格匹配完整原文。可选顶层 `end` 为最后扫码位。各位姿格式是 `[x_m, y_m, yaw_rad]`，由实测地图确定。仿真 world/map 坐标不是实车 AMCL 地图坐标，实测地图不能随仿真镜像。用户约定每次测试前把平台降到最低位，不重复询问；已有反馈明确显示抬起或故障时先处理实际状态。

老师确认的完整搬运顺序为 **A → B → C → D**。搬运任务会按字母顺序执行计划条目，每架落架并退出后再去下一架；实测四架计划同步按此顺序分配卸货位。导航扫码专用测试不搬动货架，可单独跑 D 架往返。

2026-11-24 场外准备：起点扫描已用于拟合四架位置并生成候选路线，但实际进架、载货轮廓切换和落架区域尚未验收。载货圆形规划半径会拒绝架内目标，候选 JSON 不代表完整实车流程已通过。`execution_ready: false` 的文件会被任务入口拒绝。

首轮导航验证可使用独立的 `mode: navigation_only` 计划，只含 `rack` 和 `scan`。以 `cargo:=empty` 启动 Nav2，加 `--navigation-only` 运行任务。流程为 START → 目标架扫码 → 返回本次起点 → 再读 START，仅执行记录低位的 INIT，不发送 UP/DOWN。未带此参数时，入口拒绝导航专用计划。

导航入口将原始 `/scan` 中落在车体内部的回波标为未知，并发布 `/scan_navigation` 给 AMCL、代价地图和防碰撞节点。车体外的近距离障碍继续保留，原始 `/scan` 仍用于监测与记录。过滤区域为 `base_link` 下 x ∈ [-0.110, 0.135] m、y ∈ [-0.090, 0.090] m，即空载轮廓向内缩 5 mm；保留轮廓边界及外部回波。

2026-11-24 实车导航试跑已读到 START 并实际移动，但在前往 D 架约 27 秒后因控制板 `FAULT wheel=1` 中止，未完成 D 架扫码和返程，也未执行 UP/DOWN。行驶期间有 43 次雷达数据超过原 0.3 秒时限，日志中该类延迟最高约 0.385 秒。防碰撞节点的 `source_timeout` 调为 0.5 秒，与任务的雷达时效门限一致；超过此值仍停车。此调整针对雷达时效导致的反复停走，不能据此认定轮控故障已解决。`wheel=1` 同时用于编码器正向进度不足与反向进度异常，当前记录无法区分，两者需结合后续轮速、目标速度及累计计数确认。

随后已在 `source_timeout: 0.5` 的实车配置下重跑：读到 START 并发送 D 架导航目标，约 28 秒后 Nav2 因 `compute_path_to_pose` 请求确认超时中止，仍未完成 D 架扫码和返程。日志同时多次报告 20 Hz 控制循环超期。因此将动作服务确认等待 `default_server_timeout` 从 20 ms 调为 500 ms，将 DWB 控制频率从 20 Hz 调为 10 Hz；速度平滑器仍为 20 Hz。这两项属于后续实机调整，尚未通过实车复测。第二次试跑数据保存在 Pi 的 `queue_prep_20261124/retry_navigation_trial_03/telemetry`，网络恢复后先核对停车和轮速记录。

```bash
ros2 run decision run_mission "$HOME/field_plan.json" --execute --platform-manually-low
```

任务停稳并记录低位 → 读 START → 导航到扫码点 → 停稳扫码并保存 → 进架并停稳 → 等抬升输出完成 → 运到落架点并停稳 → 等下降输出完成 → 退出。配置了 `end` 时，再去终点并读取 END。识别结果写入 `~/dase7503_data/mission/mission_*.jsonl`，成功保存后才进入下一段。升降厘米数、是否卡住以及能否在运输时保持高度，都需观察实物；日志中的 `position_verified` 为 false。

摄像头、扫码节点和独立落盘服务持续运行。任务每次只等待本阶段开始后新拍到的指定二维码，默认等待 60 秒（`--qr-timeout`）；超时中止搬运任务，不停止扫码节点。默认每段导航等待 180 秒（`--nav-timeout`）。等待时间不是识别帧率，也不接受旧记录或其他货架码代替。

导航或等码期间短暂缺少反馈/定位时，任务先停止轮子、取消原导航目标，等待反馈和定位恢复并连续停稳 0.6 秒，再重试当前阶段。默认恢复等待 10 秒（`--recovery-timeout`），每阶段最多恢复 2 次（`--feedback-retries`），记录 `FEEDBACK_PAUSED` / `FEEDBACK_RECOVERED`。真实底盘故障、板子重启、升降故障不自动恢复；UP/DOWN 不自动重发。无法恢复、动作失败或 Ctrl-C 时停车并记录原因，已建立的抬升保持继续有效。

新版 v5 的累计编码器反馈允许里程计在短缺帧后恢复：必须同一次板端启动、停止使能并连续静止 0.6 秒，最后有效样本至恢复样本不超过 2 秒。位移由累计计数补回，不用瞬时速度猜测。长时间断联、旧固件无累计计数、真实轮控故障或板子重启仍需重建里程计并重新定位。速度、货架到位精度和防碰撞参数本轮未提高。

## Pi 上重跑软件演练

```bash
export ROS_DOMAIN_ID=93 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 scripts/rehearse_mission.py "$HOME/mission_rehearsal_$(date +%s)"
python3 scripts/rehearse_mission.py "$HOME/mission_abort_rehearsal_$(date +%s)" --fail-nav
python3 scripts/rehearse_mission.py "$HOME/mission_loaded_abort_$(date +%s)" --fail-nav-after-lift
python3 scripts/rehearse_mission.py "$HOME/mission_wheel_recovery_$(date +%s)" --drop-wheels-once
python3 scripts/rehearse_mission.py "$HOME/mission_scan_recovery_$(date +%s)" --drop-scan-once --qr-delay 28
```

演练使用生成的二维码图片、真实解码及落盘节点、ROS 任务节点和显式 PTY 上的 v5 串口桥。导航端点和传感器由测试程序提供。检查日志里接受的码、升降请求顺序和失败时的停车行为。
