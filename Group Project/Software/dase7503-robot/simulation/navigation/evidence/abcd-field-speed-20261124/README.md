# ABCD 离线验证 · 2026-11-24

已完成老师要求的 **A → B → C → D** 完整 Gazebo 搬运，并用真实 Nav2 在实测扫描地图逐段规划。两项验证采用不同地图和控制方式，分别记录结果。全部操作在 Mac 与网络隔离的 Ubuntu VM 容器完成；没有连接或传输到树莓派，没有烧录 ESP，也没有运行 GitHub 工作流。

![Gazebo 实际轨迹与实测地图规划对照](verification.png)

## 完整 Gazebo 搬运

| 项目 | 结果 |
|---|---:|
| 抬升、投放顺序 | A、B、C、D |
| 四架送达并落地 | 通过 |
| START 解码 → END 解码 | 123.936 仿真秒 |
| START 解码 → 任务完成 | 124.088 仿真秒 |
| 包括起步的完整运动时间 | 125.600 仿真秒 |
| START 后主机运行时间 | 195.120 秒 |
| 轨迹长度（任务段） | 15.9764 m |
| 意外接触 | 0 |
| 运输时最低离地 | 31.784 mm |
| 静止模拟扫码 | START、A、B、C、D、END 全部通过 |
| 指令峰值平移 / 转速 | 0.300 m/s / 0.600 rad/s |
| 指令峰值单轮转速 | 11.260 rad/s |
| 课程 180 秒条件 | 通过 |
| 历史 110 秒优化目标 | 未达到 |

平滑器使用 0.20 m/s² 平移加速度、0.50 rad/s² 角加速度。空载、载货和对准平移上限均为 0.30 m/s；跟随器与对准阶段的制动距离适配该加速度。上限审计依据记录的实际指令。

原审计把历史 110 秒优化目标作为总通过条件，因此首次进程退出码为 1；搬运、接触、速度和扫码检查均已成功。课程说明规定完整任务 3 分钟，随后保留 110 秒指标，改为用 180 秒判定，并对**同一份原始日志**重新审计，没有另挑更快的一次结果。原审计保存为 [photo_summary_original_110s_target.json](photo_summary_original_110s_target.json)，复审为 [photo_summary.json](photo_summary.json)。规则依据课程资料归纳在 `Group Project/Docs/Integration/实车联调与组员确认清单_20261118.txt` 和 `使用与实车联调说明.md`。

本仿真以真值计算二维码可见性和近距离对准，使用自定义全向跟随器和接触承托。它没有验证真实相机识码、实车 DWB 跟随、舵机/齿条的负载能力。主机时间和仿真时间不同，不能承诺实车也在 124 秒完成。

## 实测地图规划与修正

使用 `field_rescan_20261120_175620` 扫描地图，起始位姿取 11 月 24 日雷达配准记录。真实 `nav2_map_server`、`cargo_support` 和 `nav2_planner` 运行于隔离 ROS domain 84；保持实车的静态层、膨胀层与 NavFn 参数，离线查询不启用没有输入的实时雷达障碍层。

- 19 段规划全部成功，总长 **17.8338 m**，规划终点与请求坐标一致。
- 每次取放后更新货架地图和空载/载货轮廓，共 **9 个场景状态**。
- 检查带余量的完整多边形与整块占用/未知栅格的相交；修正后在各路径采样点均无相交。
- B 卸货及退出点向外移 **0.04 m**，避免与已放置的 A 架腿占用格相交。
- C 扫码前增加 `(0.45, 0.55)` 和 `(0.862461, 0.55)` 两个接近点，绕过保留的地图障碍，避免擦到 C 架腿。
- START/END、初始货架坐标及其他障碍未因这次修正而改变。

车身朝向按路径距离在各段起终朝向之间插值；这是静态可行性检查，**没有执行 DWB 控制器**，不涵盖定位误差、轮滑、动态障碍或搬运滑移。目的地区域和 END 位姿仍需现场核对。逐段数据见 [measured_paths.json](measured_paths.json)，本次计划快照见 [verified_plan.json](verified_plan.json)。

## 构建与复现

五个 ROS 包 `robot_interfaces`、`camera_scan`、`dase7503_chassis_bridge`、`decision`、`dase7503_nav` 构建成功；安装后的操作者 C++ 进度插件实际加载并配置成功，没有启动导航目标。ESP32-S3 固件仅编译，程序 350477 字节、全局变量 24680 字节。该编译使用已提交的固件快照，排除其他 agent 同时进行的升降修改；来源及哈希见 [firmware_compile.json](firmware_compile.json)。二进制留在本地，未作为设备更新交付。

在 Ubuntu ROS/Gazebo 环境、仓库根目录运行：

```bash
source /opt/ros/jazzy/setup.bash
TRIAL_HEADLESS=1 TRIAL_BATCH=1 bash simulation/navigation/run_simulation.sh
python3 tools/field_test/check_paths.py --output /tmp/dase-abcd-paths
```

实际任务方法另外检查了逆序输入仍按 ABCD 执行，C 的两个接近点先于扫码目标，完整任务发出 19 个导航目标和 9 次货架地图更新。运行目录生成与资产引用的 5 项已有检查通过。

对照图复现需要原始 `trajectory.jsonl` 和结果摘要，本目录已包含：

```bash
python3 tools/field_test/plot_verification.py \
  --paths simulation/navigation/evidence/abcd-field-speed-20261124/measured_paths.json \
  --gazebo simulation/navigation/evidence/abcd-field-speed-20261124 \
  --output /tmp/dase-abcd-verification
```

完整原始接触与节点日志存于课程目录的 `Group Project/Deployment/RaspberryPi/ABCD离线验证_20261124/`。Git 保留精简结果、轨迹、指令、构建日志和 [verification.json](verification.json) 中的源码/原始文件哈希；大体积接触日志不提交。Git 中的构建日志仅去除行尾空白，本地完整原件保留。
