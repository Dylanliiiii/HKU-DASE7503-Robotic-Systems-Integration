# 本版用途与操作

本版只用于当前 Gazebo 仿真。旧版保留在相邻的 navigation_optimized_20261118 目录。

启动兼容性：本版脚本单独选择 Cyclone DDS 通信，并在任务开始前确认导航已就绪。诊断表明，仅切换通信并不能消除配置完成后的短超时；`ensure_bringup.py` 会检查实际状态，对稳定停留在已配置状态的组件，请原有管理器继续激活并建立监护连接。没有跳过就绪检查。Ubuntu 仅新增 `ros-jazzy-rmw-cyclonedds-cpp` 及 6 个依赖（约 8.5 MB），没有升级或移除软件，也没有改 `.bashrc` 或全局 ROS 默认值。若在另一台新机器复现，需要安装这个额外包。ROS 官方支持[按进程选择通信实现](https://raw.githubusercontent.com/ros2/ros2_documentation/jazzy/source/How-To-Guides/Working-with-multiple-RMW-implementations.rst)。

## 在 Ubuntu 重跑

先在正在运行的版本目录执行 `bash stop_current_trial.sh`，等待仿真关闭；不要同时运行两套。

```bash
cd ~/DASE7503/gamefield/mecanum/navigation_reverse_speed_20261118
bash run_comparison_trial.sh optimized
```

程序启动 Gazebo、导航和记录器，随后自动搬运 D、B、A、C。为减轻软件渲染对启动的影响，RViz 晚 45 秒打开。结束后窗口保留，可查看四个落点；当前终端 Ctrl+C 关闭本次仿真。另一个终端可在同目录运行 `bash stop_current_trial.sh` 停止整套仿真。

如回到旧版，在停止本版之后进入 `../navigation_optimized_20261118`，运行它的 `bash run_comparison_trial.sh optimized`。

## 动作与速度

- D、B 从东侧正向进入。
- A、C 从西侧倒着进入，目标朝向始终朝西；允许少量航向修正，不再主动掉头 180 度。
- 空车导航上限 0.30 m/s；载货 0.24 m/s；精确进架、退架、落位 0.10 m/s。
- 导航接近目标时，根据剩余路径长度逐渐减速，末段约 0.08 m/s；精确对准控制还会随误差缩小而减速。
- 四轮速度合成限制为 9.5 rad/s，低于现有模型关节的 10 rad/s。因此斜向同时走时达不到 0.30 m/s；这不是程序漏设速度。
- 碰撞监视仍在最终速度输出前，可进一步减速或停车。

速度上限是仿真设定，不是电机实测性能。需要运控同学确认实车最大轮速、载货制动和加速度，再进行实车调参。

## 摄像头限制

目前按仅车头摄像头考虑。本版二维码和最后对准仍使用模拟输入，其中近距位姿来自 Gazebo 真值。A、C 倒入时，前摄像头看不到身后货架，不能把仿真成功当成真实视觉对准成功。实车应验证“先识别/估计货架位置，再倒车依靠里程计和雷达闭环”，或保留正向视觉进架，或增加后向传感器。

## 验证文件

每次结果在 `results/optimized_日期_时间/`：

- `summary.json`：四架是否全部在绿色区、接触检查、离地高度、路线长度、转角和耗时。
- `speed_summary.json`：A/C 倒车指令和位移证据、进架转角、输出速度与轮速上限。
- `trajectory.jsonl`、`commands.jsonl`、`audit.json`：可复查的原始数据。
- `mission.log`、`stack.log`、`recorder.log`：任务及软件日志。启动失败的目录保留，不计入完成速度比较。

代码分工：`sim_rack_mission.py` 决定任务阶段和目标朝向，`drive_policy.py` 定义速度约束，`drive_governor.py` 在速度平滑后实施约束，随后仍经过原有避碰监视。模型与物理碰撞形状未修改。
