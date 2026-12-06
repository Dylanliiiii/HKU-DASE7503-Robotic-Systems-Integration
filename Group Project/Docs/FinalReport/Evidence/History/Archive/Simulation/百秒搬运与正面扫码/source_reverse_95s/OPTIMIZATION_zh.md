# 搬运路线优化版

## 版本保存

- 原版 Ubuntu 目录仍为 `/home/dase7503/DASE7503/gamefield/mecanum/navigation`。
- 优化版为旁边的 `/home/dase7503/DASE7503/gamefield/mecanum/navigation_optimized_20261118`，没有覆盖原版。
- 本目录中的 `navigation_baseline_20261118_2008.tar.gz` 是修改前的完整备份，含导航程序和小车网格。
- 备份 SHA-256：`8e0fdde45ea9652c968089632688488413fdd9c3cb85315d382bfbc2ca31a6e4`。
- `baseline_manifest.json` 记录原版各文件校验值。测试结束后的核对结果另见测试报告。

## 路线改在哪里

搬运顺序仍为 D → B → A → C，四个落点、进架方向、车速限制和避碰参数保持一致。

原来 A、C 抬起并退离货架原位置后，也被要求先去场地中部的中间点，再去绿色区域。现在 A、C 直接把自己的落点作为下一个导航目标。Nav2 仍根据地图、实时雷达和载货后的外廓规划、避让；“直接给落点”不等于强行走直线穿过障碍物。

D、B 附近仍有其他未搬走的货架，所以继续使用原来的中间通道。A 的进架朝向与 D、B 不同，进架前必要的约 180° 调头保留，不能把所有转动都当作多余动作。

载货后尺寸仍按货架外廓处理。没有通过缩小碰撞模型、关闭避碰、瞬移物体或提高速度得到更快结果。

## 在 Ubuntu 重新运行

先停止上一次测试，避免同时运行两套导航。打开 Ubuntu 终端：

```bash
cd ~/DASE7503/gamefield/mecanum/navigation_optimized_20261118
bash stop_current_trial.sh
bash run_comparison_trial.sh optimized
```

程序会启动 Gazebo、导航、记录工具，完成初始化后自动搬运四个货架；每次从新的场景开始。完成后保留 Gazebo 窗口，方便检查。按启动终端中的 Ctrl+C 可以退出这一轮及其后台进程。若由后台启动，也可以在新终端运行 `bash stop_current_trial.sh`。

同一套记录条件下运行旧路线：

```bash
cd ~/DASE7503/gamefield/mecanum/navigation_optimized_20261118
bash stop_current_trial.sh
bash run_comparison_trial.sh baseline
```

这里的 `baseline` 使用原来的路线规则，同时带上碰撞和轨迹记录，便于公平比较。完全原版仍可以在原版目录里按原来的两个终端启动方法运行。

## 每轮结果在哪里

优化版的 `results/日期目录/` 保存：

- `mission.log`：到达、抬起、放下、完成等事件。
- `stack.log`：导航和定位运行日志。
- `trajectory.jsonl`：Gazebo 实际位置轨迹，供路线图使用。
- `audit.json`：场地及四个货架的接触消息、运动距离、姿态等原始统计。
- `summary.json`：四架落点、运输离地、碰撞、耗时、路程检查结果。

仿真用时从模拟 START 事件算到最后一架放下且车辆退出；启动软件和初始化不计入。现实等待时间也单独记录，受虚拟机运行速度影响。比较图绘制的是实际轨迹，不是手画的理想路线。

## 这次验证的范围

验证覆盖当前场景、初始位置、货架尺寸和碰撞几何下的四架搬运。轮子接触地面、升降板承托自己的货架属于正常接触；车撞架腿、碰墙、架子互撞及运输途中触地属于异常。

二维码输入和最后几厘米的对准仍为仿真替代，抬升使用理想连接。真实二维码识别、START/END 识别、雷达安装位姿、运控通信、升降反馈和实车误差仍需联调。本次结果不能视为真车已验证，也不能证明实车满足比赛 180 秒要求。

## 启动可靠性修正

测试时发现重启后残留的后台程序会重复发布仿真时间，干扰定位。优化版增加按所属进程组退出的管理程序，并在导航服务启动前留出初始化时间；测试确认关闭后不会留下本轮导航进程。原版未修改。

记录工具退出前会先取消 Gazebo 订阅，再关闭输出文件，避免后台回调与退出同时发生。最终启动脚本仅为本轮子进程设置 Fast DDS 使用 UDPv4，避开共享内存通道；不会修改 `.bashrc`、系统环境变量或原版启动方式。参考：[Fast DDS 2.14 官方说明](https://fast-dds.docs.eprosima.com/en/2.14.x/fastdds/env_vars/env_vars.html#fastdds-builtin-transports)。

Nav2 的生命周期管理器负责配置和激活各导航节点；这次等待发生在任务开始计时之前。参考：[Nav2 Jazzy 生命周期管理实现](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_lifecycle_manager/src/lifecycle_manager.cpp)。
