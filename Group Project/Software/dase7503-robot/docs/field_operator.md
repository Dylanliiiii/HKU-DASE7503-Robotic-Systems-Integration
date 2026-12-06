# 自己运行实车测试

本入口有两种任务：`run` 执行 **START → D 架现场扫码 → 返回本次起点 → START**，不升降；`run-full` 按老师确认的顺序执行 **START → A → B → C → D → END**，每架完成扫码、进架、抬升、搬运、落架、退出后再去下一架。二维码后缀由相机现场读取和记录，不需要提前填写。用户每次测试前将平台降到最低位，程序不重复询问；只有搬运任务执行低位初始化。

两种任务默认 `commissioning` 上限为 **合成平移 0.35 m/s、转速 1.20 rad/s**，加速度 0.30 m/s² / 0.80 rad/s²；v5 固件已烧录 350/1200、单轮 450、占空比 0.70。首次实车路径建议先用 **`validation`**（0.20 m/s / 0.40 rad/s）确认定位、路径和停车，再切回 commissioning：

```bash
python3 scripts/field_remote.py prepare --speed-profile validation
python3 scripts/field_remote.py run
```

`deploy` 只更新 ROS 软件，不刷底盘固件。平移和转向同时进行时，单轮 450 mm/s 上限仍会按比例缩放，合成速度会低于单独动作。

## Mac 终端

进入项目目录：

```bash
cd "/Users/dylanli/Education/HKU/Courses/DASE 7503/Group Project/Software/dase7503-robot"
```

以下命令直接在 Mac 输入，脚本自动 SSH，不必先手动登录。Mac 先连接树莓派的 `dase7503-pi` Wi-Fi；脚本默认使用 AP 地址 `10.42.0.1`，Mac 上网另走 iPhone USB 共享。树莓派可用于本项目更新时，先更新 ROS 软件；该命令上传源码、在 Pi 编译并检查模块导入，不自动跑整轮演练，不启动车轮，不调用 GitHub Actions：

```bash
python3 scripts/field_remote.py deploy
```

排队时可以提前启动传感器、底盘反馈和导航，底盘保持停用：

```bash
python3 scripts/field_remote.py prepare
```

将车放到起点、朝向 START 二维码并停稳。这个命令会按当前扫描定位，然后自动开始扫码往返；定位后不会再要求人工批准，不重新拟合货架，也不预跑两次路径规划：

```bash
python3 scripts/field_remote.py run
```

四架搬运则使用这一组命令，`prepare-full` 在排队时执行，`run-full` 在车放好后执行：

```bash
python3 scripts/field_remote.py prepare-full
python3 scripts/field_remote.py run-full
```

这两组 prepare 会选择不同的地图配置。四架任务的配置在 `tools/field_test/plan_four_racks.json`；D 架往返配置仍为 `plan.json`。切换任务时先执行对应的 prepare。每次四架任务以四个货架均在初始位置为前提；中途结束后重跑需按实际货架位置调整计划或恢复场地。

完整搬运按 A/B/C/D 排序执行，旧计划的列表顺序不会改变这一规则。四个卸货位按先里后外重新分配给 A/B/C/D，取架坐标、START/END 和速度上限不变。D 架单独往返只用于导航扫码，不是完整搬运任务。

按 **Ctrl+C** 结束任务并停车。也可以在另一终端执行：

```bash
python3 scripts/field_remote.py stop
```

查看服务状态和准备日志：`python3 scripts/field_remote.py status`。切换 USB 直连时添加 `--host 10.12.194.1`，手机热点模式则添加 `--host 当前IP`。独立 `reset` 命令仅清除已停稳、控制板当前故障位已清除的历史故障锁定，不发车；未处理的板端故障仍会拒绝复位。

## Pi 本机终端

更新成功后也可以直接在 Pi 运行，避免运行过程中依赖 Mac 的 SSH：

```bash
cd ~/dase7503_operator/source
bash scripts/field_test.sh prepare
bash scripts/field_test.sh run
# 另一终端停车，或直接 Ctrl+C
bash scripts/field_test.sh stop
```

`prepare` 只需在每次开机后执行一次。`run` 每次按当前起点重新定位，终端显示 WAIT_QR、NAV_START、NAV_ARRIVED_STOPPED 和 MISSION_COMPLETE。日志及轮速、编码器、雷达记录保存至 `~/dase7503_data/field_operator/run_*`。

## 实测入口移除的附加逻辑

- 任务层不再按 0.45–0.65 秒反馈年龄或 AMCL 协方差阈值取消导航、停住等待再重发。
- 删除这条运行链中的 `velocity_guard`、独立 `collision_monitor` 及任务节点的速度转发；Nav2 平滑器直接连接底盘串口桥。
- 导航和二维码等待不设整段倒计时，不再用外层 150 秒进程超时。
- 不因 15 秒位移不足结束任务。使用显式的操作者进度检查插件，不用一个假装很长的超时值。
- 局部规划暂时没有可行速度时输出零速继续等待，不再在 0.3 秒后中止整段任务。这采用 [Nav2 Jazzy 的 failure_tolerance=-1 行为](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_controller/src/controller_server.cpp)。
- 不再重复货架腿拟合、往返预规划，以及导航专用任务的升降初始化。

依然保留实际地图障碍与车身轮廓、Nav2 规划/定位本身、控制板真实故障停机、串口/速度流断联停车，以及 Ctrl+C/stop。没有通路时不会强行穿过障碍；传感器完全失效、Nav2 自身报错或控制板故障仍可能结束任务。

导航动作服务响应等待由 20 ms 调整到 500 ms，DWB 从 20 Hz 调为 10 Hz，速度平滑输出仍为 20 Hz。安装后以新入口为准；旧的手工启动方式默认仍使用原 guarded 模式，避免混用两条速度链。

## 本次验证边界

本轮在 Mac 和隔离的 Ubuntu 虚拟机完成验证，没有连接树莓派、烧录 ESP、实车发车或运行 GitHub 工作流。新入口尚未部署或完成实车试跑。完整记录见 [ABCD 离线验证](../simulation/navigation/evidence/abcd-field-speed-20261124/)。

Gazebo 按 A/B/C/D 完成四架搬运，START 到任务完成 124.088 仿真秒，含起步 125.600 秒，意外接触为 0；0.30 m/s 和 0.60 rad/s 上限通过审计。满足课程 180 秒条件，未达到历史 110 秒优化目标。实测地图使用真实 Nav2 规划器，9 个货架场景状态下的 19 段路径均成功；带余量的车身/载货多边形在路径采样点与整块占用栅格没有相交。该检查采用名义朝向插值，不包含实车 DWB 跟随、定位误差或真实升降。ROS 五包构建、操作者进度插件配置及 ESP32 编译通过。

四架坐标采用 11 月 24 日雷达拟合结果。当前分配给 A、C 的靠里卸货位已分别沿进架反方向内移 0.12 m、0.06 m，以避开实测地图边界，对应退出点同步移动。本次再将 B 卸货/退出点向外移 0.04 m，避免贴近已放置的 A 架；去 C 扫码点前增加两个绕行点，避开保留的地图障碍和 C 架腿。目的地区域、END 二维码位置、实际进架间隙及抬升效果仍需现场核对。

搬运时 `cargo_support` 发布 `/navigation_map`：抬升完成才去掉原位架腿，落架完成才按当时 AMCL 位姿放回架腿。空载/载货多边形同时写入全局和局部代价地图；载货时仅过滤随车四条架腿附近的雷达返回。`/map` 原图和 `/scan` 原始雷达保留，货架相对位姿由取架时的位置估计得到，未测量载物滑动。场景变化和本次计划一起记录到任务日志。

导航动态轮廓与整图更新接口依据 [Nav2 Jazzy costmap 源码](https://github.com/ros-navigation/navigation2/tree/jazzy/nav2_costmap_2d)。此版本没有新增导航/扫码总超时或传感器年龄门控。
