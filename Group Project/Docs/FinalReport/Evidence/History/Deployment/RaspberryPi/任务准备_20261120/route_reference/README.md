# 最新仿真的路线参考包

来源：Mac `Group Project/Navigation/新车前置雷达_20261120` 最终通过版本。
树莓派位置：`/home/ray/dase7503_assets/route_reference_20261120`。

包含：

- `mission_plan_reference.json`：START、END、四架位置，D→A→B→C 搬运顺序，
  每架两个扫码候选面、投放和退出目标；标明仿真世界与仿真地图坐标。
- `maps/competition_car1.yaml` 与 `.pgm`：2 cm 分辨率仿真静态地图。
- `algorithms/`：原全向路径跟随、路线策略、速度包络、制动及雷达几何纯函数。
- `evidence/`：89.736 s 版本的任务事件与验收摘要，保留来源便于对照。
- `simulation_only/`：原任务及辅助代码的非执行参考副本；依赖 Gazebo 真值/挂接。

树莓派上已有可运行的 Nav2 地图/定位/规划配置；本包补齐任务目标和原策略参考。
它没有被自动加载到实车导航。现有地图可以先核对现场尺寸、原点和朝向，再决定试用，
如果定位效果不够再现场建图，不预设一定需要重建图。

地图本身不等于完整任务：仿真还用 mission_support 动态加入未搬/已放的货架障碍，
有自定义全向跟随器、真值对准和理想升降挂接。仅加载 PGM 不会复现整套 89.736 s 行为。
实车需要真实雷达障碍、任务状态、承载轮廓切换、底盘反馈和升降接口。
物理地图配准、真实二维码全文尚未填入，不能把仿真坐标或 `_SIMULATION` 文本直接当实测值。

相机只负责解码和保存内容，不承担定位。历史源文件中的 camera alignment/adapter 注释
仅是旧仿真说明，已被当前职责约定取代；实车对准采用路径、雷达与里程计，尚待对接验证。
二维码双面可用于选择更近且可达的扫码停靠面，无需视觉位姿。

可独立运行的算法检查，不依赖 ROS、Gazebo 或电机：

```bash
cd ~/dase7503_assets/route_reference_20261120/algorithms
python3 -m unittest -v test_drive_policy test_holonomic_follower test_alignment_policy test_lidar_geometry
```

实车当前默认控制器仍是 Nav2 DWB；原全向跟随纯函数只是同步在此，尚未替换实车控制器。
90 s 目标保留，但需取得运控代码并测出真实速度、反馈、对位和升降时间后重新验收。
