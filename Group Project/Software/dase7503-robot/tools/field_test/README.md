# 实测地图离线规划

实车从 Mac 启动的方法见 [操作说明](../../docs/field_operator.md)。以下工具用于 Ubuntu 的 ROS 2 Jazzy 环境，只计算和绘图，不连接底盘或升降机构；建议在隔离容器内执行。

```bash
source /opt/ros/jazzy/setup.bash
python3 tools/field_test/check_paths.py --output /tmp/dase-abcd-paths
```

默认读取四架计划和实测地图，按 ABCD 顺序依次规划 `approach`（可选）、`scan`、`pickup`、`drop`、`exit` 和 END。取放后使用实际 `cargo_support` 节点更新地图和规划轮廓。仅启动地图与规划节点；不会启动串口、相机、控制器或发布速度。采用独立 domain 84，结束时清理自己启动的子进程。

输出 `paths.json`、每段 SVG、实际 Nav2 参数及节点日志。验证规划动作成功，并检查沿路径采样的名义车身朝向下，带余量的完整轮廓是否与整块占用/未知栅格相交。没有实时雷达、定位误差或 DWB 控制器执行，因此结果不代表实车轨迹已验收。检查程序的服务等待时间仅作用于离线验证，不改变实车任务的等待策略。

`--plan`、`--map` 可指定其他文件；`--start x y yaw` 可替换默认的 2026-11-24 雷达配准起点。当前默认计划共有 19 段路径，C 架含两个接近点，9 个货架场景状态。

`plot_verification.py` 将 Gazebo 记录轨迹与实测地图 Nav2 路径并排输出 PNG/SVG；使用方法及已完成的结果见 [ABCD 离线验证](../../simulation/navigation/evidence/abcd-field-speed-20261124/)。
