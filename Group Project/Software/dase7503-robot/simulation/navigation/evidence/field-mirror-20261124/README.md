# 2026-11-24 实际场地布局复跑

按用户确认的 Game Field Map 和现场照片，只镜像货架，保留 START / END。运行入口为 `run_simulation.sh`，VMware Ubuntu 内的 Docker 使用 ROS 2 Jazzy、Gazebo Harmonic，无窗口软件渲染。任务与两个审计均通过，退出码 0。

- 搬运顺序 D → A → B → C，四架全部入绿区并落地。
- START → END 为 85.836 仿真秒，含起步至任务完成 87.560 秒。
- 全程 15.4154 m，搬运最低离地 31.774 mm。
- 1,315,697 条原始接触记录中意外接触为 0，六次静止模拟扫码通过。
- 旧布局 START → END 为 79.408 秒、全程 14.5180 m。两轮环境不同，差值仅为本轮观察。

![实际采样轨迹](trajectory.png)

`summary.json`、`photo_summary.json`、`audit.json` 为原始审计输出；`source_manifest.json` 保留该轮源码校验值；`verification.json` 确认实际首帧货架位置和任务完成事件。源码清单中的测试文件后续增加了 START / END 位置回归检查，运行代码和地图与本轮一致。

完整原始轨迹、接触记录、配置和日志保存在项目本地 `Simulation/左置舵机仿真_20261122/运行记录/货架镜像修正_20261124/Gazebo复跑/`。这里的精简证据不能单独重算全部审计，可运行源码生成新记录。Gazebo 扫码与近距离对准依赖仿真输入，不代表实车验收。
