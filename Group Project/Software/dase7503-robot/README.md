# DASE7503 最终软件

本目录为 2026-11-26 成果封存：第五轮自主程序、现车 1.8 rad/s 上限固件、0.55 m/s / 1.7 rad/s 遥控和当前仿真。

最终现场运行 `run_20261126T021058_809019Z`：START 至完成 179.296867 秒；代码关键指纹匹配。

- 自主：`scripts/full_mission.sh`、`tools/full_mission`、`ros_ws/src`、`navigation/dase7503_nav`。
- 固件：`firmware/chassis_lift`；末版 yaw 上限1800，原遥控文档中的1700是当时板端快照，遥控请求仍为1700。
- 通用遥控与布局：`tools/keyboard_teleop`。Mac 专用入口在相邻 `../MotionControl/MacTeleop`。
- 仿真：`simulation/navigation/run_simulation.sh`，以及 `simulation/foxglove`。
- [最终运行与恢复说明](../../Deployment/Final/运行与恢复说明.txt) · [总报告](../../Docs/FinalReport/DASE7503_项目总结报告.docx)。

`docs` 中日期性的内容是历史设计和调试说明，不能用“当前”等旧措辞替代最终运行指南。保留回归测试和必要辅助模块以便复现。Git 元数据仍保留历史及现有 worktree 关联；未推送、未改写提交历史。
