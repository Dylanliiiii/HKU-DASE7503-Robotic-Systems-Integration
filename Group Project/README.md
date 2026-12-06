# DASE7503 小组项目最终封存

2026-11-26：手动与自主均完成课程 demo，操作者确认小组作业满分。
自主正式最后一轮日志 **179.30 秒**，同版本此前 **172.12 秒**。
默认版本为 Pi 的 `round5-t3c0p2kx`；第六轮中止后已回退。固件为现车 1.8 rad/s 上限版，遥控仍请求 1.7 rad/s。

## 从这里开始

- [项目总结报告 PDF](Docs/FinalReport/DASE7503_项目总结报告.pdf) · [可编辑 Word](Docs/FinalReport/DASE7503_项目总结报告.docx)：要求、成果、机械重构、控制原理、迭代、运行和面试表达。
- [运行与恢复说明](Deployment/Final/运行与恢复说明.txt)：遥控、自主、Foxglove、仿真及 Pi 恢复命令。
- [遥控迭代记录](Docs/FinalReport/遥控迭代记录.txt) · [自主导航迭代记录](Docs/FinalReport/自主导航迭代记录.txt)。
- [最终源码](Software/dase7503-robot/) · [最终固件与部署](Deployment/Final/) · [当前仿真](Software/dase7503-robot/simulation/)。
- [最终机械模型](Hardware/Robot/car2025_lift_design_variant/)：所有内部文件完整保留，整车入口 `car.SLDASM`。
- [课程要求](Docs/Rules/) · [证据](Docs/FinalReport/Evidence/) · [清理清单](Docs/FinalReport/清理清单.json)。

现有 Mac 遥控仍使用课程目录 `Environment/raspberry-pi/键盘遥控.command`；Type-C 加 `--host 10.12.194.1`，AP 使用 `10.42.0.1`。
软件、机械、报告交付 ZIP 位于 `Delivery`，不含个人 SSH 私钥。

历史文档与截图只用于复盘。当前操作以本页和最终运行指南为准。最终代码已与树莓派运行指纹核对；本次没有重新驱动小车、重刷固件或修改 Pi 服务。
