# 树莓派部署材料

此处保存项目相关源码、参考资料、测试记录和备份。Mac 网络连接工具及 SSH 私钥仍在
课程目录 `Environment/raspberry-pi`，没有移动到代码仓库。

- [导航配置](导航配置_新车_20261120/更新与验证结果.txt)：`dase7503_nav`，新车几何、Nav2、雷达 TF 和限速链路。
- [路线与扫码准备](任务准备_20261120/准备结果与下一步.txt)：仿真路线参考包、`dase7503_qr_log`、SD 卡落盘验证。
- [ROS 串口适配](串口适配_20261120/实现与验证结果.txt)：`dase7503_chassis_bridge`，v2 速度/反馈、超时、故障锁存与重连测试。
- [实车连接检查](实车联调_20261120/连接检查与遥控说明.txt)：热点 SSH、真实 v2 ID/STATE、Mac 键盘入口及现场反馈日志。
- `Archive/设备盘点_20261120`：更新前设备盘点和旧导航源码。

树莓派已部署位置保持不变：

```text
/home/ray/dase7503_ws/src/dase7503_nav
/home/ray/dase7503_ws/src/dase7503_qr_log
/home/ray/dase7503_ws/src/dase7503_chassis_bridge
/home/ray/dase7503_assets/route_reference_20261120
/home/ray/dase7503_data/qr
```

新收到的运控交接包在 `../../Software/MotionControl/DASE7503_navigation_handoff`。
串口适配器现已安装，通过伪串口验证了导航候选速度到 v2 协议的链路。
现场已识别真实 ESP32 v2 固件并检查静止反馈，Mac 键盘窗口已连接；ROS 适配器的实车联调仍待完成。本次没有刷写 ESP32。
当前实车准备状态及速度目标以 `../../Docs/Integration/当前项目状态_20261120.txt` 为准。
日期目录中的报告是当时的快照，其中“尚未取得运控代码”等描述不代表最新状态。

- [人工搬架路线实测](路线实测_20261120/操作说明.txt)：仿真地图、D→A→B→C、v4实机桥、人工确认、D缺架模式与当前雷达方向修正；已完成静止接管，实跑待验收。
- [现场网络（Pi AP）](现场网络_20261124/README.md)：树莓派开机自动开 `dase7503-pi` AP（5 GHz ch36），Mac 连 `10.42.0.1`；含 `enable/disable` 切换热点、Mac 双链路设置、实测延迟与回滚。给其他 agent 的交接见 [现场网络_20261124.txt](../../Docs/Integration/现场网络_20261124.txt)。
