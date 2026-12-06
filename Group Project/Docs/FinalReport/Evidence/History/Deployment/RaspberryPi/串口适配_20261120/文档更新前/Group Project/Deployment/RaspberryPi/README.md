# 树莓派部署材料

此处保存项目相关源码、参考资料、测试记录和备份。Mac 网络连接工具及 SSH 私钥仍在
课程目录 `Environment/raspberry-pi`，没有移动到代码仓库。

- [导航配置](导航配置_新车_20261120/更新与验证结果.txt)：`dase7503_nav`，新车几何、Nav2、雷达 TF 和限速链路。
- [路线与扫码准备](任务准备_20261120/准备结果与下一步.txt)：仿真路线参考包、`dase7503_qr_log`、SD 卡落盘验证。
- `Archive/设备盘点_20261120`：更新前设备盘点和旧导航源码。

树莓派已部署位置保持不变：

```text
/home/ray/dase7503_ws/src/dase7503_nav
/home/ray/dase7503_ws/src/dase7503_qr_log
/home/ray/dase7503_assets/route_reference_20261120
/home/ray/dase7503_data/qr
```

新收到的运控交接包在 `../../Software/MotionControl/DASE7503_navigation_handoff`。
本次只审查代码及整理 Mac 文件，还未把它接到导航输出或刷入 ESP32。
当前实车准备状态及速度目标以 `../../Docs/Integration/当前项目状态_20261120.txt` 为准。
日期目录中的报告是当时的快照，其中“尚未取得运控代码”等描述不代表最新状态。
