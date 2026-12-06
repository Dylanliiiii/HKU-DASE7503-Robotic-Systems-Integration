# 二维码内容保存

复用已有 camera_ros → camera_scan → /perception/qr，只增加文本落盘。
不保存图像、不计算二维码位姿、不发布底盘或升降指令。

默认位置 `/home/ray/dase7503_data/qr/qr_<UTC时间>_<随机编号>.jsonl` 位于树莓派 SD 卡。
每条记录含原始文本、接收时间、图像时间戳、码类型、货架、后缀和格式是否合法。
解码得到但课程格式不合法的非空文本也保存，保留原文便于排查。
`simulated=true` 永远忽略；2 秒内重复的同一结果只写一次，可将重复窗口设为 0 保存每次观测。
每次写入 flush/fsync 成功后才在 `/perception/qr_saved` 发布文件名及记录。
每次运行建立独立文件，不覆盖已有记录；写入失败会报错退出，不给出保存成功消息。

```bash
source /opt/ros/jazzy/setup.bash
source ~/camera_ws/install/setup.bash
source ~/.local/share/dase7503/current/source/ros_ws/install/setup.bash
source ~/dase7503_ws/install/setup.bash
export ROS_DOMAIN_ID=75
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch dase7503_qr_log camera_record.launch.py
```

上述入口启动真实相机、扫码器和日志器，需要摄像头已连接。相机已单独运行时，只执行
`ros2 launch dase7503_qr_log logger.launch.py`，并与相机使用同一 ROS domain。
ROS domain 75 为本次准备的真实相机手动入口；现有后台模拟扫码服务不改动。
本次不将相机采集设为开机自启；验证使用离线二维码图片和隔离话题，结果单独保存。
