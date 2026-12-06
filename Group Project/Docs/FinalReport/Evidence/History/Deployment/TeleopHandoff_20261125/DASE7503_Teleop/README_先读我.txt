DASE7503 遥控交接包 · 2026-11-25

用途：给组员接手现有小车，复测键盘遥控、升降和手动扫码显示。
不包含导航、地图、个人 SSH 私钥、自动烧录或整车系统安装器。
代码为本机工作区快照；本次没有连接 Pi，没有烧录或驱动车辆。
电脑支持 Mac / Windows；电脑无需安装 ROS，Pi 的显示节点需要已有 ROS Jazzy。

一、首次使用（先完整解压，不要在 ZIP 内启动）
1. 安装带 tkinter 的 Python 3.10+ 及 OpenSSH 客户端。
   Mac：python3 -m tkinter；Windows：py -3 -m tkinter。应能弹出测试窗口。
   ssh -V 应能输出版本。
2. 小车/Pi 上电，等待约 40–60 秒。连接现场 Wi-Fi：dase7503-pi。
   Wi-Fi 密码请向车主另行获取；交接包不包含密码。
   ping 10.42.0.1（结束按 Ctrl+C）。
3. 首次用 ssh ray@10.42.0.1 登录，向车主核对主机指纹后接受。
   SSH 账户密码与 Wi-Fi 密码不是同一概念；需要车主提供账户访问方式。
   本包不会附带车主私钥。使用组员自己的公钥加入 Pi 的 authorized_keys，
   或使用已经获授权的 SSH 密钥/agent。先验证：
   ssh -o BatchMode=yes -o StrictHostKeyChecking=yes ray@10.42.0.1 "echo SSH_OK"
   必须输出 SSH_OK；仅能输入密码登录还不能启动此 GUI。
   如密钥不是默认位置，启动时加 --identity-file "密钥完整路径"。
4. Pi 沿用现有 ~/dase7503-keys-speed250 目录及 ESP32 USB 连接。
   已部署且遥控正常时不用重装。需要同步本包桥接脚本时，先停车并退出所有
   遥控/导航串口进程，在 Pi 备份原目录：
   cp -a ~/dase7503-keys-speed250 ~/dase7503-keys-speed250.backup-$(date +%Y%m%d-%H%M%S)
   然后在电脑的本包根目录运行（Mac/Windows 均可）：
   ssh ray@10.42.0.1 "mkdir -p ~/dase7503-keys-speed250"
   scp tools/keyboard_teleop/pi/bridge.py tools/keyboard_teleop/pi/pi_diagnostic_bridge.py tools/keyboard_teleop/pi/wheel_map.py tools/keyboard_teleop/pi/teleop_keys_node.py tools/keyboard_teleop/pi/run_teleop_display.sh ray@10.42.0.1:dase7503-keys-speed250/
   不要同时开启导航 ROS 串口桥与键盘遥控；串口只能由一个进程使用。
   firmware/chassis_lift 仅供源码核对，不要为遥控测试盲目重刷固件。

二、每次启动
Mac：双击 start_mac.command；若无执行权限，在包目录运行 bash start_mac.command。
Windows：双击 start_windows.cmd。
也可在包根目录终端运行：
Mac: python3 tools/keyboard_teleop/keyboard.py --host 10.42.0.1 --user ray
Windows: py -3 tools/keyboard_teleop/keyboard.py --host 10.42.0.1 --user ray

先架空车轮，窗口获得焦点，切到英文输入法，等待连接和无故障静止反馈，再点“启用键盘”。
升降需要 v5 身份 DASE7503-PI-KEYS-5 READY；v4 只能开车。
同为 v5 不代表速度参数相同；如报告拒绝速度指令，应核对部署版本，不要反复强行启用。

W/S 前后；A/D 左右平移；Q/E 原地左右转；W+A 等组合斜移；W+Q 等平移加转向。
松开方向键停车。空格停车并禁用键盘；Esc 退出。
空格在已完成抬升的保持状态下保位；若升降动作尚在进行，STOP 会中止动作并产生故障。

1：人工确认平台在最低位后，记录低位初始化（不会自动寻找最低位）。
2：抬升约 2 秒，结束后保持输出。
3：下降约 2 秒，结束后停止脉冲输出。
4：停止升降输出，会取消保持并产生故障；不是普通停车键。
5：复位可恢复升降故障；不能代替确认平台实际位置。

按 1/2/3 前必须启用键盘；桥先停车，约 0.9 秒后发升降请求。
正常 1/2/3 不主动取消启用，升降进行中不允许行驶，动作结束再重新按方向键。
空格、失焦、断联或故障会禁用；排除原因并确认静止后重新点启用。
故障恢复：停车，确认平台实际位置；按 5，人工回到最低位，再启用并按 1。
仍报 output_start_failed 时不要连续尝试承载动作，重启 ESP32 后重新初始化。
“完成/位置”是定时输出与估计状态，没有高度传感器证明真正到位。

三、Foxglove / 扫码（沿用现车已安装服务）
连接 ws://10.42.0.1:8765，导入 foxglove/DASE7503 实车手动台.json。
相机：/camera/image_raw/compressed；实时扫码：/perception/qr。
落盘后：/dashboard/qr_last；新记录保存时 /dashboard/qr_saved 亮约 3 秒。
Pi 日志：~/.local/share/dase7503/qr_log/observations.jsonl。
本包显示节点读取这个文件；不会自行安装相机、扫码器或 qr_logger。
键盘显示 /teleop/* 来自同一 SSH 链路。不要开启实验 camera-jpeg 服务以免重复发布。

原说明称下列服务已自启；本次未登录 Pi，重启后须现场检查：
在 Pi SSH 终端：
systemctl status dase7503-camera dase7503-foxglove --no-pager
systemctl --user status dase7503-qr-logger teleop-display --no-pager
若 teleop-display 不存在或未运行，确认没有同名节点后手动运行：
bash ~/dase7503-keys-speed250/run_teleop_display.sh
每次电脑仍需重开键盘窗口并启用，Foxglove 重新连接。

四、组员稳定性测试（建议记录每项是否通过）
1. 架空：各方向/组合键、单键释放/全部释放、空格、切换窗口。
2. 架空无负载：断 Wi-Fi 后应停，恢复连接后不应自动恢复行驶，需重新启用。
3. 空载低位：1→2→保持→3，至少 10 轮；观察实际机械到位及输出错误。
4. 地面空载短距离、再受控带载；保持随时能够物理断电。
5. 扫不同货架码，确认已保存与 JSONL 实际追加一致。
6. 正常关机再开机 3 次，核对服务、重新连接与重复启动。
记录：电脑系统、时间、电池状态、动作、异常现象、复现步骤。
电脑日志在用户主目录 .dase7503/teleop，可把对应 .log 和 .events.jsonl 发回。

五、说明校正及验证边界
- 当前源代码：平移 350 mm/s，旋转 1200 mrad/s；固件单轮上限 450 mm/s，
  电机占空比上限 0.70。纯斜向理论合成上限约 0.318 m/s；不等于实测地速。
- 旧 README 中“任意升降键都会禁用键盘”已不适用于当前 1/2/3 实现。
- 旧 Mac 入口依赖车主的 Python 3.15 路径、私钥及 host alias，本包使用已有通用版入口。
- 原文的“6.5V以上”、低于5V掉线属于既有现场经验，本次没有测量电池，
  不能当作通用电池充电标准。按现场电池规格充电；软件目前无电压启用门限。
- 原文自启状态、扫码2秒去重以及固件二进制 SHA 本次未从设备核实。
- 已通过：键盘32项单元测试、升降桥7项测试、诊断桥模拟串口、两种桥的升降模拟串口。
- 额外固件状态机回归未通过：原测试 lift_scenarios.cpp:96 仍假定5秒动作，
  当前配置已是2秒，模拟输出迟迟不完成而超时。本包未修改控制逻辑，也不宣称固件全测通过。
- 尚未复测真实车、Windows GUI、Foxglove连接及真实RMT输出。本包是交接快照，不是整机镜像。
