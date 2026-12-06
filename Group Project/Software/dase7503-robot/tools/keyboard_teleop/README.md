# 键盘遥控 v4/v5（含手动升降）

电脑使用 Python 3.10+、Tk 和 OpenSSH，树莓派使用 Python 3 和已接好的 ESP32 USB 数据线。本机应能通过已有 SSH 凭据非交互连接树莓派，并在首次登录时由操作者核对主机指纹。

当前遥控目标（2026-11-26）：**平移 0.55 m/s、旋转 1.7 rad/s、斜向约 0.549 m/s**。Pi 遥控桥上限 550/1700；现车导航固件上限 700/1700、单轮 1000、占空比 0.70。已通过软件与静态指令验证，实际地速待现场测试。完整参数、Pi 开机自启和 Demo 流程见 [手动遥控说明](../../docs/manual_teleop.md)。

同一条 SSH → 串口链路既控制底盘，也控制 v5 的升降。**不需要 ROS、Nav2、雷达或定位**；相机扫码和落盘仍由树莓派上的扫码服务独立完成。老师已允许把遥控作为完成任务的备选方案，本入口就是按这个用途维护的。

从仓库根目录执行。现场默认是树莓派自开 AP，地址 `10.42.0.1`；Windows 可以把 `python3` 换成 `py -3`。

```bash
ssh ray@10.42.0.1 'mkdir -p ~/dase7503-keys-speed250'
scp tools/keyboard_teleop/pi/bridge.py tools/keyboard_teleop/pi/pi_diagnostic_bridge.py \
    tools/keyboard_teleop/pi/wheel_map.py tools/keyboard_teleop/pi/update_firmware.py \
    ray@10.42.0.1:dase7503-keys-speed250/
python3 tools/keyboard_teleop/keyboard.py --host 10.42.0.1
```

若平常用 `ssh 用户名@地址`，给键盘程序加 `--user 用户名`。按需提供 `--identity-file`、`--host-key-alias` 或 `--port`，也可以直接使用 OpenSSH 配置中的主机别名。现场按键日志默认保存在用户目录 `.dase7503/teleop`。每次只开一个遥控或 ROS 串口客户端。

## 按键

| 键 | 动作 |
|---|---|
| W/S 或 ↑/↓ | 前进、后退 |
| A/D | 向左、向右平移 |
| Q/E 或 ←/→ | 原地左转、右转 |
| 空格 | 立即停车并禁用键盘，**保持**已抬升的平台 |
| 1 | 低位初始化（人工把平台放到最低位后按） |
| 2 | 抬升（约 2 秒，之后保持脉冲） |
| 3 | 下降（约 2 秒，完成后拉低信号） |
| 4 | 停止升降输出（会取消保持并置升降故障） |
| 5 | 复位可恢复的升降故障 |

数字键只对 `DASE7503-PI-KEYS-5 READY` 有效；v4 板子会提示没有升降接口，只能开车。

## 手动搬运顺序

1. 架空四轮，等待无故障的静止反馈，再点「启用键盘」。
2. 短按 W/S、A/D、Q/E 和 W+A、W+D、S+A、S+D，确认单方向、组合键和松键停车都正常。
3. 把平台人工放到最低位，停稳后按 1；界面显示「低位已初始化」。
4. 按 2 抬升。抬升完成后可以重新点「启用键盘」，抬着平台行驶；板端在升降保持期间允许底盘运动。
5. 到落架点停稳后按 3 下降。下降完成后可继续搬运下一架。
6. 4 或断联会停止升降输出并留下升降故障。停稳后按 5 复位，再重新启用、按 1 初始化。
7. 空格停车、Esc 退出。放回地面前检查单方向、组合键和停车是否符合预期。

## 安全规则

- 任何升降键都会先停车并禁用键盘；升降动作结束后要重新点「启用键盘」才能继续开。
- 升降动作进行中，窗口和树莓派桥都会丢弃底盘速度指令；不要在这一段按方向键。
- 桥在停车后等 0.9 秒再发升降请求；若板端仍回 `chassis_not_settled`，会自动重试一次。仍失败时界面显示原因，重新启用后再按。
- 桥在升降进行中每 250 ms 自动发 `LIFT KEEP`，不依赖窗口是否卡顿；串口断开超过约 0.75 秒，板端会自己停止升降输出。
- 空格是「停车保位」；4 是「停止升降输出」，两者不同。抬着货时优先用空格停车。
- 电压只显示，不再作为启用门限（2026-11-24 与 ROS 桥一致）；电量低时仍应先充电再落地跑。
- 手动模式不会自动读码或判断货架；扫码服务和落盘仍在 Pi 上独立运行，操作者需另开终端确认 `/perception/qr`。这一条尚未做成一键界面。

## 版本与反馈

键盘模式接受 `DASE7503-PI-KEYS-4 READY` 和 `DASE7503-PI-KEYS-5 READY`。身份不同、串口忙或反馈异常时查明原因后复测。使用 `--keyboard-check` 可以只看本机输入，完全不用连接小车；`--diagnostics` 增加状态反馈频率；`--mapping` 另将状态发给同一树莓派上的轮速里程计。

在树莓派上只做静止自检（只发 PLAN 和 STATUS，不驱动电机）：

```bash
python3 ~/dase7503-keys-speed250/bridge.py --check
```

验证命令（在 `Software/dase7503-robot` 下执行）：

```bash
python3 tools/keyboard_teleop/tests/test_keyboard.py
python3 tools/keyboard_teleop/tests/test_lift_relay.py
python3 tools/keyboard_teleop/tests/check_diagnostic_relay.py   # 伪串口，不接实车
python3 tools/keyboard_teleop/tests/check_lift_relay.py         # 伪串口，覆盖 v5 升降
python3 tools/keyboard_teleop/tests/check_gui_flow.py           # 隐藏窗口，走完整 GUI→桥→假板链路
```

## Foxglove 手动台（相机、扫码保存、按键显示）

实车 Foxglove 在 ROS domain 75，连接 `ws://10.42.0.1:8765`。键盘窗口会把当前按住的键通过同一条 SSH 链路发给树莓派桥；桥再用 UDP 转给下面这个节点：

```bash
# 在 Pi 的终端里运行（脚本已设好 ROS_DOMAIN_ID=75）
bash ~/dase7503-keys-speed250/run_teleop_display.sh
```

节点发布：

| 话题 | 内容 |
|---|---|
| `/teleop/key/{w,a,s,d,q,e,k1..k5}` | `std_msgs/Bool`，按下为 true |
| `/teleop/keys` | `std_msgs/String`，当前按键 JSON |
| `/dashboard/qr_last` | `std_msgs/String`，最近一条**已写入 SD 卡**的扫码记录（latched） |
| `/dashboard/qr_saved` | `std_msgs/Bool`，新记录保存后亮 3 秒 |

Foxglove 导入 [DASE7503 实车手动台.json](foxglove/DASE7503%20实车手动台.json)：相机 `/camera/image_raw`、实时扫码 `/perception/qr`、已保存记录 `/dashboard/qr_last.data`，以及按键 Indicator。布局里没有原来的 Teleop/Publish 按钮。

扫码落盘文件：`~/.local/share/dase7503/qr_log/observations.jsonl`。节点只在该文件真正追加新行后才更新“已保存”，不是根据解码消息猜测。

**注意**：按键 Indicator 的配置是按 Foxglove 3.6.1 的字段猜的；若某个键的格子不显示，先在 Foxglove 里手动把该 Indicator 的 topic 指到 `/teleop/key/w` 等，确认数据后再调布局。节点启动前 Pi 的相机/扫码/Foxglove 服务需已在运行。
