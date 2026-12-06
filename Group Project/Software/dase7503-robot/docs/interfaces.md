# 扫码接口初版

话题 `/perception/qr`，消息类型 `robot_interfaces/msg/QrObservation`。这是用于联调的初版接口，改动需通知下游模块负责人。

| 字段 | 含义 |
|---|---|
| `header.stamp` | 观察时间；图像节点保留输入图像的时间戳 |
| `header.frame_id` | 来源相机坐标系；模拟为 `mock_camera`，真实输入通常为 `camera` |
| `raw_text` | 未改写的二维码原始文本 |
| `valid` | 是否符合当前课程文本格式 |
| `kind` | `start`、`end`、`rack` 或 `invalid` |
| `rack` | A、B、C、D；非货架码为空 |
| `team_token` | 货架码下划线后的 4 位字母数字；其他码为空 |
| `simulated` | 模拟发布与测试图像为 true；真实相机启动入口为 false |

课程文件 `Group Project_QR Code and Gamefield` 规定 START、END、RACKA_XXXX 至 RACKD_XXXX。样例为 RACKA_4X6M、RACKB_AM9L、RACKC_K8Y3、RACKD_R983。初版按 4 位 ASCII 字母数字解析，保留大小写；实际发放的码若超出该范围，先对照原要求再调整测试和解析器。

当前没有验证本组专属码值，因此 `valid=true` 只表示格式合法，不表示属于本组。决策模块接入前需配置实际发放给本组的码值。

模拟发布频率为 1Hz，可通过 launch 的 `payload` 参数替换输入。当前每次观察都发布，不做去重；决策状态机不得把连续观察简单当成多个独立动作。图像节点默认最多每秒解码 5 次，来自同一帧的重复文本只发布一次；同一码在后续帧仍会持续发布，跨帧去重由决策状态机按任务阶段处理。

图像输入默认为 `/camera/image_raw`。诊断话题 `/perception/qr_status` 使用 `diagnostic_msgs/msg/DiagnosticArray`，每秒发布一次：有图无二维码为 `no_qr`，解码到文本为 `qr_found`，超过 3 秒未收到图像为 `camera_stale`（ERROR），转换/解码失败为 `decode_error`（ERROR）。`qr_found` 不表示码属于本组，仍需查看具体 observation。无二维码时不复用上次识别结果，下游必须检查帧时间戳与诊断状态，失联时停止使用旧观测。

`decision` 目前只是消息接收示例，不包含路径规划、任务状态机或执行器命令。文本解析和生成图片测试不等于实际扫码验收；老师要求每个二维码解码结果的截图，需在真实摄像头阶段补齐。
