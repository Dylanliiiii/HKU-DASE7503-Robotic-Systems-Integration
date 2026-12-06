# 照片假设版：双面二维码与 START/END

这是独立派生仿真，操作与假设见上级 `使用说明.txt`。原版历史成绩不是本版成绩。

在已配置 ROS 2 Jazzy / Gazebo Harmonic 的 Ubuntu 中执行：

```bash
bash run_simulation.sh
```

入口生成独立运行副本，使用 ROS domain 76 与本机发现。不能与原版同时运行。
二维码读取仍为模拟几何判断，包含假设的高度/视野；尚未接入真实图像解码。
四架搬运后追加 END 扫码，计时口径分别记录，END 的正式停表规则未确认。

`baseline_sha256.json` 记录此派生版本资产；原历史 `evidence` 仅供参考。
新运行以 `summary.json` 和 `photo_summary.json` 为准。
