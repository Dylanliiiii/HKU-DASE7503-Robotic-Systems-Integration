这里不附送或自动加载仿真地图。启动导航时必须显式提供地图 YAML。

先尝试经过现场尺寸、原点和朝向核对的已有地图；定位误差无法满足要求时，使用
`slam.launch.py` 与真实 `/scan`、`/odom` 建图。导航和 SLAM 不同时发布 map → odom。

保存真实地图的示例（传感器接入并建图后执行）：

```bash
mkdir -p ~/dase7503_maps
ros2 run nav2_map_server map_saver_cli -f ~/dase7503_maps/arena
```

当前仿真的世界坐标、START/END/货架坐标不能直接当作实车地图坐标。
