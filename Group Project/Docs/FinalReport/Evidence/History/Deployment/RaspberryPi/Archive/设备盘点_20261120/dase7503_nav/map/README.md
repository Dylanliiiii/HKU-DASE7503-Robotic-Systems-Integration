# map directory

把建好的地图文件放到这里，文件名用 `map.yaml` 和 `map.pgm`，这样
`navigation.launch.py` 的默认 `map` 参数能直接找到它们。

如果地图放在别处，也可以在启动时用 `map:=` 参数覆盖：

```
ros2 launch dase7503_nav navigation.launch.py map:=/home/ubuntu/dase7503_map.yaml
```
