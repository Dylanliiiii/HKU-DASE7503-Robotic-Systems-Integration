# 左置舵机版

L02 保留两侧舵机安装孔。此版使用左置支架。

# 小车升降台 URDF

`urdf/car.urdf` 引用同一软件包里的 `meshes/`，导入时请保留整个 `car_lift_description` 文件夹。直接使用 ROS 2 时，可把文件夹放入工作区的 `src/`，用 `colcon build --packages-select car_lift_description` 安装。

几何来自当前已保存的 `car.SLDASM`，参考姿态为 `05_Drag_Lift`。四个轮子各有旋转关节，顶板有独立的 `lift_platform` link，板面碰撞体随 `lift_joint` 沿 Z 轴移动。行程采用原 Gazebo 项目的 0–95 mm，0 对应当前保存的姿态。剪叉、齿条和齿轮以参考姿态显示，升降运动由等效直线关节驱动。质量、惯量和轮胎碰撞体用于仿真近似。

## 在 Gazebo Harmonic 试升降

先启动空场景。

```bash
gz sim -r empty.sdf
```

在另一个终端进入本文件夹，生成可独立加载的 URDF 并载入小车。小车出现后，执行最后两行，分别抬升 45 mm 和降回零位。

```bash
tmp_dir=$(mktemp -d)
python3 prepare_gazebo_urdf.py "$tmp_dir/car.urdf"
ros2 run ros_gz_sim create -name mycar -file "$tmp_dir/car.urdf" -z 0.035
gz topic -t /lift_height -m gz.msgs.Double -p 'data: 0.045'
gz topic -t /lift_height -m gz.msgs.Double -p 'data: 0.0'
```
