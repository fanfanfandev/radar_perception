# radar_perception

`radar_perception` 是一个基于 ROS 的毫米波雷达感知节点，用于解析雷达 `PointCloud2` 数据，并输出可视化结果与速度信息。

## 功能简介

- 解析毫米波雷达点云数据
- 过滤无效检测点
- 发布 RViz 可视化 Marker
- 估计雷达自运动速度
- 导出雷达原始数据到 `csv`

## 订阅与发布

订阅话题：

- `radar_points` (`sensor_msgs/PointCloud2`)

发布话题：

- `radar_markers`
- `radar_vel_x`
- `radar_velocity`

## 使用方法

编译：

```bash
cd ~/radar_ws
catkin_make
source devel/setup.bash
```

运行：

```bash
roslaunch radar_perception radar.launch
```
