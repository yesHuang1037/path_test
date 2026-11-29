# 单次路径发布使用指南

该功能根据一张图片地图和一组起终点，依次执行普通 A*、路径化简和 OSQPCorridor 优化。启动时只规划一次，随后默认以 20 Hz 重复发布缓存，供 RViz 和其他 ROS2 节点查看。

## 1. 构建

需要 ROS2 Humble、colcon、Eigen3、OpenCV、yaml-cpp，以及原工程使用的 OSQP / OsqpEigen。请在完整仓库根目录执行，新包直接复用仓库算法源码。

```bash
bash scripts/build_single_path.sh
```

脚本自动加载 ROS2 Humble 并执行 Release 构建，默认使用 4 个编译任务。再次执行同一命令即可增量构建；需要调整并行数时使用 `CMAKE_BUILD_PARALLEL_LEVEL=2 bash scripts/build_single_path.sh`。

输出分别位于 `build-ros2/`、`install-ros2/` 和 `log/single_path/`，与原工程的 `build/` 分开。构建和默认运行均不依赖 `/tmp` 中已有文件；此前 `/tmp/single-path-colcon-log` 只是旧日志，可以按需清理。集成测试使用的临时文件会自行创建，无需预先保留。

## 2. 启动与停止

在仓库根目录打开终端：

```bash
source /opt/ros/humble/setup.bash
source install-ros2/setup.bash

# 启动节点和预配置的 RViz
ros2 launch single_path_publisher single_path.launch.py
```

没有桌面环境时，改用：

```bash
ros2 launch single_path_publisher single_path.launch.py use_rviz:=false
```

每个新终端都需加载上述两个环境脚本；从其他目录运行时，使用 `install-ros2/setup.bash` 的绝对路径。

默认示例使用 `inside_map_clear.png`，分辨率为 `0.05 m/像素`，起点为 `[8.0, 5.0]`，终点为 `[8.0, 10.0]`。这组输入已通过规划测试。

## 3. 修改地图、起终点与频率

先复制安装后的默认配置：

```bash
mkdir -p config
cp install-ros2/single_path_publisher/share/single_path_publisher/config/single_path.yaml config/my_path.yaml
```

编辑 `config/my_path.yaml`，保留其他分组，按需修改以下内容。图片路径相对于这份 YAML，下面的 `../images/inside_map_clear.png` 指向仓库示例地图。也可填写其他图片的绝对路径。

```yaml
map:
  image: ../images/inside_map_clear.png
  resolution: 0.05  # 米/像素
start_m: [8.0, 5.0]
goal_m: [8.0, 10.0]
publication:
  publish_rate_hz: 20.0
  frame_id: map
```

起终点单位为米：图片左下角像素位置是原点，X 向右、Y 向上。仅纯黑像素为障碍，其余灰度可通行。分辨率必须与选点时一致；可用现有脚本选点，再将输出的米制坐标填入 YAML：

```bash
python3 -s scripts/map_point_picker.py images/inside_map_clear.png --resolution 0.05
```

使用新配置启动：

```bash
ros2 launch single_path_publisher single_path.launch.py \
  config_file:="$PWD/config/my_path.yaml" use_rviz:=false
```

修改配置后需停止并重新启动。完整参数模板见 [`single_path.yaml`](../ros2/single_path_publisher/config/single_path.yaml)，其中包含前端代价场、化简阈值、后端求解和走廊参数；修改源码模板后需重新构建才能更新安装配置。

自定义的 `config/my_path.yaml` 修改后直接重启即可，无需重新构建。如果此前已在 `/tmp/my_path.yaml` 保存自己的配置，请先复制到持久目录并核对图片路径，再清理旧文件。

## 4. 查看结果

默认在根命名空间发布以下话题：

| 话题 | 消息类型 | 内容 |
| --- | --- | --- |
| `/search_path` | `nav_msgs/msg/Path` | 原始 A* 路径 |
| `/simplified_path` | `nav_msgs/msg/Path` | 化简后的路径 |
| `/optimized_path` | `nav_msgs/msg/Path` | 后端实际返回的轨迹 |
| `/map` | `nav_msgs/msg/OccupancyGrid` | 规划地图 |
| `/markers` | `visualization_msgs/msg/MarkerArray` | 起终点、实际走廊和状态文字 |
| `/status` | `diagnostic_msgs/msg/DiagnosticArray` | 分阶段状态、原因、耗时和求解器诊断 |


话题采用 Reliable / Transient Local / Keep Last 1，晚加入的订阅者可以读取最近结果。RViz 默认以黄、绿、红显示搜索路径、化简路径和优化轨迹，并显示蓝色走廊边框及状态文字。若自行修改命名空间或重映射话题，需同步调整 RViz 订阅。

## 5. 常见情况

| 情况 | 处理方式 |
| --- | --- |
| 找不到包 | 确认构建成功，并在当前终端执行 `source install-ros2/setup.bash`。 |
| 配置或图片读取失败 | 检查 `config_file`、`map.image` 和 YAML 类型；此类错误会非零退出。 |
| 输入越界或位于障碍内 | 检查米制坐标、分辨率及地图方向；节点保留地图和输入显示，并发布失败状态。 |
| 路径为空、仅有起点或显示 `FAILURE` | 查看 `/status` 的阶段和原因；后续阶段可能未执行，失败时也会保留实际返回的数据。 |
| OSQP 提示未启用 PROFILING | 当前安装不支持 OSQP 内部时间限制；外层迭代预算仍按原实现检查，不是硬实时中断。 |

轨迹非空不代表规划成功，应结合 `/status` 判断；失败结果仅用于观察。发布时间戳不表示轨迹执行时间，参考速度和加速度用于时间分配。

本次已通过 C++ 测试和真实 ROS 集成测试，实测发布频率为 20.00 Hz，并验证了迟到订阅与无桌面启动。RViz 的桌面显示效果尚未进行人工验收。模块说明见 [`SinglePathArchitecture.md`](SinglePathArchitecture.md)。
