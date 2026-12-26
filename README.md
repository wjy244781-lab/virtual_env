# VirtualEnv · 机器人激光雷达与 IMU 仿真

在静态三维场景中输入机器人初始位姿和六自由度机身速度，获取激光点云、IMU 和位姿真值。仿真采用纯运动学，允许穿墙、升降和自由旋转。环境仍会遮挡射线。默认仓库的内部尺寸为 **32 m × 20 m**，墙高 4 m，中心位于世界原点。东西向主通道宽 5 m，南北向通道宽 4 m。

## Ubuntu 22.04 与 24.04

| 系统 | ROS 2 环境 | ROS 构建目录 |
|---|---|---|
| Ubuntu 22.04 | Humble，`source /opt/ros/humble/setup.bash` | `build-ros2-humble` |
| Ubuntu 24.04 | Jazzy，`source /opt/ros/jazzy/setup.bash` | `build-ros2` |

在新机器上先安装构建依赖。使用系统编译器和系统 Python，避免 Conda 的库覆盖 ROS 或 Qt。

```bash
sudo apt update
sudo apt install build-essential cmake libeigen3-dev libassimp-dev libyaml-cpp-dev libgtest-dev \
  qtbase5-dev libqt5opengl5-dev libvtk9-dev libvtk9-qt-dev libopenmpi-dev \
  libglew-dev libegl-dev libegl-mesa0 libgl1-mesa-dri python3-yaml
```

使用 ROS 2 时需先安装对应发行版。Ubuntu 22.04 可按 [Humble 官方安装说明](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) 配置 ROS 软件源并安装 `ros-humble-desktop`。已安装 Humble 的机器可直接在项目根目录运行下面的命令。

```bash
# 终端 1，启动带实时三维界面的仿真器
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=86
./run.sh --ros2
```

```bash
# 终端 2，前进 5 秒后停车
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=86
/usr/bin/python3 scripts/send_cmd_vel.py --vx 1 --duration 5
```

Ubuntu 24.04 将两个终端的环境加载命令都换成 `source /opt/ros/jazzy/setup.bash`。两个终端要在同一 ROS 域，仿真测试请选与其他设备隔离的域。复制工程到另一台机器时只复制源码和配置，让新机器重新编译。

## 独立运行

在项目根目录执行以下命令。启动脚本会检查构建配置，增量编译 Release 版本并启动桌面程序。

```bash
./run.sh
```

已编译时直接执行 `./build/virtual_env`。程序初始暂停，先展示一次静态扫描。点击 **转弯演示** 即可按 1.2 m/s 和 0.45 rad/s 运动。勾选 **射线** 查看发射方向，切换 **俯视地图** 查看全局位置。桌面缺少可用的 OpenGL 上下文时，运行 `./build/virtual_env --map-only`。纯终端使用 `--headless`。

| 操作 | 作用 |
|---|---|
| W / S，Q / E，R / F | 按住前后、左右、上升或下降，松开停车 |
| A / D | 左转或右转。可与平移键组合 |
| 空格，Esc | 暂停或继续，停车并暂停 |
| 输入位姿后点击“应用位姿并重新扫描” | 重设位姿、时间、传感器随机序列和历史轨迹 |
| 输入速度后点击“运行” | 按面板命令运动。运行中修改数值，按 Enter 确认 |
| 步进 0.1 s | 暂停并推进 100 ms 仿真时间 |
| 自由视角左键、中键、滚轮 | 旋转、平移、缩放相机 |
| 三维视角 Ctrl + 左键 | 在世界 Z=0 平面选取初始 X、Y，保留输入的 Z 和姿态 |
| 俯视地图左键 | 直接选择初始 X、Y |
| 保存点云 | 将当前完整扫描写入新的二进制 PCD 文件 |

键盘控制会清零并接管面板速度。直接模式下，松键后的首次 IMU 读数包含减速。复位保留速度输入，但需重新启动。画面中橙色曲线代表机器人走过的路径，青色点为世界坐标命中位置。三维视角下，关闭环境图层可单独查看完整点云。俯视图以地面投影为主，省略地面点并对线号抽样。射线只显示接近水平的一部分。显示抽样不影响 API 和磁盘数据。

### 切换仓库大小

默认运行时加载 `scenes/warehouse.yaml`。如需复现原先的 16 m × 10 m 仓库，运行以下命令。

```bash
./build/virtual_env --scene scenes/warehouse_compact.yaml
```

场景文件在启动时加载。修改 YAML 后重新启动程序即可生效。

### 从二维代价地图生成场景

在项目根目录运行以下命令。第一条命令需要 `python3-yaml`，只有更新地图、障碍物高度或配置模板后才需要重新生成。

```bash
/usr/bin/python3 scripts/costmap_to_scene.py
./run.sh --config configs/optimize_costmap.yaml
```

脚本读取 `map/map/cost_map/optimize_costmap.json`，将场景写入 `scenes/optimize_costmap.yaml`。配套的 `configs/optimize_costmap.yaml` 从 `configs/simulator.yaml` 复制传感器、运动和 ROS 2 设置，并使用 `T_w_body` 首帧的 X、Y 和航向角。请用 `--config` 一起加载场景和起点。只指定 `--scene` 会保留仓库的初始位姿。

场景采用地图平面坐标。按 `grid_info[y][x]` 读取，列向 +X、行向 +Y，距离由 `resolution` 换算为米。地面位于 Z=0。脚本将 `probability=100` 的相邻栅格合并为长方体，空闲格 `0` 和未知格 `-1` 均不建墙。二维地图没有高度数据，障碍物默认高 3 m，可用 `--height 2.5` 修改。

重复运行会更新脚本生成的两个 YAML 文件。如需保留手动修改的版本，可用 `--scene` 和 `--config` 指定其他输出路径。用 `--input` 指定其他同格式的 JSON。

## ROS 2 话题

在 `configs/simulator.yaml` 的 `ros2` 段修改话题和坐标系。修改后重启程序即可，无需改 C++ 源码。旧配置没有这一段时，程序沿用下表中的默认值。

| 参数 | 默认话题 | 仿真器方向 | 类型 |
|---|---|---|---|
| cmd_vel_topic | /cmd_vel | 订阅 | geometry_msgs/msg/Twist |
| lidar_topic | /lidar/points | 发布 | sensor_msgs/msg/PointCloud2 |
| imu_topic | /imu/data_raw | 发布 | sensor_msgs/msg/Imu |

运行 `./run.sh --ros2` 时，脚本优先使用当前终端中已加载的 ROS 2 环境。未加载时，Ubuntu 22.04 优先查找 Humble，24.04 优先查找 Jazzy。自动加载仅对该启动进程生效，运行 Python 或 ROS 命令的终端需单独加载环境。

带界面的 ROS 2 模式启动后自动运行，暂停时停止推进传感器时间。纯终端持续运行使用 `./run.sh --ros2 --headless`，按 Ctrl+C 退出。需要限定时长时添加 `--duration 10`。用 CLion 构建时，在加载 ROS 环境后设置 CMake 参数 `-DVE_ROS2=ON -DPython3_EXECUTABLE=/usr/bin/python3`，运行参数加 `--ros2`。

在已加载 ROS 环境并设置了相同域的第二个终端检查节点、点云和 IMU。速度以机身坐标表示，单位分别为 m/s 和 rad/s。仿真器会保持最后收到的命令，使用 `ros2 topic pub` 测试后应发送零速度。Python 脚本正常结束或收到 Ctrl+C 时会自动发送零速度。

```bash
ros2 node info /virtual_env
ros2 topic info /lidar/points
ros2 topic echo /imu/data_raw --once
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 1.0}, angular: {z: 0.2}}'
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{}'
```

- 点云按 `lidar.hz` 发布，默认 10 Hz。`lidar_frame_id` 默认为 `lidar_link`。消息包含原始雷达坐标 x/y/z、intensity、ring、column，以及相对帧首的 time（秒）和 offset_ns（纳秒）。
- IMU 按 `imu.hz` 发布，默认 200 Hz。`imu_frame_id` 默认为 `imu_link`。输出比力和角速度，不提供姿态估计。
- 两路消息都使用本次仿真开始时的 ROS 时间加仿真经过时间。点云戳取扫描起点，IMU 戳取采样时刻。没有额外发布 /clock 或 TF。
- 速度订阅采用 Best Effort、深度 1。点云和 IMU 发布采用 Reliable，队列深度分别为 3 和 100。仿真界面使用最新数据渲染，发布端会发送每一次采样。
- 在本机使用 Fast DDS 传输大点云时，如出现掉帧，可在两个终端启动节点前分别运行 `export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/configs/fastdds_local.xml"`。先将工作目录切到工程根目录。这份可选配置只启用同机共享内存，容量 32 MiB，跨机器通信请保留原来的 DDS 配置。

## 构建与验证

工程使用 CMake 3.22+ 和 C++20，兼容 yaml-cpp 的 `yaml-cpp` 和 `yaml-cpp::yaml-cpp` 两种目标名。传感器计算不需要 ROS、CUDA 或 Embree。以下命令构建并测试独立模式。

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 4
ctest --test-dir build --output-on-failure
```

在 Ubuntu 22.04 上验证 ROS 2、Python 控制和图形界面，可运行以下命令。Jazzy 使用表中对应的环境和目录。

```bash
source /opt/ros/humble/setup.bash
cmake -S . -B build-ros2-humble -DCMAKE_BUILD_TYPE=Release -DVE_ROS2=ON \
  -DVE_GUI=ON -DVE_TEST_EGL=ON -DPython3_EXECUTABLE=/usr/bin/python3
cmake --build build-ros2-humble --parallel 4
ctest --test-dir build-ros2-humble --output-on-failure
```

`ros2_topics` 检查速度订阅、点云字段、时间戳和 IMU 数值。`ros2_cmd_vel` 启动独立的仿真器和 Python 进程，通过专用测试话题发速度，再从真值文件检查运动与停车。两项测试使用 ROS 域 87，并为 Fast DDS 指定同机共享内存配置。

也可以在项目根目录使用 Docker 复现 Ubuntu 22.04 + Humble 构建。镜像构建过程会编译桌面和 ROS 2 目标并运行测试。容器默认无窗口，无需映射显示器或显卡。

```bash
docker build -f docker/humble.Dockerfile -t virtual-env:humble .
docker run --rm virtual-env:humble ./build-ros2-humble/virtual_env --ros2 --headless --duration 1
```

CLion 打开根目录的 CMakeLists.txt，运行目标选 `virtual_env`。如已有构建缓存记录了另一台机器或路径，创建一个指向新目录的本地 CMake 配置，例如 `build-local-debug`。Debug 默认给射线计算和采样启用优化，完整单步调试可配置 `-DVE_FAST_DEBUG=OFF`。

在无桌面服务器上，可用 `-DVE_GUI=OFF` 单独构建计算核心和命令行工具，省去 Qt、VTK 和图形依赖。禁用单元测试时设置 `-DBUILD_TESTING=OFF`。桌面构建中的 `--view-png` 使用 VTK 9.1、GLEW 和 Mesa 的无显示器 EGL 上下文，支持此组合时可额外配置 `-DVE_TEST_EGL=ON` 验证离屏三维渲染。

## 数据采集

以下命令从项目根目录运行。录制使用空目录，已有数据不会被覆盖。默认点云约占 60 MB/s，长时间录制前请检查磁盘空间。

### 固定位姿扫描

```bash
./build/virtual_env --scene scenes/room.yaml --pose 0 0 0.37 0 0 0 --scan --out output/static
```

标准房间墙面为 X、Y 等于 ±5 m 的四个平面。此时雷达原点为 (0, 0, 1) m，水平正前方射线测距为 5 m。要直接验证水平线，可将配置中的 `angles_deg` 设置为 `[0]`。静态扫描不推进时钟，IMU 与真值 CSV 仅含表头。

### 移动采集

```bash
./build/virtual_env --headless --duration 2.6 \
  --pose -2 -1.55 0.28 0 0 8 \
  --velocity 1.2 0 0 0 0 0.45 \
  --out output/turn
```

默认采样率下，此命令生成 26 帧点云和 520 条 IMU 数据。省略 `--out` 可只测计算耗时。命令行打印的 `wall_s` 包含录制时间，`scan_mean_ms` 和 `scan_p95_ms` 只统计射线生成、求交和点云整理。未满一整圈时，最后的不完整扫描不输出。

| 文件 | 含义 |
|---|---|
| imu.csv | 纳秒时间、IMU 坐标系比力 ax/ay/az 与角速度 gx/gy/gz |
| ground_truth.csv | IMU 采样时刻机身的世界位置、四元数 xyzw、机身线速度与角速度 |
| scans.csv | 起止时间、有效点数、文件名、参考雷达在世界中的位姿 |
| cloud_*.pcd | 以扫描起始纳秒命名的 PCD 0.7 二进制文件，点按列和线号排列 |

PCD 中 `x y z` 为点发射时刻雷达自身坐标，`dx dy dz` 是校正到帧首雷达坐标系的坐标，`wx wy wz` 是世界坐标。另含 `ring`、`column`、`offset_ns`、`range`、`object_id` 和 `intensity`。点时间为 `start_ns + offset_ns`。物体编号从 0 开始，对应场景 YAML 的列表顺序。强度取物体设定反射率，范围为 0 到 1。

### 导出视图

```bash
./build/virtual_env --duration 2.6 --velocity 1.2 0 0 0 0 0.45 --map-png map.png
./build/virtual_env --duration 2.6 --velocity 1.2 0 0 0 0 0.45 --view-png view.png
```

这两个选项会自动启用离线运行。画面显示最终位姿与最近一帧完整的点云，导出的图片需使用新文件名。

## 调用 C++ 库

链接 CMake 目标 `virtual_env_core`，包含 `<virtual_env/simulator.hpp>`。完整示例见 `examples/basic.cpp`，构建全部目标后在项目根目录运行 `./build/ve_example`。

```cpp
using namespace std::chrono_literals;
ve::Simulator sim(ve::Config::load("configs/simulator.yaml"));
sim.reset(ve::Pose::fromDegrees({-2, -1.55, .28}, {0, 0, 8}));
auto static_scan = sim.scanAt(sim.pose());
sim.setVelocity({{1.2, 0, 0}, {0, 0, .45}});
auto samples = sim.step(100ms);
auto pose = sim.pose();
```

`scanAt` 接收机身位姿，不改变当前仿真状态。`step` 接收整数纳秒或可无损转换的 chrono 时长，返回本步全部完成的 `samples.imu` 和 `samples.scans`。长时间运行应按小步消费，避免一次持有大量点云。一个 Simulator 实例由单个线程驱动，桌面版本在后台计算，主线程读取最新快照并渲染。

## 场景、传感器与约定

- 默认配置为 `configs/simulator.yaml`，通过 `--config` 或 `--scene` 切换。场景路径相对配置文件，外部模型路径相对场景文件。命令行路径相对进程工作目录。
- 世界与机身均使用右手系，机身 X 向前、Y 向左、Z 向上。姿态输入顺序为 roll、pitch、yaw，单位度，旋转顺序为 Rz Ry Rx。速度命令前 3 项为机身线速度 m/s，后 3 项为机身角速度 rad/s。传感器外参描述传感器在机身系中的位姿。
- 纯运动学积分以 1 ms 为最大子步，固定机身速度段用 SE(3) 指数映射。可通过 `max_accel` 和 `max_alpha` 限制速度变化率，默认 0 直接执行。重置时速度从零开始，直接跳变会在第一条 IMU 数据中出现有限差分尖峰。平滑实验可改为 2 和 1.5。
- 默认 64 线、每圈 1800 列、10 Hz，从 +X 向 +Y 扫描。每列同时发射，按列时间查询位姿。同一帧可跨多次速度命令。关闭 `rolling` 后在整圈结束时进行一次瞬时扫描。使用 CPU 三角形 BVH 和 OpenMP 并行求最近命中。量程外无回波，近距离盲区内的物体仍会遮挡后方。
- 默认 IMU 为 200 Hz，含重力比力、旋转安装外参、杆臂的切向和向心加速度。运动学模型只生成刚体运动产生的观测。加速度计与陀螺仪支持固定零偏、每次采样的独立高斯噪声，测距噪声按米配置。默认关闭，随机种子可重复。
- 示例场景包含 box、cylinder 和可旋转物体。圆柱用 64 段近似。模型按米解释，不自动识别原始长度单位。以下为模型场景示例，文件需自行放入相应位置。

```yaml
objects:
  - name: workshop
    type: mesh
    file: models/workshop.obj
    xyz: [0, 0, 0]
    rpy_deg: [0, 0, 0]
    scale: [1, 1, 1]
    color: [0.6, 0.7, 0.8]
    reflectivity: 0.5
```

当前版本不做动力学、碰撞约束、动态障碍、机器人自身遮挡或多回波，也未包含 CUDA 和 OptiX 后端。默认仓库采用车体外观标识位姿，外观不改变六自由度运动。
