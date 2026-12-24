# 哨兵电控数据与 ROS 2 导航桥接

日常运行 `standard` 无需加载 ROS 2。只有编入桥接的 [sentry_DGE](../src/sentry_DGE.cpp) 会在启动时创建发布节点，导航可以随时启动或退出。

## 1. 数据流

```text
电控 → 串口 → CBoard ┬→ 本地姿态缓存、状态 → 自瞄
                     └→ 最新样本 → ROS 2 发布线程 → 导航

电控 ← 同一串口 ← CBoard::send ← 自瞄主循环
```

[CBoard](../io/cboard.cpp) 独占串口，先更新本地数据。串口回调尝试复制一份最新样本给[桥接线程](../io/ros2/mcu_ros_bridge.cpp)。如果桥接正在取样，回调就放弃本次转发。DDS 初始化和发布在独立线程中完成，发布时已释放样本锁。

导航停读或 DDS 发布阻塞时，两个话题都可能晚到或跳帧。自瞄发指令无需等待导航。哨兵没有 ROS 控制订阅，也不订阅导航示例产生的 `/enemy_status` 和 `/autoaim_target`。请勿让第二个程序同时打开同一串口。

## 2. 话题

默认值见 [sentry.yaml](../configs/sentry.yaml) 的 `ros2` 节。

| 话题 | 消息类型 | 频率与 QoS | 内容 |
|---|---|---|---|
| `/mcu/imu` | `sensor_msgs/msg/Imu` | 上限 200 Hz，best effort，深度 5 | 新姿态四元数，坐标系 `imu_link` |
| `/mcu/status` | `sp_msgs/msg/McuStatus` | 20 Hz，reliable，深度 1 | 弹速、模式、射击模式、FT 角、在线标志和 IMU 年龄 |

- `header.stamp` 对应主机收到电控帧的时刻。IMU 只在收到新样本时发布，角速度和线加速度的协方差首项为 -1。当前没有里程计或底盘雷达数据输出。
- 第一帧状态到达前不发布状态。此后重发最近状态时保留原时间戳，状态帧间隔达到 200 ms 时 `online=false`。该标志仅反映状态帧。导航还需检查时间戳和 `imu_age_ms`，未收到过 IMU 时后者为 `1e9`。
- 桥接未编入、配置错误或发布线程退出时，导航收不到新数据。运行日志中的 `[ROS2] MCU -> navigation` 表明两个发布者已经创建。

## 3. 编译

在 Ubuntu 22.04 或 WSL 的 Bash 终端从项目根目录运行。脚本使用本机 ROS 2 Humble 和 colcon，将消息包编译在 `~/dge_vision_ros2_ws`。

```bash
bash ros2_ws/build.sh
source ~/dge_vision_ros2_ws/install/setup.bash
cmake -S . -B build/ros -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
cmake --build build/ros --parallel 4 --target sentry_DGE mcu_ros_delay_test
```

确认 CMake 输出 `ROS2 found: building io_ros2 bridge`。如果找不到依赖，仍能编译不带桥接的哨兵程序。运行带桥接的程序前也要加载消息工作区。DGE 和 SP25 都定义了 `sp_msgs`，同一终端只加载当前工程的工作区。

## 4. 无硬件回环

在本机启动模拟电控，使用同一份哨兵配置和同一套桥接实现。测试不打开串口，不发送控制指令。

```bash
source ~/dge_vision_ros2_ws/install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=73
./build/ros/mcu_ros_delay_test -m=loopback -c=configs/sentry.yaml -d=10 -r=1000
```

`-d` 指定测试秒数，`-r` 指定模拟 IMU 的输入频率。测试报告两路消息从样本接收到订阅回调的延迟，包括等待定频发布的时间。两路都有数据且最终状态在线时返回 0。另一个终端可以使用同一工作区和本地域旁听。

```bash
source ~/dge_vision_ros2_ws/install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=73
ros2 topic echo /mcu/status --once
```

`-m=real` 会独占配置中的真实串口，只读电控数据。哨兵运行期间，导航直接订阅话题即可，无需另起测试程序。
