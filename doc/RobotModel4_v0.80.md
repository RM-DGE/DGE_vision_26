# v0.80 四板灯条像素 EKF

> 本文记录 v0.80 的逐灯条更新方案。当前实现和离线验证命令见 [v0.82](RobotModel4_v0.82.md)。

`standard` 和 `sentry_DGE` 都由 `Tracker` 维护一条轨迹。建轨时用一块板的四角点确定车体初值。跟踪时先按整板确定身份，再按灯条上下端点更新同一份 EKF。每帧只关联一次，每根灯条最多校正一次。

## 一帧怎么走

1. 主程序按图像时间戳查询 IMU。查询时扣除 `imu_delay_ms`，EKF 仍用图像原始时间计算帧间隔。姿态不可用时发空指令并跳过该帧。
2. 检测器把四点统一为左上、右上、右下、左下。裁剪图的坐标加回 ROI 偏移，精修完成后刷新几何量。画面中心距离按整幅图像宽高归一化。中心点参与排序，滤波只使用灯条端点。
3. [Tracker](../tasks/auto_aim/tracker.cpp) 给输入列表编号，再筛颜色、四板类型和有效四边形。按优先级、归一化画面中心距离稳定排序。哨兵侧相机在计算偏角前完成选板，主相机按车号和装甲板尺寸接手。
4. 无轨迹时，[Solver](../tasks/auto_aim/solver.cpp) 只解首选板。IPPE 给出初值，固定板倾角和初始半径，用投影残差优化车心与相位。歧义未消除或重投影误差超限时本帧不建轨。成功时把该板定义为 0 号板，分配新的 `track_id`。
5. 已建轨时，[RobotModel::step](../tasks/auto_aim/rmcs_ekf/rmcs_ekf.cpp) 按时间预测一次，使用同车号、同尺寸的观测进行整板关联和逐灯条校正。Foxglove 连接后显示用的位姿在控制结果生成后单独解算，不写入滤波器。
6. [Target](../tasks/auto_aim/target.hpp) 保存状态快照、时间和几何确认结果。外推不改跟踪器。换轨时即使车号相同，选板状态也重新建立。

## 状态与角点

| 下标 | 状态 | 单位 |
|---|---|---|
| 0、1、2 | 车心平面坐标 `cx, cy` 和 0/2 组板中心高度 `z0` | m |
| 3、4、5 | `vx, vy, vz` | m/s |
| 6、7 | 车心指向 0 号板的相位 θ、角速度 ω | rad、rad/s |
| 8、9 | 0/2 组半径 `r0`、1/3 组半径 `r1` | m |
| 10 | 1/3 组相对 0/2 组的高度差 Δz | m |

板号为 `i` 时，`g = i % 2`，`α = θ + iπ/2`。板中心为 `(cx + r[g] cos α, cy + r[g] sin α, z0 + gΔz)`。板坐标系的 x 轴朝车心，板的朝向和车心指向板的相位相差 π。

[投影](../tasks/auto_aim/rmcs_ekf/projection.cpp) 使用光学坐标系、相机五项畸变参数和解析雅可比。板倾角为 15°，灯条长 56 mm，小板和大板的灯条间距分别为 135 mm 和 230 mm。当前模型只跟踪四板车，不把前哨站、基地及大板平衡步兵套入这套几何。

## 配对和更新

[整板关联](../tasks/auto_aim/rmcs_ekf/association.cpp) 在同一先验上评估空配、单板和相邻双板。完整可见角上限为 75°，部署配置取 70°。在这个几何约束下，每组对板最多完整可见一块。检测候选的数量不受两块的限制。

- 评分按左上、左下、右上、右下展开为 8 个像素分量。单板和双板分别使用 8 维、16 维联合负对数似然。双板保留两板共享状态引起的协方差交叉项。每组模型板的创新矩阵只分解一次。
- 双板不能重复使用同一条观测，也不能共用上下端点相同的灯条。近优方案发生冲突时，只提交所有近优方案共同认可的配对。
- 按板号升序校正。板 `i` 的左灯编号为 `2i`，右灯为 `2i+1`。单灯观测为 `[u上, v上, u下, v下]`。接受一根后，下一根用新的状态重算投影和雅可比。状态与 Joseph 形式的协方差同时提交。
- 任意一根通过，本帧就算一次有效更新。整板两根都通过且匹配误差合格，才给该组累计几何样本。半径和高度差还需要满足观察时长、样本数和后验标准差条件。

| 事件 | 结果 |
|---|---|
| 时间戳重复或倒退 | 返回 `ignored`，不推进状态和计数 |
| 有效新帧但没有灯条通过 | 仅保留预测，累计一次未更新 |
| 一根通过、另一根拒绝 | 保留已接受的更新，该板不贡献完整几何样本 |
| 中断超过 0.1 s 或模型发散 | 结束原轨迹，具备有效初值时重新建轨 |
| 侧相机请求切换 | 清空旧计划，等待主相机捕获目标 |

建轨成功计为第 1 帧，连续 5 帧确认。连续未更新次数**超过**配置额度后丢失。确认阶段发生中断时连续计数从头开始。

## 配置入口

| 入口 | 配置 | 下位机 | 单坐标方差 | 暂丢额度 |
|---|---|---|---:|---:|
| `standard` | [standard3.yaml](../configs/standard3.yaml) | 串口 | 40 px² | 15 帧 |
| `sentry_DGE` | [sentry.yaml](../configs/sentry.yaml) | 串口 | 40 px² | 25 帧 |
| `standard` | [daedalus.yaml](../configs/daedalus.yaml) | 共享内存 | 100 px² | 75 帧 |

- `initial_variance` 按上表状态顺序给出初始协方差对角线。平动和转动的连续白噪声按实际帧间隔积分，几何量采用随机游走。
- `noise_observation` 是单坐标方差。40 px² 对应约 6.32 px 标准差，100 px² 对应 10 px。
- `association_gate_px` 是整板候选距离的基础尺度。未确认几何时由预测不确定度适当扩大，扩大项受 `association_max_px` 限制。`association_cost_limit` 控制相对空配的代价，`association_gap` 定义近优方案范围。
- `nis_limit` 为单根灯条的四维 NIS 上限，配置值 13.277。累计有效更新至少 10 帧且经过至少 0.1 s 后启用。预热期间仍输出可计算的 NIS。
- 真机读取串口状态中的弹速。弹速无效或低于 14 m/s 时本帧无控制计划。Daedalus 通过 `daedalus.bullet_speed` 指定仿真值，当前为 24.5 m/s。图像时刻的 IMU 和发弹检查用的最新 IMU 分开读取。

## 编译和验证

在仓库根目录执行。仅验证算法和回放时，依赖 C++17、Eigen3、OpenCV、yaml-cpp 和 nlohmann_json。

```bash
cmake -S . -B build/v080-ekf -DEKF_ONLY=ON -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build/v080-ekf --parallel 4
ctest --test-dir build/v080-ekf --output-on-failure
```

完整工程还使用 OpenVINO、相机 SDK、libserial、libusb 等依赖。要验证 ROS 2 桥接，请先按 [ROS 2 构建说明](../ros2_ws/README.md#3-编译) 加载消息工作区。

```bash
cmake -S . -B build/v080-full -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build/v080-full --parallel 4
ctest --test-dir build/v080-full --output-on-failure
```

按需构建调试程序可执行 `cmake --build build/v080-full --target auto_aim_test auto_aim_debug_mpc`。现场图表见 [Foxglove](../foxglove_layouts/README.md)。离线合成数据能检查配对、状态更新和接口行为，实车精度需要用实际图像与标定结果验证。
