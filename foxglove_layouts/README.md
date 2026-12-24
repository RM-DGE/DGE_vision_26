# v0.82 调试布局

连接运行中程序的 Foxglove WebSocket，地址为 `ws://<主机地址>:8765`。在 Foxglove 中导入对应 JSON。下表各布局使用同一份 `/dge/debug` 消息。

| 布局 | 用途 |
|---|---|
| [dge_debug_layout.json](dge_debug_layout.json) | 看原图、3D 场景、整板关联、更新次数和帧率 |
| [ekf_debug_layout.json](ekf_debug_layout.json) | 看灯条端点像素残差、整板 NIS、两组半径、高差和不确定度 |
| [gimbal_tracking_layout.json](gimbal_tracking_layout.json) | 看云台指令、图像时刻姿态、最新 IMU 时效和本帧控制计划 |

## 如何定位一帧问题

先在消息面板查看 `track_id` 和 `frame_status`。初始化帧还没有整板像素校正。换轨时同一车号也会获得新编号，跨轨迹的位移和角度变化不计入跟踪抖动。

| 字段 | 读法 |
|---|---|
| `candidate_count[i]` | 模型板 i 的关联状态，0 表示无可用匹配，1 表示已匹配，2 表示存在竞争观测 |
| `observation_id[i]` | 关联到的跟踪器输入下标，-1 表示未配对。初始化时只标明 0 号板来源 |
| `ambiguous` | 有候选过于接近时置位，受影响的配对会被舍弃 |
| `pixel_residuals[j]` | 灯条 j 的状态、所属板的 NIS 和上下端点各自的 u、v 残差。编号 `2i` 为左灯，`2i+1` 为右灯 |
| `pixel_nis_max`、`nis_threshold`、`nis_active` | 该帧可计算的最大整板 NIS、阈值、门控是否生效。没有可用 NIS 时最大值为 null |
| `ekf_frame_updates`、`ekf_frame_rejected` | 按灯条统计接受数和拒绝数。一块板计两根，未参与判定的灯条不计数 |
| `ekf_updates`、`ekf_dt` | 轨迹累计校正次数（含上帧补入）、本帧预测间隔（s） |
| `state[8]`、`state[9]`、`state[10]` | 0/2 组半径、1/3 组半径和两组高度差（m），对应 `/tracker/target` 的 `radius_1`、`radius_2`、`dz` |
| `geometry_ready` | 两组几何是否确认，顺序为 0/2、1/3 |
| `cov[i]`、`sigma_x`、`sigma_y`、`sigma_z` | 协方差对角元及位置标准差（m） |

残差为实测像素减投影像素。每块板的两根灯条共享一个 8 维 NIS，按整板接受或拒绝。本帧通过的观测合并为一次更新。图上没有曲线时先查灯条的 `status`。暂存与补入的回放字段见 [v0.82 版本说明](../doc/RobotModel4_v0.82.md)。

## 图像和坐标系

- `/camera/image` 是原图，`/camera/annotations` 使用原图像素坐标。`/camera_info` 随图像发布实际宽高和配置内参。`standard` 的 `/detector/result_img/compressed` 显示绘制后的半分辨率画面。
- 3D 面板使用 `odom` 作为固定坐标系。TF 关系为 `odom → gimbal_link → camera_optical_frame`。检测板和模型板的三维位置均在 `odom` 下。显示用位姿解算发生在控制输出之后。
- `/tracker/info.position_diff` 和 `yaw_diff` 是同一条轨迹相邻帧的位置和相位变化。仿真真值可用时，`center_err` 是平面原点对齐后的误差。使用 `yaw_err` 前需核对仿真车体朝向与建轨时 0 号板的定义。

## 云台与控制计划

重新导入 `gimbal_tracking_layout.json`，连接运行程序的 Foxglove WebSocket。左侧为图像、3D 场景和中文火控状态表，右侧为最近 10 秒的八个同步曲线面板。

| 位置 | 左图 | 右图 |
|---|---|---|
| 第一行 | Yaw 指令 / 图像时刻 IMU | Pitch 指令 / 图像时刻 IMU |
| 第二行 | Yaw 发弹误差与接受上下界 | Pitch 发弹误差与接受上下界 |
| 第三行 | 跟踪半窗口 / 新板进入半窗口 | EKF 目标转速，rad/s |
| 第四行 | 最新 IMU 接收年龄，ms | 目标存在 / 计划有效 / 控制有效 / 发弹指令 |

状态表读取 `/dge/debug.fire_status`，沿用 EKF 表的“项目、当前、含义”三列，展示模式、锁定板、中心高度组、真实候选数量、发弹原因、评估板和 IMU 年龄。

- 第一行反馈为图像对应时刻的姿态。第二行发弹误差为最新姿态减候选板弹道角，控制误差为控制指令减同一候选板弹道角，单位均为度。
- 第二行的两条误差曲线需同时处于上下界内。Yaw 使用严格内界，Pitch 包含边界。全部发弹条件还包括有效计划、真实候选、IMU 时效和 `auto_fire`。
- 误差与窗口对应状态表中的“评估板”。未评估候选时显示空值，切换候选时曲线可能跳变。`shoot_reason` 描述当前选出的诊断候选，不是所有候选的拒绝汇总。
- 第三行跟踪窗口使用目标本体半角。它决定跟板范围，与第二行的云台发弹接受角窗含义不同。
- IMU 年龄为主机接收年龄，未获取时显示空值。年龄上限读取运行 YAML 的 `shoot_max_imu_age_ms`，默认 20 ms。
- `fire_plan_valid=0` 时状态表显示“无有效计划”。`target_valid` 可包含暂丢保留目标，`shoot` 表示发送许可。
- Yaw 下界通过现有 Plot 数学修饰符 `.@mul(-1)` 显示。云台调试见 [v0.71 版本说明](../doc/RobotModel4_v0.71.md)。

| 发弹原因码 | 含义 |
|---|---|
| `allowed` | 候选板通过本帧全部检查 |
| `invalid_imu` | 没有有效的最新真实 IMU 样本 |
| `imu_age` | IMU 接收时刻在未来或年龄超限 |
| `disabled_or_invalid_plan` | 总开关、控制许可、计划或角度无效 |
| `no_real_plate` | 没有可评估的真实正面候选板 |
| `plate_off_control_ray` | 控制指令超出候选板的双轴接受窗口 |
| `yaw_error` / `pitch_error` | 最新姿态的对应轴超出接受窗口 |
| `not_evaluated` | 尚未执行发弹评估 |

控制原因 `invalid_bullet_speed` 表示没有有效弹速，`hold` 表示保持选择，`minimum_dwell` 表示等待最小驻留，`plate_entered` 表示进入跟板，`window_empty` 表示边界等待，`speed_degraded` / `zero_window` 表示中心退化条件，`no_target` 表示没有可用目标，`control_ballistic_failure` 表示控制点弹道求解失败，`plate_left_during_solution` 表示锁板在弹道迭代后越过跟踪窗口。
