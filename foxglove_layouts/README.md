# v0.82 调试布局

连接运行中程序的 Foxglove WebSocket，地址为 `ws://<主机地址>:8765`。在 Foxglove 中导入对应 JSON。下表各布局使用同一份 `/dge/debug` 消息。

| 布局 | 用途 |
|---|---|
| [dge_debug_layout.json](dge_debug_layout.json) | 看原图、3D 场景、整板关联、更新次数和帧率 |
| [ekf_debug_layout.json](ekf_debug_layout.json) | 看灯条端点像素残差、整板 NIS、两组半径、高差和不确定度 |
| [gimbal_tracking_layout.json](gimbal_tracking_layout.json) | 看云台指令、图像时刻姿态、yaw 发弹判断、控制前馈和本帧控制计划 |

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
| 第二行 | Yaw 发弹误差与容差 | 相邻指令变化与跳变门限 |
| 第三行 | Yaw / Pitch 角速度前馈，rad/s | EKF 目标转速，rad/s |
| 第四行 | 车心水平距离与远近容差阈值，m | 目标存在 / 计划有效 / 控制有效 / 发弹指令 |

状态表读取 `/dge/debug.fire_status`，沿用 EKF 表的“项目、当前、含义”三列，展示计划状态、所选板号、发弹原因、评估板、Yaw 容差、相邻指令变化和车心水平距离。

- 第一行反馈为图像对应时刻的姿态。第二行左图显示当前姿态与预测指令的 yaw 差值，单位为度；右图显示相邻两帧指令的 yaw 变化与门限。
- Shooter 先要求目标已确认（`tracking`）；`detecting` 和 `temp_lost` 期间即使 Aimer 继续输出角度，也禁止发弹。yaw 误差必须严格小于容差；相邻指令变化在普通模式下必须小于两倍容差，旋转模式下普通或旋转分支任一通过即可，因此实际门限为 `max(18°, 2×容差)`。不再判断 pitch，也不单独检查最新 IMU 的有效性或接收年龄。
- 容差按距离选择 `first_tolerance` / `second_tolerance`（阈值为 `judge_distance`）；目标转速绝对值大于 1.5 rad/s 时，容差再乘 `1 + 0.4 × (|ω| - 1.5)`，最多翻倍。
- 误差与容差对应状态表中的“评估板”。未评估时显示空值，换板时曲线可能跳变。
- 第三行显示当前预测指令的角速度前馈，单位 rad/s，尚未经过串口量化。
- 第四行左图显示当前车心水平距离和 `judge_distance`，用于观察远近容差切换；`shoot_distance_m` 不是弹道距离或板心距离。
- `fire_plan_valid=0` 时状态表显示“无有效计划”。`target_valid` 可包含暂丢保留目标，`shoot` 表示发送许可。
- Yaw 下界通过现有 Plot 数学修饰符 `.@mul(-1)` 显示。

| 发弹原因码 | 含义 |
|---|---|
| `allowed` | 当前 yaw 与相邻指令变化均通过检查 |
| `disabled_or_invalid_plan` | 总开关、控制许可、目标或有效瞄准点缺失 |
| `not_tracking` | 目标尚未确认或暂时丢失观测，允许跟随，禁止发弹 |
| `yaw_error` | 当前姿态的 yaw 误差不小于容差 |
| `command_jump` | 相邻指令 yaw 变化不小于对应门限 |
| `not_evaluated` | 尚未执行发弹评估 |

控制原因 `invalid_bullet_speed` 表示弹速无效，`no_target` 表示没有目标，`no_solution` 表示无法得到有效解，`track` 表示跟随所选实体板。
