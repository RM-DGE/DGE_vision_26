# RobotModel4 v0.71：锯齿波跟踪窗口与三模式发弹

2026-11-23

## 版本范围

普通四板自瞄接入南理锯齿波能力窗口，分离云台控制点和真实板发弹候选。启用入口为 `standard`、`sentry_DGE`。EKF 算法日志版本沿用 v0.62，火控发布版本为 v0.71。

## 跟踪与发弹

- `fire_control.cpp` 移植南理 `get_attack_window` 的四板锯齿波公式，包括加速度主导和速度饱和两段。对几何可用的两组半径分别计算并取较窄窗口；它是简化的 yaw 能力模型，不包含平移引起的额外动态负担或 pitch 能力规划，也没有 MPC/轨迹采样。
- `fire_control.attack_window_deg` 为目标本体总角窗；进入半窗为能力半窗乘以 `1-window_hysteresis`，旧板保留到能力半窗。能力窗口不因滞回而扩大。两板同时出现时保持旧板；失效或越界板不受最小驻留限制。
- 三模式为 `track`、`boundary`、`center`。模式反向切换默认最小驻留 40 ms；目标转速绝对值达到 12 rad/s 进入中心守候，降至 10 rad/s 且半窗口恢复到 3°后才允许退出。窗口持续为零 80 ms 也触发中心守候，这是在南理原版固定转速退化条件上的补充。
- 边界在来板侧，跟随整车平移；参考板按旋转方向到边界的相位距离选择，其实际半径和高度用于构造控制点。中心模式保持中心方位，使用所选高度组的前侧轨道距离解弹道，模式内固定高度组，因而不同高度时可能只等待交替两块板。
- Aimer 每帧只提交一次模式/板选择，弹道迭代中不改变锁板状态。`FirePlan` 分开携带虚拟/真实控制点与真实板候选；每个候选独立迭代自己的命中时刻。真实板和控制点均使用现有弹道模型及现场角度偏置。
- Shooter 不再从 `debug_aim_point` 读取发弹依据。任一模式都需要真实前侧候选；控制指令和最新 IMU 实际姿态必须分别进入同一候选板的双轴接受窗口。边界点已对准但真实板未经过、中心方位过板但高度不符、反馈过期时均不允许发弹。
- pitch 不再乘水平朝向余弦；yaw 保留板边缘投影收窄。容差使用等比缩放至最多 5 m 的坐标，保留仰角方向；超过上限后角窗口不再随距离收窄。真实弹道和候选命中时间继续使用真实距离。
- 普通入口在目标身份变化时清除火控状态；sentry 补盲/转向期间也清除计划。最小驻留不会保留发弹许可。显示用的虚拟点画为十字，不能视作真实板框。

能力参数初值：`max_yaw_speed=3 rad/s`、`max_yaw_acc=100 rad/s²`、`capability_ratio=0.8`；这些来自移植时采用的起始配置，不是本车已测定能力。窗口、驻留、转速恢复阈值和发弹接受宽高需要实机验收后校准。保留最新 IMU 接收年龄 20 ms 的既有约束。

Foxglove `/dge/debug` 新增 `fire_mode`、`fire_reason`、`fire_locked_plate`、`fire_height_group`、`fire_half_window_deg`、`fire_enter_window_deg`、`fire_real_candidates`；发弹诊断包括 `shoot_reason`、`shoot_plate_id`、`shoot_imu_age_ms`、`shoot_yaw_error_deg`、`shoot_pitch_error_deg`、双轴控制点误差和对应窗口。实际射击误差字段来自 Shooter 使用的姿态，区别于原图像时刻的 tracking 误差字段。

验收重点：双板交替不得抢占仍有效的锁板；边界入板不得忽略驻留，越界不得被驻留强留；正反转都在来板侧等待；中心状态对临界转速有恢复滞回；虚拟点单独对准不能发弹；远距离和侧板 pitch 不再额外收紧；失去/重建目标后无旧模式或旧许可残留。

2026-11-20 离线验收完成。`ekf_algorithm` 的 13 组检查与 `fire_control` 的 5 组检查全部通过。火控回归在 daedalus、standard3、sentry、handeye 四份配置下均通过，覆盖正反转等待边界、中心高度组保持、锁板与驻留、真实候选命中时刻及虚拟点发弹门控。修正了锁板用例从进入窗之外初始化的问题，并修复 Foxglove 新字段的 JSON 空值类型冲突。两个运行入口、visualizer 和 Foxglove 的 C++17 语法检查通过，本次修改的 C++ 文件已按仓库 clang-format 统一格式。完整硬件程序链接、实车跟踪表现和命中效果尚待小电脑验收。

## 配置迁移

四份车型配置统一使用 `shoot_width_m`、`shoot_height_m`，填写完整宽高，单位 m。默认 0.12 × 0.08 m 对应单边 0.06 × 0.04 m。`shoot_distance_cap_m=5` 使远距离接受角窗保持 5 m 的等效值，真实距离上的允许偏移会随距离增加。

旧 `shoot_width_small_m` 改为 `shoot_width_m`，移除 `shoot_width_large_m`、`first_tolerance`、`second_tolerance`、`judge_distance`。选板使用 `fire_control` 配置块，旧 `comming_angle`、`leaving_angle` 已移除。现场迁移时保留相机标定、角度偏置和链路延迟参数。

## Foxglove 布局

重新导入 `foxglove_layouts/gimbal_tracking_layout.json`。左侧显示图像、3D 场景和中文火控状态表，右侧八图展示双轴跟踪、双轴发弹误差与接受边界、跟踪半窗口、目标转速、IMU 接收年龄及控制/发弹状态。

图像时刻 IMU 用于原跟踪曲线。发弹误差使用 Shooter 的最新姿态，符号为姿态减候选弹道角。控制点误差为控制指令减同一候选弹道角。窗口与误差均对应状态表中的评估板，切换评估板时可能出现跳变。没有候选评估时发布 null；没有有效 IMU 年龄时也发布 null。

布局字段和原因码说明见 [Foxglove 布局说明](../foxglove_layouts/README.md)。

布局已检查 JSON 结构、11 个面板引用、遥测字段和误差符号，并完成独立代码复核。Foxglove 客户端实际导入与实车显示尚待现场验收。

## 构建与验收

```bash
cmake -S . -B build -DEKF_ONLY=OFF -DTIME_SYNC_ONLY=OFF
cmake --build build --target standard sentry_DGE -j2
```

离线构建使用 `-DEKF_ONLY=ON -DBUILD_TESTING=ON`，测试目标为 `ekf_algorithm_test`、`fire_control_test`。硬件验收需检查正反转、双板交替、中心模式恢复、近远距离及目标重建，记录实际云台能力后调整配置。

## 文件整理

本版本记录工作区中已存在的 `build-time-sync/` 编译产物删除，并加入忽略规则。历史文档与硬件测试保留。构建缓存和临时验证脚本位于被忽略的 `logs/`。
