# tasks/auto_aim/mpc：MPC 轨迹规划框架（设计稿）

> 状态：**设计稿 / 接口草图**，暂不加入 CMake，也不被 `standard`、`sentry_DGE` 调用。

## 1. 范围

本目录负责把“Aimer 已经算出的瞄准参考”变成“云台可执行的平滑 yaw/pitch 轨迹和速度、加速度前馈”。

职责边界：

| 模块 | 负责 | 不负责 |
|---|---|---|
| Tracker / EKF | 目标状态估计与预测 | 选板、轨迹整形 |
| Aimer | 选板和每个时刻的瞄准角参考 | 控制轨迹、发弹许可 |
| **MpcController** | 约束下的轨迹跟踪、速度/加速度前馈、求解状态 | 选板、目标估计、发弹判断 |
| Shooter | 基于真实姿态的最终发弹门控 | 控制轨迹 |
| CBoard / 下位机 | 接收控制帧、执行云台控制 | 视觉决策 |

MPC 的第一版只使用两个独立的 1D 双积分模型：

```text
yaw:   x = [angle, angular_velocity]^T,  u = angular_acceleration
pitch: x = [angle, angular_velocity]^T,  u = angular_acceleration
```

其中 `x0` 必须是实际测得的云台状态，不再像旧 `planner` 那样使用参考轨迹的起点充当初始状态。

## 2. 数据流

```text
              Target（EKF 预测）
                     │
          Aimer 选板 / 参考适配器
                     │
          ReferenceTrajectory（H+1 个点）
                     │
GimbalState ───────► MpcController ─────► MpcPlan
(yaw,pitch,rates)       │                    │
                 ┌───────┴────────┐           │
                 ▼                ▼           ▼
            Yaw 轴 MPC       Pitch 轴 MPC   io::Command
                 │                │           │
                 └───────┬────────┘           ▼
                         └──────────► Shooter 发弹门控
                                              │
                                           CBoard
```

MPC 核心不包含 `Target`、`Aimer` 或 `Shooter` 类型，只接收纯数据。Aimer 适配器放在本目录的后续实现里，负责按 Aimer 的同一套选板规则生成参考轨迹。

## 3. 目录规划

| 文件 | 状态 | 作用 |
|---|---|---|
| `README.md` | 当前 | 框架和接口约定 |
| `types.hpp` | 当前 | 数据契约：配置、参考、状态、计划、状态码 |
| `controller.hpp` | 当前 | `MpcController` 公共接口 |
| `reference.cpp` | 待实现 | 从 Target/Aimer 生成 `ReferenceTrajectory` |
| `controller.cpp` | 待实现 | 时间检查、限制检查、调度 yaw/pitch 求解、组装 `MpcPlan` |
| `solver_tinympc.*` | 待实现 | TinyMPC 后端封装 |
| `model.*` | 待实现 | 双积分模型和约束，第一版无 yaw/pitch 耦合 |
| `tests/` 或 `tests/mpc_algorithm_test.cpp` | 待实现 | 独立离线测试，不依赖相机/串口 |

旧的 `../planner/` 是 SP25/TinyMPC 的移植，保留作对照，不在本框架中修改。`src/auto_aim_debug_mpc.cpp` 是旧的 `EXCLUDE_FROM_ALL` 调试入口，没有接入 `standard`/`sentry_DGE`。

## 4. 接口约定

### 时间

- 全部时间使用同一条 `steady_clock` 时间轴，字段为 `timestamp_ns`。
- `ReferenceTrajectory::plan_time_ns` 是第 0 个控制量的执行时刻；`samples[k].timestamp_ns` 应等于 `plan_time_ns + k * config.dt`。
- `samples.size()` 必须等于 `config.horizon + 1`；`samples[0]` 对应当前执行时刻，不再使用“过去 0.5 秒”的历史段作为 `x0`。
- 参考角是**已经包含弹道和飞行时间补偿后的瞄准角**；如果未来时刻无法得到有效参考，适配器应把它标成无效，而不是静默保持上一块板。

### 输入

`ReferenceTrajectory`：

- 每个样本包含 `yaw`、`pitch`、`armor_id`、`valid`。
- `armor_id` 用于诊断换板；MPC 核心不重新选板。
- 匀速旋转的换板可以发生在时域内，因此参考轨迹允许每个样本使用不同 `armor_id`。

`GimbalState`：

- `valid`、`timestamp_ns`、`yaw`、`pitch`、`yaw_rate`、`pitch_rate`。
- `valid == false` 时控制器直接返回 `state_unavailable`，不做“用参考状态冒充实际状态”的回退。
- 第一版 `yaw_rate/pitch_rate` 的来源可以是连续 IMU 四元数差分；若下位机以后上报角速度，则直接使用。

### 输出

`MpcPlan`：

- `valid` 与 `status`：只有完整、有限、满足约束的解才置为有效。
- `yaw,pitch`：`plan_time_ns` 时刻的控制角。
- `yaw_velocity,pitch_velocity`：对应角速度前馈。
- `yaw_acceleration,pitch_acceleration`：对应角加速度前馈。
- `armor_id`、`solve_time_ms`：诊断信息。
- **不包含 `fire` 或 `shoot`**；发弹最终仍由 Shooter 基于实际姿态判断。

`Status`：

| 状态 | 含义 |
|---|---|
| `ok` | 求解有效 |
| `not_run` | 尚未执行 |
| `invalid_config` | 时间步、时域、限制或代价参数非法 |
| `invalid_request` | 参考点数量、时间戳、状态时间戳不一致或输入非有限 |
| `reference_unavailable` | 参考轨迹中存在无效点 |
| `state_unavailable` | 实际云台状态缺失或过期 |
| `solver_failure` | 求解器返回失败/非有限结果 |
| `timed_out` | 超过配置的求解时间预算 |

### 配置

`MpcConfig` 包含：

- `dt`、`horizon`、`timeout_ms`；
- 每轴 `max_acceleration`、`max_velocity`；
- 每轴 `angle`、`rate`、`acceleration` 代价权重。

第一版初值：`dt = 0.01 s`、`horizon = 80`（0.8 s），具体 `max_acceleration`、`max_velocity` 和权重必须来自实车/台架测量，不在代码里写死。默认值故意不构成可运行配置；空限制应被 `invalid_config` 拒绝。

## 5. 控制流程

1. Aimer 完成本帧选板；参考适配器沿时域生成 `H+1` 个瞄准角，必要时包含换板。
2. 读取实际 `GimbalState`，检查时间戳、有限性和是否过期。
3. 校验参考点数、时间戳间隔、`dt`、限制参数和代价权重。
4. 分别求解 yaw、pitch 两个 1D MPC；状态为 `[angle, rate]`，输入为 `acceleration`，限制为加速度和速度边界。
5. 只输出当前时刻（`k=0`）的角、速度、加速度作为 `MpcPlan`。
6. 调用方把 `MpcPlan` 转成 `io::Command`；`control` 仅在计划有效且目标未失效时为真。调用方自行决定失败时是回退 Aimer 直接指令还是停控。
7. `Shooter` 继续作为最终发弹门控，不使用 `MpcPlan` 替代它。

## 6. 求解器和模型

- 第一版沿用 yaw/pitch 解耦的线性双积分模型；不使用 6 自由度云台、摩擦、非线性或 yaw/pitch 交叉耦合。
- 求解器后端首选 TinyMPC（仓库已有 `../planner/tinympc`），通过 `solver_tinympc.*` 封装在内部；后续可替换为 OSQP/其他 QP 后端。
- `x0` 使用实际状态；若未来实测表明需要输入延迟，再把延迟状态或延迟步数加入模型，而不是先写死。
- 有限时域只保证当前问题求解；终端代价/终端集是否加入由实测决定。没有稳定性证明前，不把“有限时域 MPC”写成全局稳定保证。
- 不在第一版加入 jerk 限制、yaw-pitch 耦合、tube/robust MPC、学习模型或换板特判。

## 7. 线程与耦合

- `MpcController::plan()` 是同步、无阻塞、无内部线程、无静态状态的纯调用；便于离线回放和单元测试。
- 第一版由调用方在主循环里调用（帧率 30–60 Hz）；只有实测证明帧率不足时，才考虑独立 100 Hz 控制线程。线程方案需要单独设计目标快照、过期检查、串口写者唯一性和 race 测试。
- 当前 `standard`、`sentry_DGE` 不引用本目录；本目录不加入 `tasks/auto_aim/CMakeLists.txt`，也不改 `src/`。

## 8. 失败与安全规则

- 任何配置、参考、状态、求解失败都返回 `valid=false` 与明确 `status`，不返回半残计划。
- 保存 `solve_time_ms` 和 `sequence`，调用方可判断是否超时以及是否重复使用旧计划。
- 控制器不发送命令；调用方必须只在计划有效时发送控制。`auto_fire` 与 Shooter 门控保持不变。
- 真机调试默认 `auto_fire=false`，先关发射、限幅、限速、急停可用，再验证闭环。

## 9. 验收框架

### 离线与单元测试

- 双积分模型、约束、代价和梯度的数值检查；
- 加速度/速度边界不被超过，输出有限，状态码正确；
- 参考点数量、时间戳、非有限输入、过期状态、求解超时和失败注入；
- 相同输入重复执行结果一致；不依赖相机、串口或全局变量；
- 求解耗时 P99 记录（第一版目标 2–3 ms 内，留出控制周期余量）。

### 实车分层验收

1. **控制层（无需目标真值）**：发已知 yaw/pitch 阶跃和正弦，记录实际 IMU 四元数与指令，测上升时间、超调、稳定时间、延迟、实际最大角速度/加速度，反推模型限制。
2. **瞄准层（需要独立目标运动参考）**：转台编码器、靶车遥测或外部标定相机给目标真值；对比 4/8/12 rad/s 正反向匀速旋转下的 yaw/pitch 误差、换板过渡和错板/丢失。
3. **发弹层**：先 `auto_fire=false` 验证安全门控，再在安全条件下实弹验证误发、发弹窗口、命中率、击杀时间。
4. **对比基线**：同一批观测/同一场景下与 Aimer 直接控制+现有前馈比较，不用“用了 MPC”本身作为验收通过理由。

## 10. 实施顺序

1. 保持本目录设计稿和接口（当前）。
2. 提取 Aimer 的无副作用参考生成函数，写 `reference.cpp`；先做离线参考轨迹测试。
3. 实现双积分模型、yaw/pitch 求解器和 `MpcController::plan()`；加独立离线测试。
4. 用已有 `EkfRecorder`/回放数据跑参考轨迹和计划；确认求解耗时、约束和稳定性。
5. 只对 `standard3` 做影子模式（计算但不发送），再上台架；`sentry_DGE` 暂不接入。
6. 实车进入闭环前完成控制层和瞄准层验收，最后才接实弹；失败时退路和回滚策略在集成前写清。

## 11. 尚未定案

- 参考轨迹里每步换板还是固定当前板：倾向按 Aimer 的同一规则逐步选板，避免匀速旋转漏板。
- `yaw_rate/pitch_rate` 从 IMU 差分还是等 C 板上报角速度；短期先用差分，需测噪声。
- 求解器后端是否完全独立于旧 `tinympc` 库，还是直接链接已有 TinyMPC 库。
- 时域长度、终端代价、速度上限和代价权重只能在阶跃/匀速旋转台架数据后定。
