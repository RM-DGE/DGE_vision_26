# RobotModel4_v0.62：统一 Tracker 生命周期

日期：2026-11-15。解决独立恢复管理器绕过原 `max_temp_lost_count`、确认帧不连续，以及部分更新成功仍被另一套质量计时判失效的问题。保留 v0.61 的像素 EKF、几何学习和预测选板，由 Tracker 统一管理目标生命周期。

## 当前流程

1. 合法装甲板经 Solver 和初值验收后创建 Target，计第 1 个确认帧。连续达到 `min_detect_count` 才进入 tracking。
2. 跟踪中至少一个端点对通过更新、且模型未发散，本帧就算成功，失帧数清零。其他板未关联或另一端点对被拒绝，不否定已接受的更新；几何学习仍有自己的质量要求。
3. 无检测、无关联、歧义跳过和全部更新被拒绝，统一累计连续无更新帧。确认期中断还会清零确认数，在额度内保留同一个 Target。
4. 超过 `max_temp_lost_count` 才 LOST；模型发散立即 LOST。重新捕获时创建新 Target，速度、P、更新计数和几何确认按原初始化重置。优先级切换也重新确认。
5. 图像输入中断仍由 `max_frame_gap_s`（默认 0.1 s）处理；重复或倒序时间不消耗失帧。全向转向保留原 switching 等待流程。

| 配置 | 连续确认帧数 | 允许连续无更新帧数 | 进入 LOST |
|---|---:|---:|---|
| `standard3.yaml` | 5 | 15 | 第 16 帧 |
| `sentry.yaml` | 5 | 25 | 第 26 帧 |
| `daedalus.yaml` | 5 | 75 | 第 76 帧 |

没有独立的 0.5 s 恢复计时。`Target::converge()` 直接使用模型原有判据，不再叠加 health/reliable。收敛与目标是否暂存是两个不同问题。

## 文件和记录变化

- 删除 `tasks/auto_aim/rmcs_ekf/recovery.hpp`、`recovery.cpp` 及 CMake 引用；移除候选拟合、预测副本、快照导入和 `recovery:` 配置。
- 修改 `target.*`、`tracker.*`，清理 `rmcs_ekf.*` 中失效接口及诊断字段；补充原 `tests/ekf_algorithm_test.cpp`，没有新增测试源文件。
- `tools/ekf_record.hpp` 发布 `RobotModel4_v0.62`、schema 2；删除健康/候选/接管字段，记录 `converged/diverged/no_update_frames`。
- Foxglove 状态表移除恢复管理器信息，继续显示接受/拒绝、连续未更新、几何学习和收敛；保留两份当前布局、五个曲线面板、3D 及旧布局备份。
- 同步 [EKF 技术文档](EKF技术文档.md)、[仿真测试指南](https://github.com/RM-DGE/DGE_vision_26/blob/582a214c273bad888244ebdecf8bed47697e64f5/doc/EKF仿真测试指南.md) 和旧版本文档的适用范围。旧报告中的观测结果、版本和配置快照不改写成新版本。

本版不调整 Q/R、初始几何 P、关联或 NIS 数学，也不修改 Aimer 的切板计算。构建程序仍使用原名字，Linux 操作沿用 [指南第 0 节](https://github.com/RM-DGE/DGE_vision_26/blob/582a214c273bad888244ebdecf8bed47697e64f5/doc/EKF仿真测试指南.md#0v062-本轮怎么复测)。

## 代码风格

本版发布后按仓库 `.clang-format`（与 SP25 相同）统一了 18 个 EKF 相关 C++ 文件：展开拥挤单行、统一命名空间与初始化列表换行、调整头文件顺序，并把新增头文件的 `#pragma once` 改为工程原有的 `#ifndef` 保护宏。只改排版和注释，不改状态、协方差、关联、NIS 或选板数学；`configs/standard3.yaml` 中未提交的现场参数未纳入本次整理。

## 验证范围

算法修改后，10 组检查覆盖失帧阈值、连续确认、单端点/部分板更新、NIS 全拒绝、发散、输入时间、重建和优先级切换；保留几何学习与正反转选板检查。Foxglove 发布文件语法编译通过。

完整回放使用已有 A/B 共 8498 帧，与原 v0.61 的状态、P、关联和 aim 逐帧一致，外层状态按修正规则变化；两段仍分别有 3485/3135 帧有效 aim，覆盖四板。数据与统计见 [指南第 6.10 节](https://github.com/RM-DGE/DGE_vision_26/blob/582a214c273bad888244ebdecf8bed47697e64f5/doc/EKF仿真测试指南.md#610-v062tracker-统一生命周期2026-11-15当前)。这次完整回放是在修改版本标识前完成；发布时额外核对除版本常量外源码指纹相同，不重写旧 manifest。

发布构建和 10 组检查通过；额外使用已有记录前 8 帧确认终端输出 `RobotModel4_v0.62`，manifest 为同一标识、schema 2，且新字段存在、恢复字段已移除。这 8 帧仅核对发布标识与记录格式，不充当新的完整算法验收。

发布核对材料放在 `logs/v062_release_validation/`；完整回放材料在 `logs/tracker_lifecycle_validation/`，均不加入 Git。未编译完整硬件主程序，未同步小电脑，未验收真实云台闭环。指南第 6.8 节已发现的 Aimer 窗口/迭代问题仍留作独立修复。
