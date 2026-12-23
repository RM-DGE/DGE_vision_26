# RobotModel4 v0.82

四小板模型继续使用 11 维状态。相邻接收间隔之差的平方经归一化指数加权后，乘以角速度二阶矩，加入预测相位方差。该项描述接收间隔波动，无法校准相机和 IMU 的绝对时间偏移。

关联沿用原可见性与像素 RMS 几何匹配。主板和邻板在同一先验下分别计算 8 维 NIS，配置限值为 8。通过的观测合并成一次 8 或 16 维更新。单板超限且去除公共位移后的形状残差满足条件时，仅暂存一帧。下一帧支持同槽运动时，在预测前补入一次。回放字段 `held_slot` 和 `applied_slot` 分别记录暂存与补入。

## 离线复核

从仓库根目录运行，构建目录和新输出文件均放在工程外。记录目录需含原始 config.yaml 与 observations.jsonl。输入字段 algorithm 沿用 RobotModel4_v0.81，执行算法版本为 v0.82。

```sh
cmake -S . -B "$BUILD" -G Ninja -DEKF_ONLY=ON -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
cmake --build "$BUILD" --parallel 4
ctest --test-dir "$BUILD" --output-on-failure
"$BUILD/ekf_replay" "$RECORDING" "$TRACE"
```

对 75 段 Daedalus 记录保留完整历史，逐段比较输出与 phase 参考轨迹的 SHA-256。此检查只能验证实现一致性。

此前连续偏移压力试验在 59 个起点分别注入每帧正负 22 像素的累计水平偏移，持续 3 或 4 帧。按原试验同轨恢复判据，236 例中 0 例恢复。各例共享起点，不能视为独立试验。尚未完成实车验收。
