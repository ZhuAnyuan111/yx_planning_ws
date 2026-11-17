# 卸载可行性 P0 增强（姿态角扫描 + 关节角二级回退）测试报告

> 归档日期：2026-11-04
> 被测模块：`dump_trajectory_planner` — `CheckReachable`（[dump_feasibility.cpp](../src/dump_feasibility.cpp)）
> 测试类型：离线单元测试（gtest，无 ROS 运行时依赖）+ 离线点阵扫描验证

---

## 1. 背景与改动

针对"卡车停靠完成后接收到的卡车位置偶发 IK 解算不出、判定无法卸载，但人工可正常卸载"的问题，
将卸载点可行性判定 `CheckReachable` 由 **单点 + 固定单一姿态角(-60°) + 无回退** 升级为对齐 MATLAB
`UP.m` 的 **两级回退** 策略：

1. **姿态角扫描**：依次用 `bucket_attitude_sweep_deg`（默认 `[-45,-60,-75,-90]`）调用
   `swing_center_inverse_by_bucket_attitude`，取首个通过关节限位的解；序列为空时退化为单值
   `bucket_attitude_deg`（向后兼容）。
2. **关节角二级回退**：全部姿态角失败且 `enable_joint_angle_fallback=true` 时，用固定铲斗关节角
   `fallback_bucket_angle_deg`（默认 30°）调用 `swing_center_inverse_by_bucket_angle` 兜底。

新增诊断字段：`FeasibilityResult.used_joint_angle_fallback`、`solved_attitude_deg`；
成功时 `reason` 仍精确为 `"reachable"`（兼容既有断言）。

### 涉及文件
| 文件 | 改动 |
|---|---|
| `include/dump_trajectory_planner/dump_feasibility.h` | 扩展 `FeasibilityParams` / `FeasibilityResult` |
| `src/dump_feasibility.cpp` | `CheckReachable` IK 段重写为扫描 + 回退 |
| `src/dump_trajectory_node.cpp` | 加载新 yaml 参数 + 成功日志标注命中模式 |
| `config/dump_trajectory.yaml` | `feasibility` 节新增 3 个可配参数 |
| `test/test_waypoint_generator.cpp` | 新增 5 个 P0 单测用例 |

---

## 2. 测试环境

- OS：Ubuntu 20.04，ROS Noetic
- 构建：`catkin_make -DCATKIN_WHITELIST_PACKAGES="dump_trajectory_planner" -DCATKIN_ENABLE_TESTING=ON`
- 测试构建：`catkin_make tests -DCATKIN_WHITELIST_PACKAGES="dump_trajectory_planner"`
- 机构参数（与 yaml 一致）：boom=6.987, arm=2.797, bucket_tooth=2.359, pivot=(0.09,0.03,0)；
  限位 boom[-25,55] arm[-150,-30] bucket[-135,30]

---

## 3. 测试套件汇总（全量回归）

| 测试二进制 | 用例数 | 通过 | 失败 |
|---|---|---|---|
| test_angle_utils | 39 | 39 | 0 |
| test_cubic_hermite_interpolator | 16 | 16 | 0 |
| test_velocity_estimator | 14 | 14 | 0 |
| test_waypoint_generator | 17 | 17 | 0 |
| **合计** | **86** | **86** | **0** |

> `test_waypoint_generator` 由原 12 增至 17（FeasibilityTest 由 5 增至 10，新增 5 个 P0 用例）。
> 其余套件全部保持通过，**无回归**。

---

## 4. P0 重点用例详解（FeasibilityTest）

判别点经离线点阵扫描标定（见第 5 节），保证"旧策略失败、新策略成功"的确定性。

| # | 用例 | 输入点 (x,y,z) | 参数 | 预期 | 结果 |
|---|---|---|---|---|---|
| 1 | `BackwardCompatible_SweepEmptyNoFallback` | (-11.0, -2.0, -1.0) | sweep 空, fallback 关, att=-60 | 不可达；`used_joint_angle_fallback=false`；reason 含 "IK failed" | ✅ OK |
| 2 | `AttitudeSweep_RescuesPointFailingSingle` | (-11.0, -2.0, -1.0) | sweep=[-45,-60,-75,-90], fallback 关 | 可达；非回退命中；`solved_attitude_deg=-45`；reason="reachable" | ✅ OK |
| 3 | `JointAngleFallback_RescuesWhenAllAttitudesFail` | (-11.0, -4.5, -1.0) | 先 sweep(fallback关)→不可达；再 sweep+fallback(30°) | 可达；`used_joint_angle_fallback=true`；`solved_attitude_deg=30`；解的 bucket 关节角=30° | ✅ OK |
| 4 | `FallbackToggle_ChangesReachability` | (-11.0, -4.5, -1.0) | 同点：fallback 关 vs 开 | 关→不可达；开→可达 | ✅ OK |
| 5 | `FallbackWorksWithoutSweep` | (-11.0, -4.5, -1.0) | sweep 空, fallback 开(30°) | 可达；`used_joint_angle_fallback=true` | ✅ OK |

### 既有用例（保持通过）
`EnvelopePrefilter_TooClose` / `_TooFar` / `_TooHigh` / `_Disabled`、`ReachablePoint_TypicalUnload`。

### 详细运行日志（FeasibilityTest）
```
[ RUN      ] FeasibilityTest.EnvelopePrefilter_TooClose
[       OK ] FeasibilityTest.EnvelopePrefilter_TooClose (0 ms)
[ RUN      ] FeasibilityTest.EnvelopePrefilter_TooFar
[       OK ] FeasibilityTest.EnvelopePrefilter_TooFar (0 ms)
[ RUN      ] FeasibilityTest.EnvelopePrefilter_TooHigh
[       OK ] FeasibilityTest.EnvelopePrefilter_TooHigh (0 ms)
[ RUN      ] FeasibilityTest.EnvelopePrefilter_Disabled
[       OK ] FeasibilityTest.EnvelopePrefilter_Disabled (0 ms)
[ RUN      ] FeasibilityTest.ReachablePoint_TypicalUnload
[       OK ] FeasibilityTest.ReachablePoint_TypicalUnload (0 ms)
[ RUN      ] FeasibilityTest.BackwardCompatible_SweepEmptyNoFallback
[       OK ] FeasibilityTest.BackwardCompatible_SweepEmptyNoFallback (0 ms)
[ RUN      ] FeasibilityTest.AttitudeSweep_RescuesPointFailingSingle
[       OK ] FeasibilityTest.AttitudeSweep_RescuesPointFailingSingle (0 ms)
[ RUN      ] FeasibilityTest.JointAngleFallback_RescuesWhenAllAttitudesFail
[       OK ] FeasibilityTest.JointAngleFallback_RescuesWhenAllAttitudesFail (0 ms)
[ RUN      ] FeasibilityTest.FallbackToggle_ChangesReachability
[       OK ] FeasibilityTest.FallbackToggle_ChangesReachability (0 ms)
[ RUN      ] FeasibilityTest.FallbackWorksWithoutSweep
[       OK ] FeasibilityTest.FallbackWorksWithoutSweep (0 ms)
[  PASSED  ] 10 tests.
```

---

## 5. 离线点阵扫描验证（救回能力量化）

- 扫描范围：x∈[-11,-4]，y∈[-5,5]，z∈[-1,4]，步长 0.5 m
- 对照：旧策略（单 att=-60、无回退）vs P0 策略（sweep=[-45,-60,-75,-90] + 关节角30回退）

| 指标 | 数量 |
|---|---|
| 被**姿态角扫描**救回的点 | **903** |
| 被**关节角回退**再救回的点 | **463** |

### 典型判别样本
```
[SWEEP] pt=(-11.00,-2.00,-1.00)
  旧(单-60): reachable=0  reason=IK failed: triangle cosine out of range
  P0       : reachable=1  fallback=0  att=-45.0  reason=reachable
  P0 joint(deg): swing=10.46 boom=13.39 arm=-33.25 bkt=-25.14

[FALLBACK] pt=(-11.00,-4.50,-1.00)
  旧(单-60): reachable=0  reason=IK failed: triangle cosine out of range
  P0       : reachable=1  fallback=1  att=30.0  reason=reachable
  P0 joint(deg): swing=22.38 boom=2.01 arm=-30.18 bkt=30.00
```

> 扫描探针为一次性验证程序，验证完成后已删除，不纳入构建。

---

## 6. 结论

- **功能正确**：P0 两级回退按预期工作，5 个新增用例全部通过，覆盖了向后兼容、扫描救回、
  关节角回退救回、回退开关、无扫描兜底等关键路径。
- **无回归**：全量 86 个用例通过，既有可行性/航路点/角度工具/插值/速度估计套件均未受影响。
- **收益显著**：离线扫描表明，相对旧单姿态角策略，P0 在该点阵内额外救回 1366 个原本被误判
  "不可达"的点（扫描 903 + 回退 463），与"人工可卸"的能力对齐。
- **可配置可回退**：通过 yaml 将 `bucket_attitude_sweep_deg` 留空且 `enable_joint_angle_fallback`
  置 false，即可完全恢复旧行为。

### 后续可选增强（P1/P2，未在本次实现）
- z 高度多档容差扫描（规避 RTK 高度偏差导致的候选点集体不可达）
- 停靠位姿稳定门控（N 帧滤波，消除停靠瞬间位姿抖动误判）
- 单点模式邻域候选搜索（无远点时的几何兜底）
- feasibility 与 waypoint 侧关节限位统一
