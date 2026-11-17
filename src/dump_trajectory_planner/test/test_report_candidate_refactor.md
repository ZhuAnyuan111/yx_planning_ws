# 候选卸载点生成重构（方向解耦 + 外伸距离参数化）测试报告

> 归档日期：2026-11-04
> 被测模块：`dump_trajectory_planner` — `GenerateUnloadCandidates`（[waypoint_generator.cpp](../src/waypoint_generator.cpp)）+ `SelectUnloadPoint`（[dump_trajectory_node.cpp](../src/dump_trajectory_node.cpp)）
> 测试类型：离线单元测试（gtest，无 ROS 运行时依赖）+ 离线方向符号一致性探针

---

## 1. 背景与改动

针对"卡车停靠完成后偶发判定无法卸载、但人工可正常卸载"的问题，在 P0 可行性增强（姿态角扫描 +
关节角二级回退）之上，进一步重构**候选卸载点生成逻辑**，修复结构性根因：

- **旧逻辑**：候选 = 远点→近点线性插值、z=近点 RTK 高度，且**强制要求近远点都有效 + 距离≥0.5m**，
  否则退回单点 `CheckReachable` 一票否决。
  - 缺陷①：无远点 → 无候选 → 单点失败即中止；
  - 缺陷②：候选跨度被远点距离噪声牵着走。
- **新逻辑（方向解耦 + 外伸参数化）**：近/远点**只用于计算航向**（连线优先 β=atan2(far−center)，
  无远点回退 RTK β=180−α）；候选 = `卡车中心 + 方向 × 外伸距离参数`，沿中心线由远及近展开：

  ```
  s_i = extension · (1 − (i/(count−1))^exp)
  point_i = center + s_i · (cos yaw, sin yaw),  z_i = center_z
  ```

  index 0 = 远端（s=extension），index count−1 = 中心（s=0）。`exp=2.5` 远端密集（远端先触可达域
  边界，加密提高边界判定精度），`exp=1` 退化为线性等间距。

### 安全约束（硬）
- **外伸 clamp 到框内**：`extension ≤ truck_box_length/2 − inset`（默认 5/2−0.3=2.2m），候选沿车厢
  纵轴、横向严格在中心线 → 保证不出框。
- **方向符号一致性**：连线 β 与 RTK β 必须同向（center→far），否则候选反向伸到车头/车外（见第 5 节）。
- 命中点仍走下游 `ComputeMiddleUpXY` + 关节限位校验（安全链不变）；逐点 `CheckReachable`（含 P0）
  仍是可达权威。

### 涉及文件
| 文件 | 改动 |
|---|---|
| `include/dump_trajectory_planner/waypoint_generator.h` | 新增 `GenerateUnloadCandidates` 声明 + 文档注释 |
| `src/waypoint_generator.cpp` | 新增 `GenerateUnloadCandidates` 纯函数实现（非负/非法指数/退化保护） |
| `include/dump_trajectory_planner/dump_trajectory_node.h` | 新增 3 成员 `unload_extension_m_ / unload_extension_inset_m_ / candidate_far_dense_exp_` |
| `src/dump_trajectory_node.cpp` | `LoadParams` 加载 3 参数；`SelectUnloadPoint` 前置 + 候选生成重写；`PlanWaypoints` 选取条件改为仅 `unload_selector_enable_` |
| `config/dump_trajectory.yaml` | `online_plan` 节新增 `unload_extension_m / unload_extension_inset_m / candidate_far_dense_exp` |
| `test/test_waypoint_generator.cpp` | 新增 9 个 `UnloadCandidateTest` 用例 |

---

## 2. 测试环境

- OS：Ubuntu 20.04，ROS Noetic
- 构建：`catkin_make --pkg dump_trajectory_planner -DCATKIN_ENABLE_TESTING=ON`（库 + 节点零 error/warning）
- 测试构建：`make test_waypoint_generator test_angle_utils test_cubic_hermite_interpolator test_velocity_estimator`
- 机构参数（与 yaml 一致）：boom=6.987, arm=2.797, bucket_tooth=2.359, pivot=(0.09,0.03,0)；
  限位 boom[-25,55] arm[-150,-30] bucket[-135,30]
- 默认参数：`unload_extension_m=2.2`、`unload_extension_inset_m=0.3`、`candidate_far_dense_exp=2.5`、
  `unload_candidates_count=21`、`truck_box_length=5.0`

---

## 3. 测试套件汇总（全量回归）

| 测试二进制 | 用例数 | 通过 | 失败 |
|---|---|---|---|
| test_angle_utils | 39 | 39 | 0 |
| test_cubic_hermite_interpolator | 16 | 16 | 0 |
| test_velocity_estimator | 14 | 14 | 0 |
| test_waypoint_generator | 26 | 26 | 0 |
| **合计** | **95** | **95** | **0** |

> `test_waypoint_generator` 由 P0 后的 17 增至 26（新增 9 个 `UnloadCandidateTest` 用例）。
> 其余套件全部保持通过，**无回归**。

---

## 4. 重点用例详解（UnloadCandidateTest）

| # | 用例 | 输入 | 预期 | 结果 |
|---|---|---|---|---|
| 1 | `Geometry_AlongYaw_FirstFarLastCenter` | center(-7,3,1.5), yaw=60°, ext=2.2, n=21, exp=2.5 | 首点=center+ext·dir；末点=center；所有 z=center_z；横向分量=0；沿方向投影单调不增 | ✅ OK |
| 2 | `FarDense_Exp2p5_FarSpacingSmaller` | yaw=0, ext=2.0, n=11, exp=2.5 | 远端相邻间距 < 近端相邻间距 | ✅ OK |
| 3 | `Linear_Exp1_EqualSpacing` | yaw=0, ext=2.0, n=11, exp=1 | 相邻间距恒 = ext/(n−1) | ✅ OK |
| 4 | `InvalidExp_FallsBackToLinear` | exp=0 vs exp=1 | 逐点一致（非法指数退化线性） | ✅ OK |
| 5 | `NegativeExtension_ClampsToCenter` | ext=−1.0, n=5 | 全部退化为中心点（非负保护） | ✅ OK |
| 6 | `Degenerate_CountLessThanOne_Empty` | count=0 / −3 | 返回空向量 | ✅ OK |
| 7 | `Degenerate_CountOne_CenterOnly` | count=1 | 仅中心点（避免除零） | ✅ OK |
| 8 | `ExtensionClamp_WithinBox` | L=5, inset=0.3, requested=4.0 | extension 截断为 2.2；首点外伸=半厢−inset，不出框 | ✅ OK |
| 9 | `SinglePointMode_RtkYaw_StillSelectsReachable` | MakeTruckPose（RTK yaw=60°）, ext=2.2, n=21；P0 扫描+回退 | 单点模式仍生成候选，且至少一点可达 | ✅ OK |

### 详细运行日志（UnloadCandidateTest）
```
[ RUN      ] UnloadCandidateTest.Geometry_AlongYaw_FirstFarLastCenter
[       OK ] UnloadCandidateTest.Geometry_AlongYaw_FirstFarLastCenter (0 ms)
[ RUN      ] UnloadCandidateTest.FarDense_Exp2p5_FarSpacingSmaller
[       OK ] UnloadCandidateTest.FarDense_Exp2p5_FarSpacingSmaller (0 ms)
[ RUN      ] UnloadCandidateTest.Linear_Exp1_EqualSpacing
[       OK ] UnloadCandidateTest.Linear_Exp1_EqualSpacing (0 ms)
[ RUN      ] UnloadCandidateTest.InvalidExp_FallsBackToLinear
[       OK ] UnloadCandidateTest.InvalidExp_FallsBackToLinear (0 ms)
[ RUN      ] UnloadCandidateTest.NegativeExtension_ClampsToCenter
[       OK ] UnloadCandidateTest.NegativeExtension_ClampsToCenter (0 ms)
[ RUN      ] UnloadCandidateTest.Degenerate_CountLessThanOne_Empty
[       OK ] UnloadCandidateTest.Degenerate_CountLessThanOne_Empty (0 ms)
[ RUN      ] UnloadCandidateTest.Degenerate_CountOne_CenterOnly
[       OK ] UnloadCandidateTest.Degenerate_CountOne_CenterOnly (0 ms)
[ RUN      ] UnloadCandidateTest.ExtensionClamp_WithinBox
[       OK ] UnloadCandidateTest.ExtensionClamp_WithinBox (0 ms)
[ RUN      ] UnloadCandidateTest.SinglePointMode_RtkYaw_StillSelectsReachable
[       OK ] UnloadCandidateTest.SinglePointMode_RtkYaw_StillSelectsReachable (0 ms)
[  PASSED  ] 9 tests.
```

---

## 5. 方向符号一致性验证（离线探针）

- 目的：确认连线 β（`atan2(far−center)`）与 RTK β（约定 `β=180−α`）同向（center→far），
  避免候选反向伸到车头/车外。
- 方法：构造 12 组角度样本，令 `α = 180 − β_line`，逐位比对 `ComputeTruckHeadingBetaDeg`
  的连线 β 与 RTK 回退 β，并验证候选远端精确指向 far。
- 结果：**PASS** —— 12 角度下连线 β 与 RTK β 逐位一致（偏差 0），候选远端精确指向 far（偏差 0）。
  数学上无需 `dir_sign` 修正。
- 实车注意：仍需通过 `RecomputeTruckYaw` 既有对比打印（beta_rtk vs beta_line）确认现场 RTK α
  遵循 `β=180−α` 约定。

> 探针为一次性验证程序，验证完成后已删除，不纳入构建。

---

## 6. 节点侧行为核实（基于源码）

- `SelectUnloadPoint`（[L418-540](../src/dump_trajectory_node.cpp#L418-L540)）：前置仅要求 `unload_valid_`
  （近点/卡车中心有效）；`extension = min(max(0, unload_extension_m_), max(0, L/2 − inset))`；
  候选改调 `GenerateUnloadCandidates(center, yaw_rad, extension, count, exp)`；下游逐点
  `CheckReachable` + far/mid/near 三段式按斗数选点 + 可视化**保持不变**。
- `PlanWaypoints`（[L593-603](../src/dump_trajectory_node.cpp#L593-L603)）：选取条件由
  `unload_selector_enable_ && unload_far_valid_` 改为仅 `unload_selector_enable_`（单点也走候选选取）；
  选取失败仍回退原 `unload_point_` 单点 `CheckReachable` 判定。
- 日志：候选生成打印方向来源（`near->far line` / `RTK alpha fallback`）、extension 与 clamp 上限、
  count、exp，便于现场诊断。

---

## 7. 结论

- **功能正确**：9 个新增用例全部通过，覆盖几何（方向/首末端点/z/中心线单调）、远端密集 vs 线性、
  非法指数退化、外伸非负保护、count 退化、框内 clamp、单点 RTK 模式可达选取等关键路径。
- **无回归**：全量 95 个用例通过，既有可行性/航路点/角度工具/插值/速度估计套件均未受影响。
- **对因修复**：移除"必须远点有效"前置，单点模式照样展开候选 + 逐点 IK + 三段式选点，修复"无远点→
  无候选→单点一票否决"的结构性根因；候选跨度由参数控制，不再被远点距离噪声牵着走。
- **安全保留**：外伸 clamp 保证候选不出框；方向符号经探针验证一致；下游安全链与 P0 可达权威不变。
- **可配置可回退**：`candidate_far_dense_exp=1` 恢复线性等间距；`unload_selector_enable=false`
  完全回退原单点行为。

### 已知局限（out of scope）
- 不解决卡车中心本身超距（R>11.25m）或 RTK z 异常；需后续数据质量门控配合。
- 外伸方向固定 center→far 单向（覆盖半厢），与现候选范围一致，不双向。
- z 仍 = 中心 RTK 高度，本方案不动 z 维度（高度多档搜索另行评估）。