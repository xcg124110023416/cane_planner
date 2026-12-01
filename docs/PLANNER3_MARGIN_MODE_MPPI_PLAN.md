# Planner 3 局部优化升级长期实施计划书（安全裕度 + 有向绕行模式 MPPI）

- 更新日期：2026-11-28
- 适用分支：`mpc-lfpc-prototype`
- 配套理论设计稿：[PLANNER3_MHG_MPPI_DESIGN.md](PLANNER3_MHG_MPPI_DESIGN.md)

---

## 0. 目标、总则与工程红线

本计划书用于指导 `planner 3`（`MpcController`）两项数学改进的分阶段编码、单元测试、性能基准测试与 `pedsim` 闭环验证，支撑后续 EMBC 小论文实验与硕士大论文第 4/5 章。

### 强制工程红线（每次开工前必读）
1. **构建规范**：始终在 `~/ws` 下使用 `catkin build`，严禁混用 `catkin_make`。
2. **进程隔离**：所有自动测试、`rostest` 与 `pedsim` 冒烟验证必须使用**空闲私有 ROS Master 端口**，测试结束仅清理自有进程，绝不重启或干扰用户正在运行的 `11311` Master 及 RViz。
3. **硬安全门禁只增不减**：
   * 质心与支撑足点的走廊并集包含检查（`spatialFree`）不变；
   * 时间同步人杖凸包 SAT 相交硬拒绝（`timedFree`）不变；
   * 加权提议独立重演检查、不可行回退 `fallback`、最终序列重演（`reroll_valid`）及 `PlannerManager` 执行前复查（`revalidateTimedPath`）与 20 ms 逐段复检全部保留。
4. **关闭功能时的兼容性验收**：
   * 新增功能全部受独立布尔参数控制（`mpc/margin_cost_enable`、`mpc/passing_mode_enable`）；
   * 当两个开关同时设为 `false` 时，随机数消耗次数、候选代价、加权结果和输出控制指令必须与改动前**逐位一致**，便于在同一份二进制程序上做严格配对消融。
5. **评价口径分离**：
   * 规划器内部计算的 $\sigma_S$（走廊单段最大松弛）和 $\delta_{\text{ped}}$（SAT 分离轴间隙）仅作为**快速保守打分代理量**；
   * 论文中的最小墙距和人距用实际执行位姿、场景的静态占用栅格及无规划膨胀的物理参考几何离线计算。

---

## 1. 阶段总览与里程碑状态

| 阶段 | 核心任务 | 关键验证问题 | 当前状态 |
| --- | --- | --- | --- |
| **阶段 1** | 保守几何安全裕度打分（`margin_cost_enable`） | 贴墙/横穿场景下真实离墙与离人间距是否增大？窄道是否仍能正常通过？纯 MPPI 耗时增量是多少？ | 已实现并通过闭环冒烟 |
| **阶段 2** | 单周期有向绕行模式分组（`passing_mode_enable`） | 两侧都有候选时，加权复检拒绝率是否下降？有多少样本实际参与加权？闭环转向是否更平顺？ | 已实现并通过闭环冒烟 |
| **阶段 3** | 2×2 正交消融与参数定标脚本接入 | 四个版本（基线 / 仅裕度 / 仅分组 / 完整版）在固定种子配对矩阵下的到达率、最小间距、停车时长与耗时全表采集 | 已完成首批配对标定，见[结果](PLANNER3_MPPI_STAGE3_RESULTS.md) |
| **阶段 4（可选）** | 无 ID 主冲突行人短时位置关联迟滞 | **仅当阶段 2/3 实测发现热启动仍不足以抑制跨周期左右改道时启动**；按预测位置邻近关联而非消息数组下标 | 视阶段 2 结果决定 |

---

## 2. 阶段 1：保守几何安全裕度打分（Margin Scoring）

本节记录阶段 1 的原始实现与验证。当前裕度已改为按人杖凸包到走廊并集边界的最小间距评分，参数与行为见 [Planner 3 运行说明](development/planning-runtime/lfpc-mppi.md#optional-margin-scoring)。

### 2.1 修改文件清单

1. **`path_searching/include/path_searching/convex_corridor.h` & `src/convex_corridor.cpp`**
   * 新增静态查询接口：
     ```cpp
     // 返回单段凸区域内点 p 的最小半空间松弛 min_m (offset - normal.dot(p))；
     // p 在区域内时 >= 0，区域外时 < 0，非法区域/非有限坐标返回 -inf。
     static double clearance(const Segment& segment, const Eigen::Vector2d& point);
     ```
2. **`path_searching/include/path_searching/timed_pedestrian_collision.h` & `src/timed_pedestrian_collision.cpp`**
   * 在不改动现有 `intersects()` 行为的前提下，新增复用 `prepareAxes(yaw)` 的裕度接口：
     ```cpp
     // 相交、接触或输入非法返回 -1.0；分离时返回各行人最大分离轴间隙中的最小值。
     // 确认某行人分离且轴向间隙达到 cap 后，提前结束该行人的剩余轴遍历。
     double signedMargin(const Eigen::Vector2d& com, double observation_dt,
                         double yaw = 0.0,
                         double cap = std::numeric_limits<double>::infinity()) const;
     ```
3. **`path_searching/include/path_searching/mpc_controller.h` & `src/mpc_controller.cpp`**
   * `MpcController::Config` 新增参数及缺省值：
     * `bool margin_cost_enable = false;`（C++ 和 launch 默认关闭，实验显式启用）
     * `double d_corridor_comfort = 0.25;`（考虑走廊接缝保守性的标定初值）
     * `double d_pedestrian_comfort = 0.35;`
     * `double w_corridor_margin = 6.0;`
     * `double w_pedestrian_margin = 10.0;`
   * 参数合法性校验纳入 `plan()` 入口 `config` 检查（`d_* >= 0`, `w_* >= 0` 且有限）。
   * 新增带段索引提示（`size_t& seg_hint`）与阈值早停的走廊裕度辅助函数 `corridorClearance(p, cap, seg_hint)`：
     * 先测 `seg_hint`，若松弛量 `>= cap` 直接返回；否则遍历其余段取最大值，一旦 `>= cap` 立即提前返回。
   * 在 `advance()` / `rolloutSequence()` 中：
     * 硬约束淘汰顺序不变；
     * 当 `cfg_.margin_cost_enable` 为真时，只对时间推进的质心样本累加截断二次惩罚，按这些样本的数量 `K_s` 归一化。原地的同时间转角采样继续做硬检查。
     * 仅为所选序列的诊断计算无截断的最小 SAT 轴向间隙，命名为 `min_sat_gap`，单位为米。记录使用的预测时间原点，无行人时标为不可用。保留旧诊断字段的含义。
4. **仿真启动入口**
   * 在 `algorithm.launch` 和 `sim_kin_replan.launch` 暴露 `mpc_margin_cost_enable`、`mpc_d_corridor_comfort`、`mpc_d_pedestrian_comfort`、`mpc_w_corridor_margin`、`mpc_w_pedestrian_margin`，仅作用于 `planner == 3`。
   * 在 `pedsim_navigation.launch` 转发同一组参数，并由 `pedsim_round.py` 提供 `--margin-cost` 开关和标定参数入口。每轮记录实际生效的值。

### 2.2 单元测试与性能基准（必须全部通过才可进入闭环测试）

* **`test_convex_corridor.cpp` 新增用例**：
  1. 正方形单段中心、边缘、外部点的 `clearance` 精确性；
  2. 两段重叠 `0.20 m` 矩形走廊在接缝中点返回 `0.10 m`（验证保守下界符合预期且连续）。
* **`test_timed_pedestrian_collision.cpp` 新增用例**：
  1. 覆盖接触、现有 `1e-9 m` 容差内外、无行人和非法输入。接触或在碰撞容差内时，裕度接口返回 `-1.0`。有效空观测的裕度为 `+inf`。
  2. 分离状态下 `signedMargin(..., cap)` 在 `margin < cap` 时与无截断值一致，在 `margin >= cap` 时 `>= cap`。
* **`test_static_mpc.cpp` 新增用例**：
  1. **关闭开关的逐位对照。** 用同一工具链和固定的 LFPC 状态、走廊、行人输入与种子，对照改动前的基线记录。比较随机采样序列、可行样本数、候选代价、加权结果与输出控制。阶段 2 接入后复用这项对照验证双开关关闭。
  2. `MarginPrefersCenteredTrajectoryNearWallAndPedestrian`：构造一侧贴墙/贴行人的宽走廊，开启裕度后选中轨迹横向远离边界；
  3. `NarrowCorridorBelowComfortThresholdRemainsFeasible`：在控制器单测中提供一条基线确实可走的窄走廊，把舒适阈值设得高于可用裕度。检查开启软惩罚后，原可行序列仍通过复检。
* **同预算耗时基准**：
  ```bash
  rosrun path_searching test_static_mpc \
    --gtest_filter=MarginMpcRuntime.DISABLED_BenchmarkSameBudget \
    --gtest_also_run_disabled_tests
  ```
  对 0、1、5 名行人分别记录开关关闭与开启各 100 次交替运行的中位数和 P95。两组使用相同种子、步态和采样预算。

### 2.3 闭环导航验证（私有 Master）

* **测试场景**：
  1. 静态办公室弯道和窄门路线。先用默认步态及完整人杖包络确认基线能通过，再对照开启裕度后的间距与到达结果。
  2. `pedsim` `blank` 场地 `--pedestrian-mode independent` 下的 `crossing` 横穿场景。标定候选包括 `d_cor = 0.20 / 0.25 m`、`d_ped = 0.35 / 0.40 m`。
* **验收标准**：
  * 到达率不退化，不出现因裕度惩罚过大导致的走廊口犹豫停滞；
  * 按静态栅格与物理行人框计算的最小间距改善或持平。记录纯 MPPI 和完整规划事务的 P50/P95，以及是否出现额外的观测过期或执行前拒绝。

---

## 3. 阶段 2：单周期有向绕行模式分组（Passing-Mode Grouping）

### 3.1 修改文件清单

1. **`path_searching/include/path_searching/mpc_controller.h` & `src/mpc_controller.cpp`**
   * `MpcController::Config` 新增参数：
     * `bool passing_mode_enable = false;`（C++ 和 launch 默认关闭）
     * `double passing_interact_dist = 2.8;`（纳入绕行分岔判定的近距交互半径 $R_{\text{int}}$）
     * `double passing_min_winding = 0.30;`（显著累计相对视线转角阈值 $\theta_{\min}$，约 $17^\circ$）
     * `double passing_min_distance_change = 0.10;`（最近点前后各需出现的最小距离变化，$d_{\text{pass}}$ 的标定初值）
   * **单周期主冲突行人锁定函数** `selectFocalPedestrian(base, seed_controls)`：
     * 用冻结的行人观测和初始控制提议完整展开几何质心路径，以相同观测年龄和未来采样时刻计算各行人的最小中心距。该路径只用于选人，即使预测会碰撞也继续展开。
     * 选出中心距最小且小于 $R_{\text{int}}$ 的行人 $i^*$，本次 `plan()` 的所有采样轮次均以该行人为分组基准。初始提议无法展开或无符合条件的行人时，沿用原版加权。
   * **单样本绕行模式提取**：
     * 对已通过硬检查的轨迹，由起始质心和按时间推进的质心样本计算相对向量 $r_j=c_j-p_{i^*}(\tau_j)$。用 $D_j=\|r_j\|_2$ 找最近点 $j^*$，并累加相对视线转角 $\Delta\theta_{i^*}$。
     * 仅当 $0<j^*<K_s$、$D_{j^*}<R_{\text{int}}$、$D_0-D_{j^*}\ge d_{\text{pass}}$、$D_{K_s}-D_{j^*}\ge d_{\text{pass}}$，且 $|\Delta\theta_{i^*}|\ge\theta_{\min}$ 时，按转角正负标为 `+1` 或 `-1`。其余标为 `0`。
   * **模式自由能选优与组内加权更新**：
     * 启用功能且 $\mathcal{M}_{+1}$、$\mathcal{M}_{-1}$ 各有至少 3 条可行样本时，计算两组的 $\mathcal{F}_m = \rho_m - \lambda \ln(Z_m / K)$，在得分较低的组内执行 `computeWeights` 与 `weightedUpdate`。任一侧不足 3 条时，沿用对全部可行样本的原版加权。
     * 保留原有 `fallback` 候选更新。`0` 组的最佳可行样本仍有资格通过原回退逻辑输出。加权提议和最终输出均通过原有重演及执行前检查。
   * **诊断扩展（兼容旧布局）**：
     * 保留 `/mpc/optimization_evidence` 的 `0..13` 及两组逐轮代价索引。在诊断中提供每轮两侧样本数、是否触发分组、所选组、参与加权的样本数与有效样本数（ESS），另记优化器最终选中序列的方向。实际执行与否由管理器的执行诊断确认。
2. **`plan_manage/src/planner_manager.cpp` 与仿真启动入口**
   * 将已有的 `pedestrian_observations_[i].position` 随同一冻结观测的凸包和速度传给局部规划器作为身体中心。沿用 ROS 行人消息。
   * 在 `algorithm.launch`、`sim_kin_replan.launch` 和 `pedsim_navigation.launch` 转发 `mpc_passing_mode_enable`、`mpc_passing_interact_dist`、`mpc_passing_min_winding` 和 `mpc_passing_min_distance_change`。在 `pedsim_round.py` 提供 `--passing-mode` 开关和标定参数入口。

### 3.2 单元测试与性能基准

* **`test_static_mpc.cpp` 新增用例**：
  1. `SymmetricHeadOnObstacleBreaksUnimodalMeanButPassingModeSucceeds`：
     * 构造正前方迎面行人，使左绕与右绕样本对称可行、直行穿过行人不可行；
     * 断言 `passing_mode_enable = false` 时加权平均落入中间碰撞区（`optimizationEvidence().weighted_rejects >= 1`）；
     * 断言 `passing_mode_enable = true` 时分出 `+1` 与 `-1` 两组，组内加权一次通过重演检查（`weighted_rejects == 0`），且输出有效单侧转向指令。
  2. `PassingModeRequiresApproachAndSeparation`：
     * 分别覆盖远处行人、从一开始就远离、接近持续到预测末尾、距离变化小于阈值的样本。预期标为 `0`。
  3. `SinglePassingSideKeepsAllFeasibleWeights`：
     * 输入一组有向样本和一组未分类样本，验证原版加权仍覆盖全部可行样本。另验证双侧分组发生加权拒绝时，未分类样本仍可被选为已验证回退。
  4. `ModeScoreFavorsSupportedLowCostGroup`：
     * 固定两组的样本代价，验证最低代价相近时，评分偏向拥有更多低代价样本的一组。
* 扩展阶段 1 的 `MarginMpcRuntime.DISABLED_BenchmarkSameBudget`，对比四组开关下的纯 MPPI P50/P95。

### 3.3 闭环导航验证（私有 Master）

* **测试场景**：
  * `pedsim` `blank` 场地 `--pedestrian-mode independent` 下的 `headon`（迎面对穿，两侧均有充足空间）与 `crowd_2`（迎面 + 横穿双人交会）。
* **核心对比指标**：
  1. `/mpc/optimization_evidence` 中的 **加权拒绝率** `weighted_rejects / weighted_checks`。无加权尝试的轮次标记为不可用。
  2. 在开启模式分组的实验组中，记录两侧都有候选的采样轮次占比、参与加权的样本数和有效样本数（ESS）。
  3. 实际采用的步间控制变化总量 $\sum |\Delta u_t|$ 与方向正负翻转次数。
  4. 无碰撞到达率、STOP 累计时长与单周期耗时。

---

## 4. 阶段 3：正交消融实验与论文数据固化

在阶段 1、2 均通过单测与冒烟验证后，衔接 `docs/paper/iros_planner3/experiments/experiment_plan_zh.md` 开展正式配对实验：

### 4.1 2×2 消融矩阵（同一二进制、同一随机种子配对）

| 组别代号 | `margin_cost_enable` | `passing_mode_enable` | 回答的科学问题 |
| --- | :---: | :---: | --- |
| `M0_P0`（原版 Planner 3 基线） | `false` | `false` | 纯硬约束拒绝 + 全局单模态加权的基线表现 |
| `M1_P0`（仅安全裕度） | `true` | `false` | 保守几何裕度打分是否拉开与墙体/行人的真实安全距离 |
| `M0_P1`（仅绕行模式分组） | `false` | `true` | 单周期模式分组是否降低双模态加权拒绝率并减少方向摇摆 |
| `M1_P1`（完整改进版） | `true` | `true` | 两者结合在安全性、加权有效性与运动平顺性上的综合收益 |

### 4.2 双侧分岔快照配对

在独立模式的迎面和横穿场景，预先按双侧首次出现候选、首次两侧各达到 3 条的规则留取规划输入，同时保留未分化候选数量。选帧依据为候选数量，先于查看加权复检结果。每个快照保存 LFPC 初始状态及支撑脚、参考与目标、走廊、行人中心与凸包、速度、预测时间原点与观测年龄、初始控制提议及生效配置。

每个快照分别用种子 0–9 运行四组开关。每次还原同一输入、初始提议和随机数生成器（含正态分布缓存）。按快照和种子配对报告首轮加权拒绝、双侧及未分化可行样本数、非零权重数和 ESS。后续迭代的提议可因选组而分开，另行统计。闭环到达、停顿与真实间距仍在完整场景中评估。

### 4.3 数据有效性与诚实报告准则
1. 在标定轮确定裕度权重和绕行判据阈值，包括 `passing_min_distance_change`。保存生效的 YAML 和哈希，正式轮次统一使用该配置。每轮重置到同一场景初始状态并按种子配对。
2. 用实际执行位姿、`margin=0` 的完整人杖多边形、按场景配置的行人身体框和静态占用栅格离线计算物理碰撞与最小间距。统一时间网格可插值到 `<= 10 ms`，同时报告原始记录频率和插值方式。
3. 同时报成功、碰撞和超时次数、STOP 时长、加权拒绝率、双侧样本出现比例、有效样本数、累计转向变化、耗时 P50/P95 及规划时效拒绝次数。结果接近或额外等待的轮次也纳入统计。

---

## 5. 阶段 4（条件触发）：无 ID 主冲突行人短时关联迟滞

* **触发条件**：仅当阶段 2、3 在对称 `headon` 实验中观察到：即便组内加权成功且保留了 `warm_start_`，相邻规划周期仍在 `+1` 和 `-1` 之间发生肉眼可见的反复改道时，才实施本阶段。
* **实现约束（严禁依赖消息数组下标）**：
  * 保存上一周期主冲突行人在 `world` 系下的位置 $p_{\text{prev}}$、速度 $v_{\text{prev}}$、时间戳 $t_{\text{prev}}$ 及已选模式 $m_{\text{prev}} \in \{-1, +1\}$；
  * 新周期确定主冲突行人 $i^*$ 后，计算外推预测位置 $\hat{p} = p_{\text{prev}} + v_{\text{prev}}(t_{\text{curr}} - t_{\text{prev}})$；
  * **仅当** $\|p_{i^*}^0 - \hat{p}\|_2 < 0.50\ \mathrm{m}$ 且无其他行人落入 `0.80 m` 混淆半径内时，认定为同一冲突行人，对 $m \ne m_{\text{prev}}$ 施加小幅切换迟滞 $\gamma_{\text{sw}}$；一旦目标重置、触发 STOP 或关联歧义，立即清除记忆。

---

## 6. 进度记录区（后续每次实施后在此追加）

- **2026-11-27**：同步理论稿与实施计划。明确双侧均有样本才选组、接近后远离的判据、未分类候选回退及 pedsim 消融记录。运行源码尚未修改。下一步从**阶段 1（2.1–2.3 保守几何安全裕度打分）**开始实施。
- **2026-11-27，阶段 1**：裕度打分已接入普通轻量仿真和 pedsim，默认关闭。三次固定输入的规划调用中，开关关闭时的代价、加权结果、输出控制和后续采样序列与修改前逐位一致。两包编译通过，几何、SAT 和控制器测试合计 61 项通过。单样本冷启动转弯测试仍失败，改动前的控制器也能复现。
  - 同预算纯 MPPI P50（关闭 → 开启）：0 人 `1.555 → 1.672 ms`，1 人 `8.032 → 8.339 ms`，5 人 `31.004 → 31.394 ms`。P95 分别为 `1.605 → 1.728 ms`、`8.213 → 8.538 ms` 和 `32.402 → 32.869 ms`。
  - 办公室转弯、1.20 m 合成窄门及 pedsim 独立模式横穿的开关配对均到达。按实际执行位姿线性插值到不超过 10 ms，默认横穿的人杖—行人最小几何距离为 `0.476 → 0.481 m`，窄门按独立墙体矩形计算的人杖—门框距离为 `0.276 → 0.272 m`。这些是闭环冒烟数值。正式墙距按占用栅格统计，间距收益待多轮配对验证。
  - 下一步从阶段 2 的单周期绕行分组开始，间距参数在正式实验前标定。
- **2026-11-28，阶段 2**：通过 `mpc_passing_mode_enable:=true` 或 pedsim 的 `--passing-mode` 启用，默认关闭。对称迎面测试中，全体加权被复检拒绝，分组后的加权结果通过。两个开关同时关闭时，固定输入的三次规划输出与阶段 1 开发前的对照逐位一致。
  - pedsim 独立模式的 `headon`、`crowd_2` 开关配对均到达。`headon` 的加权拒绝次数为 `1/52 → 0/52`，启用后有 13 轮实际分组。`crowd_2` 为 `2/52 → 3/56`，启用后有 24 轮实际分组。两种场景的组内权重均出现过只剩一个非零样本的轮次。
  - 同预算纯 MPPI 的 0、1、5 人性能夹具没有触发选边。实际触发选边的 pedsim 轮次中，`headon` 的整轮 MPPI P95 为 `14.203 → 15.286 ms`，`crowd_2` 为 `24.821 → 26.030 ms`。这些是分别启动仿真的单轮观测。
  - `headon` 同时启用两项功能也到达，裕度和分组诊断均可读取。下一步做阶段 3 的同场景多轮配对，统计拒绝率、停顿与转向变化。

- **2026-11-28，阶段 2 成组门槛复测**。每侧至少 3 条有限代价样本才选组。原先只要左右各有 1 条就会排除未分化组。独立模式、仅开启分组，每个场景复测一次。

  | 场景 | 到达 | 实际分组 / 总迭代 | 两侧有候选但未达门槛 | 分组时最少非零权重数 | 分组时最小 ESS | 加权拒绝 / 检查 |
  | --- | --- | --- | --- | --- | --- | --- |
  | headon | 是 | 10/52 | 3 | 19 | 1.110 | 2/52 |
  | crowd_2 | 是 | 16/52 | 4 | 10 | 1.170 | 2/52 |

  两次运行中，全部迭代均未出现只有一个非零权重。门槛约束可行样本的条数，ESS 仍取决于组内代价差。闭环比较用第 4 节的重复轮次与冻结输入配对检验。

- **2026-11-28，阶段 3 首批标定**。完成三帧去重的实测快照 × 10 个种子 × 四组开关，另完成 24 次主闭环对照和两次横穿阈值标定。迎面快照的首轮加权拒绝从 5/10 降到 1/10，两帧横穿基线均为 0/10。闭环 26 次均到达，双人基线发生一次真值包络接触。舒适阈值 0.45 m 的两次对照方向不同，保留默认配置。后续扩展双人交会重复和相位。[实验结果与复现步骤](PLANNER3_MPPI_STAGE3_RESULTS.md)
