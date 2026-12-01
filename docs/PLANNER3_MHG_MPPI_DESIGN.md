# Planner 3 核心数学升级方案：保守安全裕度与有向绕行模式步态 MPPI

> **文档定位**：本文件为 `planner 3` 局部规划器（`MpcController`）的数学建模与方法设计稿（已吸收代码边界审查意见收紧表述）。对应的分阶段长期实施与验收清单见 [实施计划书](PLANNER3_MARGIN_MODE_MPPI_PLAN.md)。

---

## 1. 通俗直觉导读（一分钟看懂这套方法在解决什么问题）

在不改动全局 A\*、FIRI 走廊生成内核与 LFPC 步态动力学的前提下，本方案针对现有 `planner 3` 的两个核心痛点做精确升级：

### 痛点一：走廊和碰撞检查只会判“过 / 不过”，不会区分“擦边危险”与“宽敞安全”
* **现状**：走廊包含检查筛除质心或落脚点越界的样本。两条轨迹都通过时，原有代价按转向、转向变化和目标距离排序。
* **改进一（走廊安全裕度）**：用整条预测中人杖凸包到走廊并集边界的最小距离，计算一次二次惩罚。执行前的行人碰撞检查沿用时间同步 SAT。

### 痛点二：迎面或横穿相遇时，“从左/后绕”和“从右/前绕”一起平均会撞向行人
* **现状**：当行人迎面走来或横穿时，可行样本可能分别从两侧绕过。全体样本一起加权时，两侧的转向可能相互抵消，形成一条不可行的提议。当前复检会拒绝该提议，并保留已验证的可行候选。
* **改进二（先选有向绕行模式，再在同模式内做 MPPI 加权）**：
  1. **识别绕行模式。** 本轮固定一名最相关的行人。若人杖在预测中明显接近后又远离该行人，按累计相对视线转角的正负标记为 `+1` 或 `-1`。证据不足的可行样本标为 `0`。
  2. **两个方向各有至少 3 条可行样本时再选组。** 评分同时考虑低代价路线和本轮采到的低代价样本数量。任一侧不足 3 条时，仍对全部可行样本执行原版加权。选择有向组时，未分类样本继续参与已验证候选的比较。
  3. **同组加权后重新走一遍。** 保留 LFPC 重演、失败回退和管理器执行前复检。最终选中的序列按现有方式移位，作为下一轮采样起点。

```mermaid
flowchart LR
    SAMP["MPPI 采样 K=256 条转向序列"] --> HARD["候选硬筛选<br/>走廊包含，完整预测 SAT 可选"]
    HARD --> MARG["走廊裕度打分<br/>凸包到并集边界的最小距离"]
    HARD --> MODE["主冲突行人绕行模式分类<br/>相对视线转角 → {-1, 0, +1}"]
    MARG --> SELECT{"两侧各有至少 3 条可行样本？"}
    MODE --> SELECT
    SELECT -->|两侧均达标| WEIGHT["按 F_m 选组并在组内做 MPPI 加权"]
    SELECT -->|任一侧不足 3 条| WEIGHT_ALL["对全部可行样本做原版加权"]
    WEIGHT --> RECHECK["完整保留重演复检、可行回退与执行前检查"]
    WEIGHT_ALL --> RECHECK
```

---

## 2. 符号定义与严谨数学建模

### 2.1 核心符号表

| 符号 | 含义 | 对应源码结构 |
| --- | --- | --- |
| $U = (u_0, \dots, u_{N-1})$ | 未来 $N$ 个支撑相的相对转角序列 | `MpcController::ControlSequence` |
| $X = \{(c_k, \psi_k, \tau_k)\}_{k=1}^{K_s}$ | LFPC/LIPM 样本的质心位置、躯干朝向与累计样本时间，包含步态边界的转角采样 | `MpcController::Rollout` |
| $C_j = \{x \in \mathbb{R}^2 : a_{j,m}^\top x \le d_{j,m}\}$ | FIRI 生成的第 $j$ 个凸多边形区域，$\|a_{j,m}\|_2 = 1$ | `ConvexCorridor::Segment` |
| $S = \bigcup_{j=1}^M C_j$ | 当前帧认证通过的动态空间走廊并集 | `convex_corridor_segments_` |
| $Q_k = c_k + R(\psi_k)Q_0$ | 样本时刻 $\tau_k$ 处随朝向旋转的人杖刚性凸包 | `robotFootprintAt(com, yaw)` |
| $P_i(\tau_k) = P_i^0 + v_i(\Delta t_0 + \tau_k)$ | 第 $i$ 名行人在观测年龄补偿 $\Delta t_0 = t_e - t_o$ 后的匀速预测凸包 | `TimedPedestrianCollision` |

---

### 2.2 走廊安全裕度代价

构造走廊并集 $S$ 的边界 $\partial S$，去掉被相邻走廊覆盖的拼接线。对预测中的人杖凸包 $Q_k$，求它到 $\partial S$ 的欧氏距离。凸包接触或跨过边界时距离为零。每条轨迹取全部采样姿态中的最小值：

$$
d_{\min}(X) = \min_k \operatorname{dist}_2(Q_k,\partial S),
\qquad
J_{\text{margin}}(X) = w_{\text{cor}}\big[\max(0,d_{\text{cor}}-d_{\min}(X))\big]^2
$$

总代价仍包含逐步转角、相邻转角变化和终端目标距离。裕度是软代价。默认候选的几何硬约束为质心与落脚点在走廊并集内，时间同步行人 SAT 用于首步准入和可选的全预测期硬筛选。选中轨迹仍可记录 SAT 间隙作为诊断。

---

### 2.3 单周期有向绕行模式分组与选优（Directional Passing-Mode Grouping）

> **术语说明**：由于有限时域（10 步约 $2.8\ \mathrm{s}$）开环采样轨迹的末端点自由，且部分样本结束时尚未越过行人，本文中将其严格表述为**有向绕行模式（Directional Passing Mode）**，不夸大为完备拓扑同伦等价类。同时，鉴于当前 `/onboard_detector/dynamic_obstacles_info` 消息不含跨帧行人 ID，基础版本仅在**单次规划周期内部**按冻结观测分组，不引入依赖跨帧身份关联的切换惩罚项。

#### （1）主冲突行人选择与有向绕行模式判别
单次 `plan()` 调用内冻结行人观测。沿初始控制提议展开 LFPC 质心轨迹，从预测期内最小中心距离小于 $R_{\text{int}}$ 的行人中选距离最近的一名 $i^*$。这条初始轨迹只用于识别可能的冲突，允许展开到有冲突的位置。行人中心取同一观测的身体中心，使用与 SAT 相同的观测年龄和外推时间。同一行人在本次调用的各轮采样中保持固定。初始提议无法展开或没有符合距离条件的行人时，沿用原版加权。

对每条可行候选轨迹 $X^{(k)}$，计算其相对主冲突行人 $i^*$ 匀速预测中心 $p_{i^*}(\tau_j) = p_{i^*}^0 + v_{i^*}(\Delta t_0 + \tau_j)$ 的相对位移序列 $r_j = c_j - p_{i^*}(\tau_j)$（$j = 0, \dots, K_s$），记录最近接近步下标 $j^* = \arg\min_j \|r_j\|_2$ 与累计相对视线转角：

$$
\Delta \theta_{i^*}(X^{(k)}) = \sum_{j=1}^{K_s} \operatorname{wrap}_{(-\pi,\pi]}\!\big(\operatorname{atan2}(r_{j,y}, r_{j,x}) - \operatorname{atan2}(r_{j-1,y}, r_{j-1,x})\big)
$$

令 $D_j=\|r_j\|_2$。方向判别要求在预测区间内部出现一次明显的接近后远离，同时处于近距交互范围。用条件 $A(X^{(k)})$ 表示这组证据：

$$
A(X^{(k)}) =
\big(0 < j^* < K_s\big)
\land \big(D_{j^*}<R_{\text{int}}\big)
\land \big(D_0-D_{j^*}\ge d_{\text{pass}}\big)
\land \big(D_{K_s}-D_{j^*}\ge d_{\text{pass}}\big).
$$

距离变化阈值 $d_{\text{pass}}$ 的标定初值为 $0.10\ \mathrm{m}$。它用来过滤始终靠近、始终远离或变化很小的样本。方向标记再由相对转角决定：

$$
m(X^{(k)}) =
\begin{cases}
+1, & A(X^{(k)}) \land \Delta \theta_{i^*}(X^{(k)}) \ge \theta_{\min}, \\
-1, & A(X^{(k)}) \land \Delta \theta_{i^*}(X^{(k)}) \le -\theta_{\min}, \\
0,  & \text{其他情况（尚未形成显著绕行分岔）}.
\end{cases}
$$

#### （2）单周期模式自由能评分与组内加权更新
设可行样本索引集为 $\mathcal{V} = \{k : J_k < \infty\}$，有向绕行子集为 $\mathcal{M}_{+1}$ 与 $\mathcal{M}_{-1}$，未分化子集为 $\mathcal{M}_0$：
* 只要 $\mathcal{M}_{+1}$ 或 $\mathcal{M}_{-1}$ 少于 3 条，就在全部可行样本 $\mathcal{V}$ 上执行原版 MPPI 加权。
* 两组各有至少 3 条时，用单周期自由能评分选择加权组。组内样本数和总代价反映当前提议分布下采样到这类绕法的情况。未分类样本不参与所选有向组的加权，仍和全部可行样本一起参与原有回退候选的比较。

$$
\mathcal{F}(\mathcal{M}_m) = \rho_m - \lambda \ln \left( \frac{1}{K} \sum_{k \in \mathcal{M}_m} \exp\!\left(-\frac{J_k - \rho_m}{\lambda}\right) \right), \qquad \rho_m = \min_{k \in \mathcal{M}_m} J_k
$$

选取 $m^* = \arg\min_{m \in \{+1,-1\},\, \mathcal{M}_m \ne \emptyset} \mathcal{F}(\mathcal{M}_m)$，仅在 $\mathcal{M}_{m^*}$ 内计算归一化指数权重并合成控制提议：

$$
\bar{U}_{m^*} = \sum_{k \in \mathcal{M}_{m^*}} \frac{\exp\!\big(-(J_k - \rho_{m^*})/\lambda\big)}{\sum_{l \in \mathcal{M}_{m^*}} \exp\!\big(-(J_l - \rho_{m^*})/\lambda\big)} U^{(k)}
$$

**重演与执行前检查。** 走廊并集非凸，且 LFPC 将转向映射到轨迹时包含非线性。同组加权得到的控制提议仍须通过 `rolloutSequence` 复检。失败时沿用原有 `fallback` 逻辑，候选范围包含所有已验证的样本和提议。最终输出仍须通过 `PlannerManager` 的观测时效及执行时间原点复检。诊断分别记录用于加权的组和最终采用序列的方向，并记录组内有效样本数。
