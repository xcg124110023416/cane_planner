# Planner 3 核心数学升级方案：保守安全裕度与有向绕行模式步态 MPPI

> **文档定位**：本文件为 `planner 3` 局部规划器（`MpcController`）的数学建模与方法设计稿（已吸收代码边界审查意见收紧表述）。对应的分阶段长期实施与验收清单见 [实施计划书](PLANNER3_MARGIN_MODE_MPPI_PLAN.md)。

---

## 1. 通俗直觉导读（一分钟看懂这套方法在解决什么问题）

在不改动全局 A\*、FIRI 走廊生成内核与 LFPC 步态动力学的前提下，本方案针对现有 `planner 3` 的两个核心痛点做精确升级：

### 痛点一：走廊和碰撞检查只会判“过 / 不过”，不会区分“擦边危险”与“宽敞安全”
* **现状**：FIRI 走廊包含检查和时间同步 SAT 检查负责筛除不可行样本。两条轨迹都通过时，现有代价主要按转向、转向变化和目标距离排序，可能选中余量较小的一条。[走廊检查](../path_searching/src/mpc_controller.cpp#L280) · [时间同步检查](../path_searching/src/timed_pedestrian_collision.cpp#L70)
* **改进一（保守几何安全裕度打分）**：
  直接复用 FIRI 半空间的线性松弛量 $d - a^\top p$ 和 SAT 分离轴上的投影间隙，提取**无需额外查栅格地图的距离下界代理量**。在硬安全检查淘汰碰撞样本之后，对离走廊边界过近（$< d_{\text{cor}}$）或离预测行人过近（$< d_{\text{ped}}$）的可行轨迹施加平滑二次惩罚；窄通道余量不足时仅扣分而不误杀可行解，硬安全仍由原检查决定。

### 痛点二：迎面或横穿相遇时，“从左/后绕”和“从右/前绕”一起平均会撞向行人
* **现状**：当行人迎面走来或横穿时，可行样本可能分别从两侧绕过。全体样本一起加权时，两侧的转向可能相互抵消，形成一条不可行的提议。当前复检会拒绝该提议，并保留已验证的可行候选。
* **改进二（先选有向绕行模式，再在同模式内做 MPPI 加权）**：
  1. **识别绕行模式。** 本轮固定一名最相关的行人。若人杖在预测中明显接近后又远离该行人，按累计相对视线转角的正负标记为 `+1` 或 `-1`。证据不足的可行样本标为 `0`。
  2. **两个方向各有至少 3 条可行样本时再选组。** 评分同时考虑低代价路线和本轮采到的低代价样本数量。任一侧不足 3 条时，仍对全部可行样本执行原版加权。选择有向组时，未分类样本继续参与已验证候选的比较。
  3. **同组加权后重新走一遍。** 保留 LFPC 重演、失败回退和管理器执行前复检。最终选中的序列按现有方式移位，作为下一轮采样起点。

```mermaid
flowchart LR
    SAMP["MPPI 采样 K=256 条转向序列"] --> HARD["原有硬约束筛除<br/>走廊包含 + 时间同步 SAT"]
    HARD --> MARG["保守安全裕度打分<br/>走廊松弛 σ_S + SAT 间隙 δ_ped"]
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
| $U = (u_0, \dots, u_{N-1})$ | 未来 $N$ 个支撑相的相对转角序列，$|u_n| \le u_{\max}$ | `MpcController::ControlSequence` |
| $X = \{(c_k, \psi_k, \tau_k)\}_{k=1}^{K_s}$ | LFPC/LIPM 随模型时间推进得到的质心位置、躯干朝向与累计样本时间，同一时刻的根部转角检查另行保留 | `MpcController::Rollout` |
| $C_j = \{x \in \mathbb{R}^2 : a_{j,m}^\top x \le d_{j,m}\}$ | FIRI 生成的第 $j$ 个凸多边形区域，$\|a_{j,m}\|_2 = 1$ | `ConvexCorridor::Segment` |
| $S = \bigcup_{j=1}^M C_j$ | 当前帧认证通过的动态空间走廊并集 | `convex_corridor_segments_` |
| $Q_k = c_k + R(\psi_k)Q_0$ | 样本时刻 $\tau_k$ 处随朝向旋转的人杖刚性凸包 | `robotFootprintAt(com, yaw)` |
| $P_i(\tau_k) = P_i^0 + v_i(\Delta t_0 + \tau_k)$ | 第 $i$ 名行人在观测年龄补偿 $\Delta t_0 = t_e - t_o$ 后的匀速预测凸包 | `TimedPedestrianCollision` |

---

### 2.2 保守几何安全裕度代价（Conservative Margin Scoring）

#### （1）走廊单段最大松弛裕度 $\sigma_S(p)$
由于 FIRI 每个半空间外法向满足 $\|a_{j,m}\|_2 = 1$，点 $p \in \mathbb{R}^2$ 在单段凸区域 $C_j$ 内的最小半空间松弛量为：

$$
\sigma_j(p) = \min_{m} \big(d_{j,m} - a_{j,m}^\top p\big), \qquad \sigma_S(p) = \max_{j=1,\dots,M} \sigma_j(p)
$$

**性质与适用边界说明（论文撰写须严格遵循）**：
* **充要性与保守下界**：$p \in S \iff \sigma_S(p) \ge 0$；对任意 $p \in S$，闭球 $\overline{B}(p, \sigma_S(p)) \subseteq C_{j^*} \subseteq S$，故 $0 \le \sigma_S(p) \le \operatorname{dist}_2(p, \mathbb{R}^2 \setminus S)$。
* **接缝处的保守性。** 自适应走廊在参考路径上回退最多 $0.25\ \mathrm{m}$ 以选取下一段的起点，实际重叠形状由凸多边形决定。若两条对齐的矩形仅沿参考方向重叠 $0.20\ \mathrm{m}$，接缝中点的 $\sigma_S(p)$ 可因单段截断面只有 $0.10\ \mathrm{m}$。$d_{\text{cor}}$ 因此是打分用的可调软阈值。实验墙距由地图占用几何和实际执行位姿独立计算。[自适应分段](../path_searching/src/convex_corridor.cpp#L579)

#### （2）时间同步 SAT 分离轴裕度 $\delta_{\text{ped}}(c_k, \psi_k, \tau_k)$
对第 $i$ 名行人与朝向 $\psi_k$ 下的人杖凸包，设双方边法向构成的单位分离轴集合为 $\mathcal{A}_i(\psi_k)$，各轴闵可夫斯基投影区间为 $[a_{\text{lo}}, a_{\text{hi}}]$。令相对投影 $\xi_a = n_a^\top c_k - (n_a^\top v_i)(\Delta t_0 + \tau_k)$，单轴分离间隙与总动态分离裕度定义为：

$$
g_{i,a}(c_k, \psi_k, \tau_k) = \max\big(a_{\text{lo}} - \xi_a,\; \xi_a - a_{\text{hi}}\big)
$$

$$
\delta_i(c_k, \psi_k, \tau_k) = \max_{a \in \mathcal{A}_i(\psi_k)} g_{i,a}(c_k, \psi_k, \tau_k), \qquad \delta_{\text{ped}}(c_k, \psi_k, \tau_k) = \min_{i=1,\dots,P} \delta_i(c_k, \psi_k, \tau_k)
$$

由凸多边形分离轴定理，$Q_k \cap P_i(\tau_k) = \emptyset \iff \delta_i > 0$，且分离时有 $0 < \delta_i \le \operatorname{dist}_2\big(Q_k, P_i(\tau_k)\big)$（沿投影轴的距离下界，实验评估真实人杖—行人间距时同样采用真实参考多边形独立计算）。

上述边界关系按精确几何表述。运行时的走廊包含与 SAT 碰撞仍使用现有数值容差。没有行人时，$\delta_{\text{ped}}=+\infty$，动态裕度惩罚为零。

#### （3）轨迹软裕度代价项
保留全部硬安全淘汰规则不变，对可行轨迹附加截断二次裕度代价：

$$
J(U) = \sum_{n=0}^{N-1} w_s |u_n| + \sum_{n=1}^{N-1} w_\Delta |u_n - u_{n-1}| + \frac{w_g}{N} d_{\text{term}}(X) + J_{\text{margin}}(X)
$$

$$
J_{\text{margin}}(X) = \frac{1}{K_s} \sum_{k=1}^{K_s} \Big( w_{\text{cor}} \big[\max\big(0,\, d_{\text{cor}} - \sigma_S(c_k)\big)\big]^2 + w_{\text{ped}} \big[\max\big(0,\, d_{\text{ped}} - \delta_{\text{ped}}(c_k, \psi_k, \tau_k)\big)\big]^2 \Big)
$$

$d_{\text{term}}$ 沿用现有局部目标到达逻辑。裕度代价只对时间推进的质心样本取平均，避免步态边界的同一时刻因检查了多个转角而在代价中获得更大权重。实现时将硬检查容差内通过的微小负走廊松弛按零计。支撑足点、步态边界转角和执行前碰撞复检继续走原有检查。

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
\bar{U}_{m^*} = \operatorname{clip}_{[-u_{\max}, u_{\max}]}\!\left( \sum_{k \in \mathcal{M}_{m^*}} \frac{\exp\!\big(-(J_k - \rho_{m^*})/\lambda\big)}{\sum_{l \in \mathcal{M}_{m^*}} \exp\!\big(-(J_l - \rho_{m^*})/\lambda\big)} U^{(k)} \right)
$$

**重演与执行前检查。** 走廊并集非凸，且 LFPC 将转向映射到轨迹时包含非线性。同组加权得到的控制提议仍须通过 `rolloutSequence` 复检。失败时沿用原有 `fallback` 逻辑，候选范围包含所有已验证的样本和提议。最终输出仍须通过 `PlannerManager` 的观测时效及执行时间原点复检。诊断分别记录用于加权的组和最终采用序列的方向，并记录组内有效样本数。
