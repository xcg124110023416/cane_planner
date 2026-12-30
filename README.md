# Cane Planner

`cane_planner` 是面向智能导盲杖的 ROS1 Noetic 导航研究项目。导盲杖由人提供前进运动，系统主要负责转向与路径引导。

**当前分支 `planner3-hardware` 在 `mpc-lfpc-prototype` 的 Planner 3 基础上接入实测位姿和航向提示。** 轻量仿真、Gazebo 与实机引导分别使用独立的执行方式。无硬件测试见[实机接口现状](#实机接口现状)。

planner 3 通过 MPPI 加权迭代优化连续转向序列，步长与步宽固定。当前实现以走廊并集约束质心和落脚点，并在停步恢复时检查当前及首步的人杖与行人凸包是否相交；早期 DRF-MPPI 的风险场与速度采样不在这条运行路径中。

![智能导盲杖硬件平台](figure/hardware_current.png)

## 规划模式

四种模式均通过 `kin_replan_node` 和 `PlannerManager` 状态机调度，由 launch 参数 `planner` 选择。

| 参数 | 实现 | 模型与避障方式 |
| --- | --- | --- |
| `planner:=1` | 几何 A* | 二维地图路径搜索，使用地图可通行性查询 |
| `planner:=2` | Kinodynamic A* | 用 LFPC/LIPM 展开步态，默认检查静态障碍与当前行人占用，可切换到原动态风险场 |
| **`planner:=3`** | **A* + FIRI + LFPC MPPI** | **固定步长、步宽，优化连续转向序列；候选须满足质心及落脚点的走廊并集包含，停步恢复须通过当前及首步的预测碰撞检查** |
| `planner:=4` | 运动学采样控制器 `KinematicMppiController` | A* 航点引导，使用单轮车模型采样线速度、角速度，保留动态风险场、可选 CPA 与交互让行逻辑 |

`sim_kin_replan.launch` 和 `kin_replan.launch` 仍默认选择 planner 2，使用当前主线时需显式传入 `planner:=3`。两个 Gazebo 入口默认选择 planner 3。

在 `pedsim_navigation.launch planner:=2` 下，启用当前行人占用并关闭动态风险场时，默认采用 `wpg_match_gait:=true`。WPG 固定采用与 planner 3 相同的 LFPC 纵向和横向偏移参数（0.40 m、0.10 m），保留七个离散转角。每完成一个 0.35 s 支撑步便重新搜索，抵达终点时可在步内停止。求解和等待会影响实际通行时间。设置 `wpg_match_gait:=false` 可恢复原来的三档纵向偏移和距离触发重规划。直接启动 `sim_kin_replan.launch` 时默认关闭该对照模式。

轻量仿真选择 planner 3 后，和 pedsim 共用同一套规划默认配置。两者都启用 SANDO 热力图 A*、四层时空走廊和 LFPC/MPPI，地图和行人来源由各自入口提供。以下流程以这套仿真配置为例。

## Planner 3 的工作方式

```mermaid
flowchart LR
    MAP["局部地图与当前位置"] --> ASTAR["后台周期热力图 A* 至最终目标"]
    ASTAR --> FIRI["FIRI 四层时空走廊"]
    MAP --> FIRI
    PED["当前帧行人观测"] --> HULL["行人凸多边形"]
    HULL --> CV["匀速预测凸包 P(t)"]
    PED --> ASTAR
    CV --> FIRI
    CV --> MPPI
    FIRI --> MPPI["LFPC/LIPM MPPI 加权迭代"]
    MPPI --> EXEC["执行前复检与 STOP 判定"]
    EXEC -->|全部验证通过| COMMIT["提交候选参考并接收首步"]
    COMMIT --> PLANT["轻量仿真每 20 ms 复检并推进 LFPC"]
```

1. **周期全局参考。** 初次 A* 初始化参考，进入执行阶段后默认每 0.2 s 调度后台搜索，从实际位置搜到最终目标。参考路径在 11 × 11 m 移动窗口内绕开已知障碍和当前行人身体框，同时用热力图给预测行人区域和墙边加代价。窗口外的未知区域暂按空闲处理。行人预测范围跟随 MPPI 的实际预测时长，默认 8 步共 2.8 s。后台最多同时运行一个搜索任务。
2. **时空走廊。** FIRI 从实时参考路径前端取最多 3 段，每段最多 1 m。每个时间层从参考路径起点独立膨胀凸区域，避开静态障碍和该时段行人扫过的区域。每次沿路径推进到当前凸区域连续覆盖的最远位置，遇阻时保留已覆盖的前缀。走廊使用与 A* 一致的移动窗口，默认以质心作为走廊起点。MPPI 对候选轨迹使用有效走廊的空间并集做硬检查，并按杖端越出对应时间层的距离打分。
3. **转向优化。** 默认预测 8 步，每轮采样 256 条连续转向序列、迭代 2 轮，逐步相对转角按最短转向角表示，转向幅度由代价衡量。有热启动时沿用上次解移位后的序列；冷启动时用参考路径生成初始转向提议，投影沿路径向前推进。在提议附近施加高斯扰动，按可行序列的代价做指数加权，更新整条序列，并保留直行候选。所有提议均重新检查，步长与步宽固定。
4. **轨迹检查与执行。** 落脚点及每个质心采样点均须在经过地图认证的走廊区域并集内，采样过程中不再逐点查询静态地图，不要求未来人杖凸包完整包含在走廊中。选中序列从原始完整 LFPC 状态重新推演。正常行走准入时跳过首步人杖与行人凸包相交检查，停步恢复仍检查。轻量仿真将首步排入执行，默认每 20 ms 按实际经过的时间推进 LIPM，并检查剩余步态的走廊包含和行人观测有效性；地图版本变化时，仅沿当前步剩余质心轨迹重建执行走廊，继续排除静态格子与当前行人并检查当前支撑脚，避免远处参考失效冻结安全的当前步；地图不变时不重复静态查询。在落脚步边界接入新全局参考并优化下一步。
5. **候选参考提交。** 后台结果先连接到接收时的实际位置，再通过走廊生成、MPPI、观测时效与执行检查，才能替换当前参考。仿真在落脚步边界接入新参考，实际发布间隔受步态与计算耗时影响。搜索失败时仅可继续使用本周期重新验证过的原参考。
6. **失败与停步恢复处理。** 加权序列也必须重新通过完整约束检查。若加权结果不可行，保留本轮已验证的可行候选继续迭代；所有加权更新都失败时使用本轮最佳可行候选。走廊有效但没有可行序列（`NO_FEASIBLE_TIMED_TRAJECTORY` / `NO_FEASIBLE_TRAJECTORY`）时发布 STOP 建议并禁止执行该步。时空走廊模式下，最终选中序列（含回退序列）的前两步还须通过时间层检查。逐个检查步间转向与行走采样点的人杖凸包面积重心，关闭人杖模型时使用人体质心。共享时间边界须同时满足相邻两层，终点前只剩一步时只检查该步。越界触发 `TIME_LAYER_INFEASIBLE`，不再另选序列。进入 STOP 后保持原地，由 10 Hz 状态机持续更新观测、参考路径与时空走廊。连续 `mpc/stop_recovery_cycles`（默认 `3`）轮规划可行、通过上述准入检查且时间同步复检未发现重叠后恢复行走。确认期间发布 `STOP_RECOVERY_WAIT`，发现预测重叠时发布 `STOP_RECOVERY_OVERLAP` 并清零计数。走廊、观测或步态状态失效时记录本轮无步可执行，保留原状态等待重试。

只要有加权结果通过复验，就在各轮通过复验的加权结果中选择代价最低者。热启动序列和参考路径生成的初始序列仍参与采样，只有所有加权结果均不可行时才可作为已验证候选回退执行。局部目标到达只影响距离代价，仍检查完整预测期；只有安全进入实际最终目标范围才允许提前结束。有限采样 MPPI 提供连续优化过程，**不保证严格局部最优或找到所有可行解**。

### 可选的安全裕度打分

此项用于空间走廊对照。关闭时空走廊后，可追加 `mpc_margin_cost_enable:=true`，让 MPPI 用整条预测轨迹上人杖凸包到走廊边界的最小距离打分。凸包碰到或跨过边界时距离按零计。默认的时空走廊使用时间层越界代价。

软阈值 `mpc_d_corridor_comfort` 默认 `0.25 m`，权重 `mpc_w_corridor_margin` 默认 `6.0`。pedsim 对应 `--corridor-comfort` 和 `--corridor-margin-weight`。实验中的物理间距按实际执行位姿和参考几何计算。

### 可选的单周期绕行分组

轻量仿真追加 `mpc_passing_mode_enable:=true`，或在 pedsim 启动器追加 `--passing-mode`。Planner 3 在每次规划中选一名最接近初始预测轨迹的行人。若左右两种绕法各有至少 3 条可行样本，MPPI 先选一组，再在组内加权。其他情况沿用对全部可行样本的加权。该功能默认关闭，可与安全裕度打分独立启用。

需要固定采样随机种子时，轻量仿真使用 `mpc_random_seed:=0`，pedsim 启动器使用 `--mpc-seed 0`。

### 已知局限

真人接收转向提示后需要时间才能改变行走方向。Planner 3 按名义步态规划，延迟建模、补偿与控制方案属于本项目当前范围之外。可选的反应延迟仿真默认关闭。

### 行人输入与适用范围

- `use_pedestrians:=false` 为静态模式；启用后要求持续收到有效观测。
- Planner 3 每帧最多用五个行人规划。有效帧超过五个时，按世界坐标下距人杖的水平距离保留最近五个。此时需要有效的人杖位置。新鲜空帧有效，数组不匹配、非法数值、无效时间戳或缺失 TF 仍会判整帧无效。
- 规划坐标系为 `world`。外部观测按原始时间戳变换；默认最大观测与接收时效均为 **0.5 s**，计算结束、执行前仍需检查。
- 未来行人凸包按观测速度匀速平移。仿真默认使用时空走廊规划，停步恢复时使用 **LFPC 时间同步凸包碰撞检查**。
- 恢复检查默认使用随 LFPC 躯干朝向旋转的完整人杖刚性包络，保留离散姿态与中间转角检查；尚不覆盖采样间连续运动、手杖独立摆动、行人加速度或转向。有限 MPPI 采样没有找到可行序列，不等于证明不存在可行路径。

### LFPC 停步恢复与时间同步避障

对轨迹采样点 `(qᵢ, τᵢ)`，用同一观测帧的凸包 `P₀` 和速度 `v` 预测：

```text
Pᵢ = P₀ + v × [(执行时间原点 − 观测时间戳) + τᵢ]
重叠判定：机器人包络(qᵢ) 与 Pᵢ 相交或接触
```

`τᵢ` 来自 LFPC 实际积分时刻并跨步累积，Z 坐标仍是高度。默认每步按 0.07 s 采样 5 次，最后一个采样时刻为 0.35 s。采样次数计算会校正整数附近的浮点误差，确实不足一个采样间隔的余量仍舍去。机器人包络默认覆盖人体圆盘和前方手杖圆盘，并随预测朝向旋转；行人凸包由带独立余量的身体矩形与方向性社会三角形组合。使用按朝向缓存的分离轴（SAT）判断相交，不在搜索内部重复求 FIRI 或社会力。

正常行走时，MPPI 通过走廊筛选候选轨迹和加权结果。停步恢复时，若当前或首步预测凸包相交，连续可恢复计数清零。原有 0.5 s 行人观测和接收时效仍用于确认本轮输入有效。

支撑脚须在走廊空间并集内。规划和准入不单独检查支撑期内预测行人是否经过落脚点。完整人杖尺寸通过 `human_cane_*` 启动参数调整，`mpc_timed_robot_radius` 仅在关闭完整人杖模型的对照模式中生效。RViz **MPC_TimedCollision** 中同色机器人轮廓与行人凸包对应同一未来时刻，颜色由青到紫，文字标注 `+τ s`；STOP 时红色 `Rejected` 表示一个被拒绝的碰撞样本。最多显示十组预测，完整采样通过 `/mpc/timed_best_path` 输出，各 `PoseStamped.header.stamp` 为时间原点加 `τᵢ`。

当前 A* 刷新和执行衔接见[周期全局参考刷新](docs/development/planning-runtime/periodic-global-reference.md)。

使用空间走廊做对照时，走廊表示静态障碍与当前行人凸包之外的自由空间，停步恢复时仍做时间同步检查。轻量仿真按模型时间逐段执行，保留原 LFPC 离散化决定的有效步时。延迟时单次最多推进 40 ms。执行中受阻会冻结实际位置和步态阶段，后续有效观测复检通过才恢复。检查使用离散姿态。

轻量执行期间，`MPC_HumanCane` 显示实际姿态，`MPC_TimedCollision` 和 `/mpc/timed_best_path` 显示首步剩余预测及对应行人凸包，时间原点随执行进度更新。默认开启的 **MPC_TimedPlan**（`/mpc/timed_plan`）独立保留最近一次选中、且已接受的完整 MPPI 预测，人杖与行人轮廓由青到紫对应未来时刻，文字为 `Plan +τ s`；不再被每 20 ms 的当前步显示覆盖。该图层是原规划时刻的预测快照，可能显示预测中的凸包重叠。新计划会替换它，STOP、本轮无步可执行、行人为空或无效、重置和到达会清除它，标记最多存活 0.6 s。`/mpc/best_traj` 保留最近一次 MPPI 的完整预测。`/mpc/execution_diagnostics` 记录实际阶段、推进量与停车状态。

默认开启的 **MPC_SelectedFootsteps**（`/mpc/selected_footsteps`）显示最终选中轨迹的预测落脚点：蓝色 `L` 为左脚、橙色 `R` 为右脚，数字是本次预测的步序。落点来自最终控制序列的 LFPC 重演，每个支撑相一个；MPPI 加权的是转向控制，不会丢失落点。足印中心对应模型的点支撑位置，矩形尺寸与朝向仅用于示意，不是足部碰撞模型。默认 LFPC 横向参数 `nominal_aw=0.1 m`，在当前步时配置下，稳定直行的两脚横向间距约 41.5 cm；没有额外的显示横移。图层随新计划替换，STOP、重置和到达清除，寿命为 0.6 s；它表示滚动预测，不是实际落脚历史，启用响应延迟时仍显示名义计划。普通 planner 3 和 pedsim 的默认 RViz 配置均已启用。

具体显示颜色、范围与尺寸调整见 [走廊使用说明](docs/PLANNER3_CORRIDOR_USAGE.md)。会影响停车和绕行的实现选择见 [Planner 3 行为说明](docs/PLANNER3_BEHAVIOR_NOTES.md)。

`timed_corridor_preview:=true` 将 RViz 的 **MPC_CorridorPreview** 切换到时空走廊预览。它从完整 A\* 路线的当前位置向前选取最多 3 段，每段最多 1 m。完整的 MPPI 预测时长划为最多 4 层，边界对齐实际步时。默认每层两步，为 0.70 s。四层走廊从早到晚用青蓝、薄荷绿、蓝紫和浅紫区分，时间标签与所在层同色。橙色是行人在这一层扫过的范围，红色表示未覆盖的剩余路径，因预算耗尽而未覆盖时显示黄色。文字显示每层的时间段、凸区域数和结束原因。用 RViz 的 Orbit 视角可看开上下各层。轻量仿真可调 `timed_corridor_max_segments` 和 `timed_corridor_max_segment_length`，pedsim 启动器可用 `--timed-corridor-preview`。时空规划模式直接显示本轮规划使用的走廊，空间对照模式单独生成预览。[SANDO 分段依据](https://github.com/mit-acl/sando/blob/1a738df919f9abe60cee3c1afbecd72579da8f6f/src/sando/sando.cpp#L778-L795)

默认时空模式下，MPPI 和首步执行用各时间层有效区域的空间并集检查质心与落脚点。软代价按单步内杖端（含步态边界转向扫掠）越出对应时间层的最大线性距离除以 `1 + t` 计入，越晚的越界权重越低；质心和落脚点仍受空间并集硬约束，不计入时间层软代价。可用 `mpc_timed_corridor_violation_weight` 调整软代价权重，默认 `6.0`。关闭人杖模型后不再产生杖端时间层惩罚。RViz 展示本轮实际使用的时间层。

### SANDO 热力图 A* 仿真

```bash
roslaunch plan_manage sim_kin_replan.launch planner:=3 use_pedestrians:=true \
  pedestrian_scenario:=dwcg_crossing
```

首次和周期 A* 都用热力图给参考路径打分。墙壁和行人当前身体框不可穿越，行人未来位置和墙边的热度提高经过代价。行人预测仍取 MPPI 的时长，A* 路线作为现有四层走廊的参考。默认仿真从场景 PCD 模拟局部点云，A* 和走廊共用膨胀体素投影出的二维占用格。局部三维 ESDF 更新与静态距离场默认关闭。用 `planner3_disable_esdf:=false` 可在同一局部膨胀地图上保留 ESDF 更新做对照。[全局参考路径更新](docs/development/planning-runtime/periodic-global-reference.md)

轻量仿真和 pedsim 默认将行人热度乘以 `4.0`。对照原倍率时，轻量仿真追加 `astar_sando_pedestrian_heat_weight:=1.0`，pedsim 追加 `--astar-pedestrian-heat-weight 1.0`。该参数只缩放行人热度，墙体热度和当前身体框的硬占用独立计算。

使用二维静态占用地图时，RViz 默认显示静态障碍、全局路径、选中局部轨迹、当前人杖轮廓和行人。**MPC_CorridorPreview** 显示四层彩色走廊和橙色行人扫掠区域，**MPC_TimedPlan** 显示沿选中轨迹预测的人杖凸包及同一时刻的行人凸包，**MPC_SelectedFootsteps** 显示这条轨迹的左右落脚点。

轻量 SANDO 和 pedsim 默认以人杖为中心，在 X、Y 方向各取前后 5.5 米，形成 11 × 11 米的局部窗口。窗口内的点云先按高度过滤，再写入体素并膨胀。**local_inflated_obstacles** 显示同一批膨胀体素，A*、时空走廊和执行复检使用其二维投影。A* 保持原终点，窗口外暂按空闲处理，走廊只生成到窗口边界。**Astar_SandoHeatmap** 显示窗口内的热度。场景全景可用于 RViz 选点，仿真窗口暂不模拟遮挡。

SANDO 仿真默认使用横切面目标。沿参考线向前取 1.2 m，范围不足时在参考段末端取横截面。候选按预计通过时间，计算到对应层区间左右边界的距离 `L` 和 `R`，用 `(|L-R|/(L+R))⁴` 衡量横向偏靠程度。该代价由 `mpc_timed_goal_balance_weight`（默认 1.0）独立加权，区间外仍按越界距离计入目标代价。可用 `mpc_lookahead_dist` 修改前视距离，追加 `mpc_timed_goal_balance_weight:=0` 单独关闭这项代价，或用 `mpc_timed_goal_section_enable:=false` 恢复原追逐点。[局部优化约束](docs/development/planning-runtime/lfpc-mppi.md#time-layered-corridor)

## 编译

使用 ROS1 Noetic、C++14 和 `catkin_tools`。主要原生依赖包括 Eigen、PCL、OpenCV 和 NLopt；FIRI 的 MVIE 优化使用 NLopt。即使只运行静态仿真，编译也需要工作空间中的 `LV-DOT/onboard_detector` 消息包。

以下以工作空间 `~/ws`、仓库位于 `~/ws/src/cane_planner` 为例。从工作空间根目录编译规划包及轻量仿真工具：

```bash
cd ~/ws
source /opt/ros/noetic/setup.bash
catkin build path_searching plan_manage map_generator waypoint_generator \
  -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
```

每个运行终端都需要加载 ROS 和工作空间环境。Gazebo 定位仿真还依赖同一工作空间中的 `FAST-LIO-SAM-QN`、`FAST-LIO-Localization-QN` 及其 Quatro、Nano-GICP 依赖；pedsim 使用单独部署的可选依赖。

## 轻量仿真

### 静态环境

```bash
roslaunch plan_manage sim_kin_replan.launch planner:=3
```

在 RViz 中按需使用 `2D Pose Estimate` 设置起点，再用 `2D Nav Goal` 发送目标。默认 RViz 配置为 [replan.rviz](plan_manage/config/replan.rviz)，固定坐标系为 `world`。

该模式使用仿真地图输入和 LFPC 状态推进，不需要 Gazebo、FAST-LIO 或实机电机。默认不启用行人。

### 单行人确定性场景

```bash
roslaunch plan_manage sim_kin_replan.launch \
  planner:=3 \
  use_pedestrians:=true \
  pedestrian_scenario:=dwcg_crossing
```

在这条命令末尾追加 `timed_corridor_preview:=true` 可查看时空走廊。追加 `mpc_timed_corridor_enable:=true` 则将四层走廊用于局部轨迹检查，并自动显示参与规划的各层。

[pedestrian_scenarios.yaml](plan_manage/config/pedestrian_scenarios.yaml) 提供 `dwcg_crossing`、`dwcg_approach`、`dwcg_stationary` 等单行人场景。上述三个场景在收到导航目标后触发；行人按配置运动或保持静止，到达配置时长后退出本次观测。

编译 `plan_manage` 并重新加载工作空间后，同一启动命令会加载 RViz 的 **行人设置** 面板和 **放置行人** 工具（快捷键 `P`）：

1. 选择“放置行人”，在地图上点击起点并拖拽设置行走方向。行人立即作为静止障碍出现，同时预览去程路线与终点。
2. 在面板设置速度、单程时间和结束行为，点击“应用并复位”。速度范围为 `0–10 m/s`，单程时间为 `0.1–3600 s`；速度为零时可放置静止行人。修改面板数值后需要应用，地图预览和运动才会更新。
3. 勾选“收到机器人导航目标后启动”时，用原有 `2D Nav Goal` 设置机器人目标即可启动／重新开始行人运动；不勾选时点击“开始／继续”。放置行人不会设置机器人目标。

| 结束行为 | 运动规则 |
|---|---|
| 终点停止 | 沿放置方向行走 T 秒，在终点保持静止 |
| 终点消失 | 行走 T 秒后退出行人观测 |
| 返回起点后停止 | 去程 T 秒，反向返回 T 秒，在起点保持静止 |
| 持续往返 | 去程、回程各 T 秒，持续重复 |

“暂停”保持当前位置并持续发布零速度观测，“开始／继续”从暂停位置续走；运行中或结束后再点“开始／继续”会从起点重新开始。“复位”回到起点并等待启动，“清除”移除行人并持续发布新鲜空观测。交互控制只支持零或一个行人的确定性场景，不控制 pedsim 或 Gazebo 行人。没有已记忆的配置时，原有 YAML 场景在首次交互前保留其运动方式；旧 `loop` 表示瞬移回起点，旧 `patrol` 的 `period` 表示以起点为中心的完整往返周期。

**默认记住上次配置。** 交互放置、应用或加载成功后会自动保存起点、朝向、速度、时间及结束／触发方式。下次使用同一场景、配置文件和坐标系启动时，自动恢复到配置的起点等待启动；清除后的空场景也会被记住。面板中尚未应用的数值和运行进度不会被恢复。

**直接在面板加载文件。** 点击“保存场景”导出已应用的设置；以后点击“加载场景”，选择 YAML 即可立即恢复配置和地图预览。支持此前由面板导出的文件。加载失败会保留当前行人；新格式带有坐标系信息，坐标系不匹配时会提示错误。

需要固定从指定文件启动时，也可使用以下参数；`pedestrian_remember_last:=false` 表示本次忽略并停止更新自动记忆，直接采用启动文件：

```bash
roslaunch plan_manage sim_kin_replan.launch \
  planner:=3 use_pedestrians:=true \
  pedestrian_scenario:=custom_pedestrian \
  pedestrian_scenario_config:=/absolute/path/pedestrian_custom.yaml \
  pedestrian_remember_last:=false
```

保存的场景加载后在起点等待启动，坐标属于当前仿真坐标系（planner 3 为 `world`）。若面板被关闭，可通过 `Panels → Add New Panel → plan_manage/PedestrianPanel` 加回；工具通过工具栏 `+ → plan_manage/PlacePedestrian` 加回。

中文面板依赖中文字体，包中已声明 `fonts-wqy-microhei` 运行依赖。若源码构建环境显示方框，安装该字体（`sudo apt install fonts-wqy-microhei`）后重启 RViz。

`mixed` 等确定性多人配置保留作历史实验，planner 3 现在接受最多五人，但现有确定性面板仍只编辑单人。确定性行人源、pedsim 桥接、Gazebo 真值桥接与实机检测器应按场景选择一个，避免向同一观测话题发布相互冲突的数据。

### 可选 pedsim 场景

pedsim 用于观察社会力模型下的单人及多人响应（当前最多五人）。需先在独立工作空间部署与 [upstream-manifest.json](plan_manage/config/pedsim/upstream-manifest.json) 匹配的补丁版本；普通上游安装或旧补丁版本不能直接替代。

部署说明见 [DEPLOYMENT.txt](plan_manage/config/pedsim/DEPLOYMENT.txt)，场景与整轮操作见 [USAGE.txt](plan_manage/config/pedsim/USAGE.txt)。入口脚本目前含本机工作空间路径，换环境时需先对齐脚本中的路径与依赖。

```bash
bash "$(rospack find plan_manage)/scripts/start_pedsim_navigation.sh" \
  start --world blank --scenario crossing
```

默认 `--world blank` 使用 pedsim 官方 `blank_world.xml` 的 30×30 m 场地，整体平移为 `[-15,15]²`，同一墙体生成行人场景和规划 PCD。`--world office` 使用与轻量仿真相同的办公室 PCD。pedsim 从 `sim_kin_replan.launch` 继承 planner 3 默认参数，两个入口均使用热力图 A*、11 × 11 m 移动窗口和四层时空走廊。旧命令中的 `--timed-corridor` 仍可使用。

两种地图均支持 `headon`、`overtake`、`crossing`；空场地另有 `crowd_2`、`crowd_5` 多人场景。脚本生成场景并启动 planner 3、pedsim 和桥接，使用独立 ROS master，默认端口 `11551`。空场地的默认配置见 [blank_scenarios.yaml](plan_manage/config/pedsim/blank_scenarios.yaml)，办公室配置见 [scenarios.yaml](plan_manage/config/pedsim/scenarios.yaml)。新场地建议在 RViz 将机器人放在 `(-5,0)`，朝向 `+X`，终点设置为 `(5,0)`（超越场景为 `(6,0)`）；启动器只打印建议，不自动设置起终点。无人测试可加 `--no-rviz`。

启动器在自有 master 上先启用 `/use_sim_time`，再启动单调时钟驱动的 `/clock`；机器人、行人、桥接和 RViz 共用该仿真时间，按实际单调时间以 1 倍速推进，避免 WSL/系统校时造成观测突然过期。真实机器人输入中断仍按原 0.5 s 规则锁定；时钟进程退出会结束本轮。沿用上面的命令重启即可使用。直接手动 launch 的部署需自行提供一致的时钟，不能在运行中切换时间模式；Gazebo 使用其自身时钟。

默认 `--pedestrian-mode interactive` 中，行人只对当前朝向左右各 110°、总共 220° 视野内的人杖产生避让响应；视野外关闭对人杖的社会力。运动时朝向随实际速度更新，静止后保留最后朝向，编辑复位时使用设置的起始朝向；旧 XML 场景在未指定朝向时以初始目标方向初始化。这采用论文的 220° 角度，并按本项目实验要求增加“视野外为零”的规则，论文只明确了视野内增强。视野不包含墙体遮挡判断，墙体与行人之间的交互保持原样。检验规划器自身避障能力时，使用独立模式：

```bash
bash "$(rospack find plan_manage)/scripts/start_pedsim_navigation.sh" \
  start --world blank --scenario crowd_5 --pedestrian-mode independent
```

独立模式只关闭仿真端行人对机器人的社会力，保留目标驱动、墙体和行人间社会力；行人可能减速或绕开其他行人，但不会主动让开人杖。模式在整轮启动时选择，编辑、复位和加载场景不改变它；终端打印当前模式。规划端社会力凸包与 CV 预测碰撞检查不变，橙色机器人力箭头仍表示规划端估计，不代表仿真端行人还在避让。手动 launch 对应 `pedestrians_avoid_robot:=false`；切回交互模式使用 `--pedestrian-mode interactive`。

空场地使用专用“社会力行人”面板，可编辑零至五人。点“新增”，再用“行人起点”（P）在地图点击并拖拽设置起点/朝向，“行人终点”（K）设置目标，“选择行人”（U）或下拉框切换行人。交互模式下选中行人后显示青色 220° 视野扇区和当前朝向箭头；扇区 1 m 半径仅示意角度，不表示作用距离，独立模式不画该扇区。面板设置期望速度和终点停止、返回起点后停止或持续往返；参考单程时间用于按朝向计算终点，实际到达时间由社会力运动决定。

修改起终点、应用、增删或加载会把全部行人复位等待，机器人保持当前状态。“暂停行人”冻结行人并持续发布真实静止观测。“保存场景／加载场景”操作已应用的多人 YAML 配置；默认按预设场景分别记忆，下次启动恢复配置并复位等待。加 `--fresh-scene` 可忽略且不写自动记忆，回到 YAML 预设；`--editor-state-file PATH` 可指定独立记忆文件。办公室入口暂不支持交互编辑。详见 [社会力场景编辑说明](docs/development/operator-visualization/social-scene-editor.md)。

RViz 的 `MPC_ActiveCorridor` 同时显示规划端力估计：地图斥力为青色、机器人斥力为橙色、其他行人斥力为蓝色、合力为紫红色，观测速度为绿色；文字标记 `Planner force estimate`。这些力用于塑造规划凸包，pedsim 运动由其自身社会力驱动。人工计算范围的裁剪边缘不产生力，零向量不画箭头。

桥接等待编辑器就绪、导航目标和新鲜 LFPC 里程计后释放仿真。空场地默认勾选“新机器人目标时复位并启动全部行人”；取消后应用，可手动开始／暂停行人。`FAULT_RESTART_ROUND` 表示当前轮次已锁定故障，需在该入口终端用 Ctrl+C 结束整轮再重新启动；恢复输入、编辑场景或手动 unpause 不会清除故障。状态话题为 `/pedsim_single_bridge/status` 和 `/pedsim_simulator/guard_status`，在该轮次的 master 上查看。

同一轮可连续测试：到达后直接发送新目标，或重新用 `2D Pose Estimate` 放置机器人后再选目标。已放置的 LFPC 机器人在等待目标时持续发布当前位置和零速度，重新设置起点不会中断位姿心跳；未设置初始位姿时不生成机器人观测。

## Gazebo 与重定位仿真

在已经编译并加载定位工作空间环境后，分别在两个终端运行：

```bash
# 终端 1：Gazebo、planner 3 与 RViz
roslaunch plan_manage gazebo_localization_mpc.launch \
  planner:=3 gui:=true rviz:=true start_teleop:=false
```

```bash
# 终端 2：FAST-LIO 与地图重定位
roslaunch fast_lio_localization_qn sim_corridor_175_fastlio.launch rviz:=false
```

定位输出 `/localization_odom` 和 `/corrected_current_pcd` 后，再在 RViz 发送目标。规划器用定位位姿重锚定 LFPC，并通过 `/cmd_vel_footprint` 输出前进速度与角速度，模拟人的推行和导盲杖转向。

`gazebo_localization_mpc.launch` 默认加载保存的 PCD 作为全局静态地图，局部 SDF 接收定位后的点云。地图路径可用 `static_map_pcd` 覆盖；默认文件依赖配套 FAST-LIO 工作空间。

planner 3 下两个 Gazebo 入口默认关闭行人。仓库自带动态世界含多个行人，planner 3 每帧上限为五人；启用行人时还需提供匹配的有效观测源，单独打开动态世界不能代替观测输入。

## 实机接口现状

实机入口为 `kin_replan.launch`。Planner 1、2 继续使用 L1，默认 planner 2 会打开原有串口。**仅做软件验证时不要直接运行默认入口。** Planner 3 单独使用航向桥，默认串口关闭。

### 无硬件验证

在工作区完成 `catkin build plan_manage` 并加载 devel/setup.bash 后，在本仓库根目录运行

```bash
python3 plan_ctrl/test/test_heading_bridge.py
python3 plan_manage/test/measured_guidance_smoke.py
```

脚本启动私有 ROS master，使用合成里程计、TF、已配准点云与行人状态。它从伪终端读回 STM32 四字节帧，检查静止、转向、失联、阻挡、恢复，再由模拟使用者按串口偏角转向，直至进入目标半径。测试不启动任何传感器或真实串口。

已有外部数据源时，可单独启动无串口预览

```bash
roslaunch plan_manage kin_replan.launch planner:=3 start_sensors:=false use_pedestrians:=true
```

- 输入为 `/Odometry`、`/cloud_registered` 和世界坐标下的目标 `/move_base_simple/goal`。点云须已配准到与 world 重合的坐标系。定位按消息时间组合 world 到里程计参考系、里程计位姿、子坐标系到 cane_base 的安装变换。当前实机配置将 camera_init 与 world 对齐、body 与 cane_base 重合。需要在台架核实外参以及用杖体位姿近似人体位置的误差。
- 默认 `start_sensors:=true` 启动 RealSense、Livox 和 Faster-LIO，需另装 `realsense2_camera`、`livox_ros_driver2`、`faster_lio`。行人检测源另启，`use_pedestrians:=true` 时必须持续发布 `/onboard_detector/dynamic_obstacles_info`，无人时也要发布有效空帧。关闭时不做行人预测。
- 规划器以 10 Hz 定时运行，每轮从最新实测位姿、零初速度和固定的名义起始支撑侧重新推演，不估计真实脚相，不沿预测结果移动定位起点，也不沿用假定已迈一步的控制序列。可通过 `user_step_length`、`user_step_width`、`support_duration` 设置 LFPC 纵向偏移、横向偏移和名义支撑时长，默认 0.40 m、0.10 m、0.35 s。实测轨迹不记录虚拟落脚点。
- `/cane/measured_pose` 为 world 下实测位姿。每轮通过检查后，`/cane/heading_cue`（PoseArray）用一个位姿记录预测起点和首步目标航向，空数组撤销引导。桥以约 20 Hz 计算目标航向与当前航向的最短角差，取反、限幅至 ±45° 并截断为整数，在 `/cane/angle_deg` 发布。仅显式设置 `heading_port` 才打开 115200 串口并发送 `43 01` 加大端有符号 16 位角度。
- 定位或已更新距离场的点云过期（0.5 s）、启用的行人观测失效、无可行规划或到达时撤销引导。桥另按 ROS 时间和单调时钟检查定位（0.5 s）与指令（0.3 s）。撤销时 `/cane/hold=true` 并发零偏差。有效直行同样可能是零偏差。

**台架边界** 目前只验证上位机。零偏差不能代替提示使用者停步或电机急停。上位机断电、进程崩溃或拔线时无法保证送出零帧。载人联调前需验证固件失联保护、角度方向、独立停步提示及实际传感器时序。

## Planner 3 参数

公共配置在 [algorithm.launch](plan_manage/launch/include/algorithm.launch)。下表为当前 launch 加载值，参数位于 `/kin_replan_node/` 私有命名空间；直接使用 C++ 缺省值时可能不同。

| 参数 | 当前值 | 含义 |
| --- | --- | --- |
| `mpc/horizon_steps` | `8` | 预测步数 |
| `mpc/num_samples` | `256` | 每轮序列数，可由启动参数 `mpc_num_samples` 覆盖 |
| `mpc/mpc_iters` | `2` | 加权优化迭代轮数 |
| `mpc/temperature` | `0.4` | 指数权重温度；越小越偏向低代价样本 |
| `mpc/sigma_api` | `0.35 rad` | 连续转角高斯扰动标准差，兼顾冷启动转弯探索 |
| `mpc/random_seed` | `0` | 初始化随机种子；运行中不逐周期重新播种 |
| `mpc/timed_collision_enable` | `true` | 启用 MPC 行人匀速预测几何 |
| `mpc/timed_corridor_enable` | 轻量仿真与 pedsim 为 `true`，公共入口缺省为 `false` | 用各层空间并集约束全程，按各步对应层计算越界软代价 |
| `mpc/timed_corridor_violation_weight` | `6.0` | 各步预测的时间层越界代价权重 |
| `mpc/keep_warm_start_on_replan` | `false` | 实验参数。启动时加 `mpc_keep_warm_start_on_replan:=true`，周期 A* 更新时保留移位后的转向序列作为 MPPI 采样初值，仍按新目标和走廊优化、复验。 |
| `mpc/horizon_turn_limit_enable` | `true` | 在整个预测时域限制每步相对转角 |
| `mpc/point_corridor_enable` | `true` | 以质心生成和重建走廊。设为 `false` 可恢复起点人杖凸包约束 |
| `mpc/first_step_turn_limit_deg` | `45.0` | MPPI 预测时域内每步相对转角的绝对值上限（度），`0` 关闭 |
| `mpc/stop_recovery_cycles` | `3` | STOP 后恢复行走所需的连续安全规划周期数 |
| `human_response/enabled` | `false` | 仅轻量 planner 3：启用实际 LFPC 转向响应延迟 |
| `human_response/reaction_delay` | `0.3` | 提示延迟秒数；生效时刻受步态边界与计算调度影响 |
| `mpc/timed_robot_radius` | `0.25 m` | 关闭完整人杖时的质心包络半径 |
| `mpc/nominal_al` | `0.40 m` | 固定步长参数，由 launch 参数 `user_step_length` 提供 |
| `mpc/nominal_aw` | `0.1 m` | LFPC 横向控制偏置；当前步时下稳定直行两脚横向间距约 41.5 cm，不等同于该参数值 |
| `lfpc/t_sup` | `0.35 s` | 单支撑相持续时间 |
| `lfpc/delta_t` | `0.07 s` | 单步内质心采样间隔 |
| `mpc/w_goal` | `25.0` | 局部目标距离代价权重 |
| `mpc/w_steer` | `0.5` | 转角幅度代价权重 |
| `mpc/w_dapi` | `0.2` | 相邻步转角变化代价权重 |
| `manager/global_replan_period` | `0.2 s` | planner 3 全局重搜周期，启动参数 `global_replan_period`，支持 `0.1..5 s` |
| `manager/lookahead_dist` | `3.0 m` | 沿全局参考选择局部目标的前瞻距离 |
| `convex_corridor/local_radius` | `3.0 m` | 走廊局部地图查询与扩展范围参数 |
| `convex_corridor/max_segment_length` | `1.0 m` | 自适应模式的前向保护长度上限；旧模式的最大分段长度 |
| `convex_corridor/adaptive_sampling` | `true` | 根据连续覆盖范围推进生成位置 |
| `convex_corridor/planning_length` | `8.0 m` | 实际规划参考长度 |
| `convex_corridor/preview_period` | `0.2 s` | 远处预览周期，支持 `0.1..5 s`，默认与全局刷新同相位 |
| `convex_corridor/preview_length` | `20.0 m` | 远处预览长度，0 为剩余整条路线 |
| `human_cane/enabled` | `true` | 完整人杖刚性包络 |
| `human_cane/body_radius`、`cane_length`、`front_radius`、`margin` | `0.25/0.65/0.12/0.03 m` | 人体半径、前伸距离、前端半径和余量 |
| `astar/w_clearance` | `1.0` | A* 离障碍距离的软偏好权重 |
| `astar/clearance_sigma` | `0.8 m` | A* 偏好的额外离障碍距离范围 |
| `astar/w_pedestrian_prediction` | `4.0` | 后台 A* 的行人预测代价权重。轻量仿真可传 `astar_pedestrian_weight:=0` 关闭此项做对照 |

预测步数支持 `1..32`，每轮序列数 `1..4096`，迭代次数 `1..16`；温度须为有限正数，扰动幅度须为有限非负数。每轮保留当前提议与本周期最佳可行序列两个槽位，其余使用成对正负高斯扰动；序列数小于 3 时没有随机探索。参数在节点初始化时读取。

planner 3 始终固定步长、步宽，只优化转角；`sigma_al`、`sigma_aw`、`fix_step_params`、`use_best` 不控制它。原 `beam_width` 已移除。DRF、CPA 与交互让行参数主要保留给 planner 4；planner 3 的走廊和无效结果 STOP 为强制逻辑。

## 话题与调试

| 话题 | 类型 | 用途 |
| --- | --- | --- |
| `/move_base_simple/goal` | `geometry_msgs/PoseStamped` | RViz 导航目标 |
| `/onboard_detector/dynamic_obstacles_info` | `onboard_detector/DynamicObstacles` | 行人位置、速度、完整尺寸及观测头信息 |
| `/astar/path` | `nav_msgs/Path` | 全局参考路径 |
| `/mpc/convex_corridor` | `visualization_msgs/MarkerArray` | FIRI 走廊及 planner 3 行人多边形可视化 |
| `/mpc/corridor_preview` | `visualization_msgs/MarkerArray` | 浅色远处预览，不能授权运动或触发 STOP |
| `/mpc/human_cane` | `visualization_msgs/MarkerArray` | 当前及选中轨迹上的完整人杖外形 |
| `/mpc/convex_corridor_debug` | `std_msgs/String` | 走廊可行性、失败原因和路径恢复诊断 |
| `/mpc/best_traj` | `visualization_msgs/Marker` | 当前选中的预测轨迹 |
| `/mpc/selected_footsteps` | `visualization_msgs/MarkerArray` | 最终选中 LFPC 轨迹的左右脚预测落点及步序 |
| `/mpc/timed_best_path` | `nav_msgs/Path` | 带未来时间戳的选中轨迹；无有效动态预测时为空 |
| `/mpc/timed_collision` | `visualization_msgs/MarkerArray` | 同时刻机器人包络、匀速预测行人凸包及冲突样本 |
| `/mpc/timed_plan` | `visualization_msgs/MarkerArray` | 最近一次选中的完整预测快照，独立于当前步执行显示 |
| `/mpc/path` | `nav_msgs/Path` | 累积轨迹历史 |
| `/mpc/sample_trajectories` | `visualization_msgs/MarkerArray` | 最后一轮的有界采样显示；青色可行、橙色拒绝 |
| `/mpc/optimization_evidence` | `std_msgs/Float64MultiArray` | 采样数、加权复检、有效样本量、逐轮代价及重演结果 |
| `/mpc/debug_metrics` | `std_msgs/Float64MultiArray` | 规划耗时、拒绝计数和执行代价 |
| `/mpc/transaction_diagnostics` | `std_msgs/Float64MultiArray` | 观测时效、事务耗时及是否执行 LFPC 积分 |
| `/mpc/execution_diagnostics` | `std_msgs/Float64MultiArray` | 轻量仿真的实际步态阶段、推进量、停车状态及复检耗时 |
| `/mpc/human_response_diagnostics` | `std_msgs/Float64MultiArray` | 可选转向延迟实验的提示/生效时间、实际方向与保护介入计数 |
| `/mpc/human_response` | `visualization_msgs/MarkerArray` | 最新引导方向、实际朝向与延迟/保护文字 |
| `/mpc/stop_advice`、`/mpc/stop_reason` | `std_msgs/Bool`、`std_msgs/String` | 停止建议及原因 |
| `/sim_odom` | `nav_msgs/Odometry` | 轻量仿真的 LFPC 状态与静止心跳 |
| `/cmd_vel_footprint` | `geometry_msgs/Twist` | Gazebo 模式下的速度输出 |

`/mpc/debug_metrics` 保留原有 0–25 索引，5 为动态拒绝数，19 为仅空间模式标志；新增 26=时间检查启用且有行人，27=时间检查点数，28=已执行凸包复查，29=复查通过（仅当 28 为 1 时有效）。距离和 CPA 指标仍为 `-1`，SAT 相交结果不冒充欧氏距离。

MPPI 模式下，索引 1 为全部采样中的可行比例，7 为实际采样总数，16/17 为可行采样数，20/21 为加权检查／全轮加权失败后回退标志；拒绝计数包含加权检查与重演，不是独立轨迹数。索引 2 是本轮所有已验证候选的最低代价，22 是实际执行序列代价，两者可能不同。`optimization_evidence` 的 0–13 为固定头，随后依次为各轮最低已验证代价、各轮加权结果代价；`-1` 表示不可用。最低代价曲线非增只表示保留了最佳候选，不是最优性证明；执行前时效与碰撞复查仍以 STOP 和索引 28/29 为准。

里程计和点云输入由 launch remap 决定：轻量仿真使用仿真生成器；FAST-LIO 使用 `/Odometry`、`/cloud_registered`；重定位入口使用 `/localization_odom`、`/corrected_current_pcd`。

用 `/mpc/stop_reason` 查看无可行轨迹或近期时间层不满足时的 STOP 建议。走廊、行人观测或步态状态失效时，从 `Step unavailable` 日志和 `/mpc/convex_corridor_debug` 查看原因。`Float64MultiArray` 的字段含义应按消息的 `layout.dim[].label` 和发布代码读取；采样可行比例不是碰撞概率。

轻量仿真录包：

```bash
rosrun plan_manage record_lightweight_mpc_eval.sh planner3_trial
```

pedsim 独立轮次使用配套入口的 `record` 子命令，以连接正确的 master：

```bash
bash "$(rospack find plan_manage)/scripts/start_pedsim_navigation.sh" \
  record --label planner3_pedsim_trial
```

## 测试与静态失败回放

从工作空间根目录构建并运行已注册的 C++ 测试：

```bash
catkin build path_searching plan_manage --no-deps --catkin-make-args tests
catkin test path_searching plan_manage
catkin_test_results build/path_searching
catkin_test_results build/plan_manage
```

测试覆盖 A* 边碰撞、FIRI 几何、MVIE 数值情况、行人多边形、MPPI 连续优化、加权复检、热启动、轨迹与代价，以及 manager 的 STOP、里程计心跳和观测事务等。测试通过与实际导航场景验证需分别记录。

planner 3 会记录每个目标的首个符合条件的静态走廊失败快照，保存路径见运行日志。使用同一生成器回放：

```bash
rosrun path_searching convex_corridor_replay /path/to/failure.snapshot
```

当前快照回放仅覆盖静态输入；动态行人几何的精确运行时回放尚未实现。

## 代码与文档入口

| 路径 | 职责 |
| --- | --- |
| [planner_manager.cpp](plan_manage/src/planner_manager.cpp) | 状态机、全局路径、行人事务、走廊恢复与执行 |
| [mpc_controller.cpp](path_searching/src/mpc_controller.cpp) | planner 3 的 LFPC MPPI 连续转向优化 |
| [convex_corridor.cpp](path_searching/src/convex_corridor.cpp) | FIRI 几何分离、MVIE 与走廊证书 |
| [pedestrian_polygon.cpp](path_searching/src/pedestrian_polygon.cpp) | 当前帧行人凸多边形 |
| [lfpc.cpp](path_searching/src/lfpc.cpp) | LFPC 落脚控制与 LIPM 状态推演 |
| `plan_env/` | 局部 SDF/ESDF、静态地图后端和碰撞查询 |
| `plan_manage/launch/`、`plan_manage/config/` | 场景入口、参数与 RViz 配置 |
| `plan_ctrl/`、`plan_ctrl2/`、`omniGKF_ctrl/` | 路径跟踪与硬件接口 |
| `bspline/`、`bspline_opt/` | B 样条表示与优化；当前 planner 2 已关闭拟合调用 |
| `Utils/`、`LFPC/` | 地图与硬件工具、Python 步态参考原型 |

当前运行约定见 [docs/development/planning-runtime/](docs/development/planning-runtime/index.md)，重点是 [静态 FIRI](docs/development/planning-runtime/static-firi-corridor.md)、[周期全局参考刷新](docs/development/planning-runtime/periodic-global-reference.md) 和 [行人观测事务](docs/development/planning-runtime/current-frame-pedestrian-corridor.md)。FIRI 改编代码的来源与许可见 [FIRI_NOTICE](path_searching/FIRI_NOTICE)。

<details>
<summary>系统结构与运行界面</summary>

以下图片展示早期版本的系统结构、定位与仿真界面。

![早期系统结构](figure/current_system_overview.png)
![早期 RViz 运行界面](figure/runtime_rviz.png)
![FAST-LIO 重定位示例](figure/fast_lio_relocalization.png)
![Gazebo 走廊行人场景](figure/gazebo_world_pedestrians.png)
![Gazebo 重定位运行界面](figure/gazebo_relocalization_runtime.png)
![Gazebo 重定位界面细节](figure/gazebo_relocalization_runtime_detail.png)

</details>
