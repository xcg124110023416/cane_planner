# Cane Planner

`cane_planner` 是面向智能导盲杖的 ROS1 Noetic 导航研究项目。导盲杖由人提供前进运动，系统主要负责转向与路径引导。

**当前开发重点是 `mpc-lfpc-prototype` 分支中的 planner 3：A* 全局路径、FIRI 凸走廊与 LFPC/LIPM MPPI。** 主要验证入口为轻量仿真；仓库同时保留其他规划模式、Gazebo 仿真和早期实机控制接口。

planner 3 通过 MPPI 加权迭代优化连续转向序列，步长与步宽固定。当前实现以走廊并集约束质心和落脚点，并在执行首步时做时间同步行人碰撞检查；早期 DRF-MPPI 的风险场与速度采样不在这条运行路径中。

![智能导盲杖硬件平台](figure/hardware_current.png)

## 规划模式

四种模式均通过 `kin_replan_node` 和 `PlannerManager` 状态机调度，由 launch 参数 `planner` 选择。

| 参数 | 实现 | 模型与避障方式 |
| --- | --- | --- |
| `planner:=1` | 几何 A* | 二维地图路径搜索，使用地图可通行性查询 |
| `planner:=2` | Kinodynamic A* | 搜索步长、步宽和转角；用 LFPC/LIPM 展开步态，检查质心静态碰撞并加入行人风险场代价与阈值拒绝 |
| **`planner:=3`** | **A* + FIRI + LFPC MPPI** | **固定步长、步宽，优化连续转向序列；候选须满足质心及落脚点的走廊并集包含，执行首步须通过时间同步行人检查** |
| `planner:=4` | 运动学采样控制器 `KinematicMppiController` | A* 航点引导，使用单轮车模型采样线速度、角速度，保留动态风险场、可选 CPA 与交互让行逻辑 |

`sim_kin_replan.launch` 和 `kin_replan.launch` 仍默认选择 planner 2，使用当前主线时需显式传入 `planner:=3`。两个 Gazebo 入口默认选择 planner 3。

## Planner 3 的工作方式

```mermaid
flowchart LR
    MAP["最新地图与当前位置"] --> ASTAR["后台周期全局 A* 至最终目标"]
    ASTAR --> FIRI["FIRI 当前帧动态空间走廊"]
    MAP --> FIRI
    PED["当前帧行人观测"] --> HULL["行人凸多边形"]
    HULL --> ASTAR
    HULL --> CV["匀速预测凸包 P(t)"]
    CV --> MPPI
    FIRI --> MPPI["LFPC/LIPM MPPI 加权迭代"]
    MPPI --> EXEC["执行前复检与 STOP 判定"]
    EXEC -->|全部验证通过| COMMIT["提交候选参考并接收首步"]
    COMMIT --> PLANT["轻量仿真每 20 ms 复检并推进 LFPC"]
```

1. **周期全局参考。** 初次 A* 初始化参考；进入执行阶段后，默认每 0.2 s 调度后台搜索，从请求时的实际位置到最终目标搜索完整路径，读取选定静态地图副本，并将当前行人凸包临时叠加为障碍。后台搜索还根据步长和步时估计每段的到达时间。若折线在同一时刻穿过匀速预测的行人凸包，该段增加 `astar/w_pedestrian_prediction × 路段长度` 的代价。预测范围跟随 MPPI 在默认步态下实际展开的时长，约 2.8 s。最多一个搜索任务，忙时跳过调度，不阻塞局部执行。搜索范围覆盖整张地图，不再只修补某一局部路段，也不等待 MPPI 失败。保留全部折线顶点，用于目标选择、跟踪、走廊和显示。
2. **空间走廊。** FIRI 默认根据当前区域对原始路径的连续覆盖范围推进，同时排除完整静态栅格和当前行人凸包，只保护实际当前姿态的人杖凸包；未来参考按质心折线覆盖，不叠加预测人杖外形。弯角的保护段无法共同分隔时缩短分段，避免要求一块凸区域跨过整个弯角。行人观测按速度补偿到本次生成时刻；这是当前空间 DWCG，不含未来时间维度。规划长度默认 8 m，远处几何阻挡时可使用已验证的安全连续前缀，完整 MPPI 预测仍须通过所有检查。新 A* 候选须通过完整活动长度验证；候选失败时重新验证旧路线，不退回纯静态走廊。远处预览默认 20 m，仅用于显示，默认也按 0.2 s 的相位调度。
3. **转向优化。** 默认预测 10 步，每轮采样 256 条连续转向序列、迭代 2 轮，逐步相对转角按最短转向角表示，转向幅度由代价衡量。有热启动时沿用上次解移位后的序列；冷启动时用参考路径生成初始转向提议，投影沿路径向前推进。在提议附近施加高斯扰动，按可行序列的代价做指数加权，更新整条序列，并保留直行候选。所有提议均重新检查，步长与步宽固定。
4. **轨迹检查与执行。** 落脚点及每个质心采样点均须在经过地图认证的走廊区域并集内，采样过程中不再逐点查询静态地图，不要求未来人杖凸包完整包含在走廊中。选中序列从原始完整 LFPC 状态重新推演。启用行人时，执行前按最新时间原点检查当前姿态和首步的机器人包络是否与匀速预测行人凸包相交。轻量仿真将首步排入执行，默认每 20 ms 按实际经过的时间推进 LIPM，并检查剩余步态的走廊包含与最新行人碰撞；地图版本变化时，仅沿当前步剩余质心轨迹重建执行走廊，继续排除静态格子与当前行人并保护实际当前人杖凸包，避免远处参考失效冻结安全的当前步；地图不变时不重复静态查询。在落脚步边界接入新全局参考并优化下一步。
5. **候选参考提交。** 全局 A* 搜索质心参考折线，检查完整占用格及当前行人叠加层，不再检查未来人杖平移或转角包络；同一静态栅格距离场提供离墙偏好。后台结果先连接到接收时的实际位置，再通过活动静态走廊重建、MPPI、原观测时效与执行时间复查，才能替换当前参考；刷新不会重置实际 LFPC 状态。轻量仿真在落脚步边界接入新参考，实际发布间隔受步态与计算耗时影响。搜索失败时仅可继续使用本周期重新验证过的原参考。
6. **失败处理。** 加权序列也必须重新通过完整约束检查。若加权结果不可行，保留本轮已验证的可行候选继续迭代；所有加权更新都失败时使用本轮最佳可行候选。无有效走廊、无可行序列或行人数据无效时，发布 STOP 建议；轻量仿真保持 LFPC 状态并发布静止里程计，Gazebo 输出零速度。

加权更新可行时，从初始可行提议和各轮可行加权结果中选择代价最低者，避免相对已验证的热启动解退化。局部目标到达只影响距离代价，仍检查完整预测期；只有安全进入实际最终目标范围才允许提前结束。有限采样 MPPI 提供连续优化过程，**不保证严格局部最优或找到所有可行解**。

### 可选的安全裕度打分

Planner 3 默认关闭安全裕度打分。轻量仿真可追加 `mpc_margin_cost_enable:=true`，pedsim 启动器可追加 `--margin-cost`。启用后，MPPI 取预测人杖凸包到走廊并集边界的最小距离，用最接近的那个采样姿态打分。凸包碰到或跨过边界时距离按零计。执行前首步仍要通过时间同步行人碰撞检查。

软阈值 `mpc_d_corridor_comfort` 默认 `0.25 m`，权重 `mpc_w_corridor_margin` 默认 `6.0`。pedsim 对应 `--corridor-comfort` 和 `--corridor-margin-weight`。实验中的物理间距按实际执行位姿和参考几何计算。

### 可选的单周期绕行分组

轻量仿真追加 `mpc_passing_mode_enable:=true`，或在 pedsim 启动器追加 `--passing-mode`。Planner 3 在每次规划中选一名最接近初始预测轨迹的行人。若左右两种绕法各有至少 3 条可行样本，MPPI 先选一组，再在组内加权。其他情况沿用对全部可行样本的加权。该功能默认关闭，可与安全裕度打分独立启用。

配对实验可在轻量仿真设置 `mpc_random_seed:=0`，在 pedsim 启动器设置 `--mpc-seed 0`。阶段 3 记录了迎面、横穿与双人交会的完整导航结果，并提供在相同规划输入上重放分组决策的工具。[实验方法与结果](docs/PLANNER3_MPPI_STAGE3_RESULTS.md)

### 可选的转向反应延迟实验

planner 3 的轻量仿真默认仍使用理想执行。追加 `human_response_enable:=true human_reaction_delay:=0.3` 可只启用**转向引导反应延迟**，例如：

```bash
roslaunch plan_manage sim_kin_replan.launch \
  planner:=3 use_pedestrians:=true pedestrian_scenario:=dwcg_crossing \
  human_response_enable:=true human_reaction_delay:=0.3
```

pedsim 启动器使用同一执行模型：

```bash
bash "$(rospack find plan_manage)/scripts/start_pedsim_navigation.sh" \
  start --world blank --scenario crowd_5 --pedestrian-mode independent \
  --human-response --reaction-delay 0.3
```

提示到期前，模拟人沿已响应的方向继续 LFPC 行走，到期后在下一个步态边界采用新提示。规划始终从实际 LFPC 状态开始，不把实际位置拉回预测轨迹；名义步长参数不变，转向增益、转速限制、步长扰动等其他因素本轮不启用。去掉上述参数就是原理想跟随对照，启用后设置延迟 `0.0` 则为零延迟对照。

RViz **MPC_HumanResponse** 的黄色箭头表示最新引导方向，蓝色箭头表示实际朝向，文字显示配置延迟、最近一次实际生效延迟及保护介入次数。LFPC 只能在步态边界转向，实际延迟包含边界等待、规划和回调耗时，可能大于配置值。`/mpc/human_response_diagnostics` 记录提示发出、选中与实际执行的时间；录制脚本已包含它。

延迟动作仍须通过实际首步的空间走廊和时间碰撞检查；失败时保留原安全冻结机制，并计为一次连续保护介入。**这不是停步反应或制动仿真**，不能把保护冻结后的到达当作无干预跟随成功。完整范围与验证记录见 [转向反应延迟仿真](docs/PLANNER3_HUMAN_RESPONSE_SIMULATION.md)。

当前 MPPI 尚未补偿响应延迟。已测转弯场景中，理想与零延迟模式均到达，0.3 s 延迟模式出现反复修正且 45 s 内未到达；这属于本实验要测量的跟随退化，不能把启用延迟当作避障性能改进。

### 行人输入与适用范围

- `use_pedestrians:=false` 为静态模式；启用后要求持续收到有效观测。
- 当前 planner 3 支持每帧 **零至五个行人**。新鲜空帧有效；超过五个行人、数组不匹配、非有限数值、无效时间戳或缺失 TF 均视为输入无效。
- 规划坐标系为 `world`。外部观测按原始时间戳变换；默认最大观测与接收时效均为 **0.5 s**，计算结束、执行前仍需检查。
- 行人约束使用 **LFPC 时间同步凸包碰撞检查**，默认使用当前帧动态空间走廊。未来凸包按观测速度匀速平移。后台 A* 的预测软代价用于路线排序，实时执行仍由 LFPC 检查。可用 `mpc_timed_corridor_enable:=true` 启用时空走廊规划。
- 与行人的预测碰撞默认使用随 LFPC 躯干朝向旋转的完整人杖刚性包络，保留离散姿态与中间转角检查；尚不覆盖采样间连续运动、手杖独立摆动、行人加速度或转向。有限 MPPI 采样没有找到可行序列，不等于证明不存在可行路径。

### LFPC 时间同步避障

对轨迹采样点 `(qᵢ, τᵢ)`，用同一观测帧的凸包 `P₀` 和速度 `v` 预测：

```text
Pᵢ = P₀ + v × [(执行时间原点 − 观测时间戳) + τᵢ]
拒绝条件：机器人包络(qᵢ) 与 Pᵢ 相交或接触
```

`τᵢ` 来自 LFPC 实际积分时刻并跨步累积，Z 坐标仍是高度。保留原有采样截断规则，因此不能用“第几步 × 0.35 s”替代真实采样时间。机器人包络默认覆盖人体圆盘和前方手杖圆盘，并随预测朝向旋转；行人凸包由带独立余量的身体矩形与方向性社会三角形组合。使用按朝向缓存的分离轴（SAT）判断相交，不在搜索内部重复求 FIRI 或社会力。

默认采样、加权结果与选中序列重演用走廊筛选几何可行性。执行前复查只检查当前姿态和选中序列的第一步，并补偿规划耗时。首步复查失败时，本轮发布 `TIMED_EXECUTION_COLLISION` 并停止推进 LFPC，下一轮重新规划。原有 0.5 s 观测／接收时效限制不变。

默认启用首步时间同步检查。轻量仿真可追加 `mpc_timed_rollout_reject:=true` 恢复全预测期硬拒绝，pedsim 启动器对应 `--timed-rollout-reject`。完整人杖尺寸通过 `human_cane_*` 启动参数调整，`mpc_timed_robot_radius` 仅在关闭完整人杖模型的对照模式中生效。RViz **MPC_TimedCollision** 中同色机器人轮廓与行人凸包对应同一未来时刻，颜色由青到紫，文字标注 `+τ s`；STOP 时红色 `Rejected` 表示一个被拒绝的碰撞样本。最多显示十组预测，完整采样通过 `/mpc/timed_best_path` 输出，各 `PoseStamped.header.stamp` 为时间原点加 `τᵢ`。

当前周期全局刷新的结果见 [全局刷新验证记录](docs/PLANNER3_GLOBAL_REFRESH_VALIDATION.md)；[局部修路验证记录](docs/PLANNER3_LOCAL_REPAIR_VALIDATION.md) 保留上一版本的历史结果。此前 MPPI 的测试、性能与运行证据见 [MPPI 验证记录](docs/LFPC_MPPI_VALIDATION.md)；[时间碰撞检查初版记录](docs/LFPC_TIMED_COLLISION_VALIDATION.md) 保留原 beam 版本的历史结果。

默认空间走廊表示生成时刻静态障碍与当前行人凸包之外的自由空间。即使预测行人稍后离开，也不会把他当前占用的区域纳入走廊；执行首步再检查同一时刻人杖与行人凸包的相交。轻量仿真现按模型时间逐段执行，保留原 LFPC 离散化决定的有效步时；延迟时单次最多推进 40 ms，不补跳整步。执行中受阻会冻结实际位置和步态阶段，后续有效观测复检通过才恢复。检查仍限于离散姿态，不代表连续扫掠安全或实机跟踪验证。

轻量执行期间，`MPC_HumanCane` 显示实际姿态，`MPC_TimedCollision` 和 `/mpc/timed_best_path` 显示本次复检的首步剩余预测及对应行人凸包，时间原点随检查更新。默认开启的 **MPC_TimedPlan**（`/mpc/timed_plan`）独立保留最近一次选中、且首步通过检查的完整 MPPI 预测，人杖与行人轮廓由青到紫对应未来时刻，文字为 `Plan +τ s`；不再被每 20 ms 的当前步显示覆盖。该图层是原规划时刻的预测快照，默认可能显示首步之后的凸包重叠。新计划会替换它，STOP、行人为空或无效、重置和到达会清除它，标记最多存活 0.6 s。`/mpc/best_traj` 保留最近一次 MPPI 的完整预测。`/mpc/execution_diagnostics` 记录实际阶段、推进量与停车状态。

默认开启的 **MPC_SelectedFootsteps**（`/mpc/selected_footsteps`）显示最终选中轨迹的预测落脚点：蓝色 `L` 为左脚、橙色 `R` 为右脚，数字是本次预测的步序。落点来自最终控制序列的 LFPC 重演，每个支撑相一个；MPPI 加权的是转向控制，不会丢失落点。足印中心对应模型的点支撑位置，矩形尺寸与朝向仅用于示意，不是足部碰撞模型。默认 LFPC 横向参数 `nominal_aw=0.1 m`，在当前步时配置下，稳定直行的两脚横向间距约 41.5 cm；没有额外的显示横移。图层随新计划替换，STOP、重置和到达清除，寿命为 0.6 s；它表示滚动预测，不是实际落脚历史，启用响应延迟时仍显示名义计划。普通 planner 3 和 pedsim 的默认 RViz 配置均已启用。

具体显示颜色、范围与尺寸调整见 [走廊使用说明](docs/PLANNER3_CORRIDOR_USAGE.md)。会影响停车和绕行的实现选择见 [Planner 3 行为说明](docs/PLANNER3_BEHAVIOR_NOTES.md)。

`timed_corridor_preview:=true` 将 RViz 的 **MPC_CorridorPreview** 切换到时空走廊预览。它从完整 A\* 路线的当前位置向前选取最多 3 段，每段最多 1 m。完整的 MPPI 预测时长划为最多 5 层，边界对齐实际步时。默认每层两步，约 0.56 s。五层走廊从早到晚用青蓝、薄荷绿、蓝紫、浅紫和粉色区分，时间标签与所在层同色。橙色是行人在这一层扫过的范围，红色是生成失败的参考段，黄色是本轮预算内来不及生成的参考段。文字显示每层的时间段和生成成功的段数。用 RViz 的 Orbit 视角可看开上下各层。轻量仿真可调 `timed_corridor_max_segments` 和 `timed_corridor_max_segment_length`，pedsim 启动器可用 `--timed-corridor-preview`。该预览单独用于观察。[SANDO 分段依据](https://github.com/mit-acl/sando/blob/1a738df919f9abe60cee3c1afbecd72579da8f6f/src/sando/sando.cpp#L778-L795)

启用 `mpc_timed_corridor_enable:=true` 后，MPPI 和首步执行用各时间层有效区域的空间并集检查质心与落脚点。整条轨迹若只出了对应层，按到该层的最近距离平方加代价，越晚的越界权重越低。可用 `mpc_timed_corridor_violation_weight` 调整软代价权重，默认 `6.0`。`mpc_timed_corridor_footprint_check:=true` 可额外开启加权结果和输出轨迹的全程人杖凸包硬检查，默认关闭。执行前仍基于最新观测检查当前姿态和首步的人杖与行人凸包。RViz 展示本轮实际使用的时间层，pedsim 启动器可用 `--timed-corridor` 启用时空模式。

### SANDO 热力图 A* 实验

```bash
roslaunch plan_manage sim_kin_replan.launch planner:=3 use_pedestrians:=true \
  pedestrian_scenario:=dwcg_crossing astar_sando_heatmap:=true
```

首次和周期 A* 都用热力图给参考路径打分。墙壁和行人当前身体框不可穿越，行人未来位置和墙边的热度提高经过代价。行人预测仍取 MPPI 的时长，A* 路线作为现有五层走廊的参考。默认从仿真使用的 PCD 读取二维静态占用格，关闭局部三维 ESDF 更新和静态距离场计算。此模式用于已知地图的轻量仿真。用 `planner3_disable_esdf:=false use_static_global_map:=true` 可在同一二维占用地图上保留 ESDF 更新做对照。[热力图实现说明](docs/PLANNER3_SANDO_MIGRATION_REVIEW.md#热力图-a-前端)

使用二维静态占用地图时，RViz 默认显示静态障碍、全局路径、选中局部轨迹、当前人杖轮廓和行人。**MPC_CorridorPreview** 显示五层彩色走廊和橙色行人扫掠区域，**MPC_TimedPlan** 显示沿选中轨迹预测的人杖凸包及同一时刻的行人凸包，**MPC_SelectedFootsteps** 显示这条轨迹的左右落脚点。

轻量 SANDO 仿真默认按局部地图的 X、Y 更新范围，从当前人杖位置读取 PCD 栅格。默认向两侧各取 5.5 米，即 11 × 11 米。A* 保持原终点，窗口外的格子暂按空闲处理。时空走廊和执行使用同一局部范围，参考线延伸到窗口外时，走廊取窗口内的连续前缀。**Astar_SandoHeatmap** 只发布 A* 本轮读取的窗口内的热度格，颜色由蓝到黄再到红表示经过代价逐渐增大。RViz 的静态地图图层显示场景全貌，可以对照观察新障碍何时影响路线。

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

在这条命令末尾追加 `timed_corridor_preview:=true` 可查看时空走廊。追加 `mpc_timed_corridor_enable:=true` 则将五层走廊用于局部轨迹检查，并自动显示参与规划的各层。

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

默认 `--world blank` 使用 pedsim 官方 `blank_world.xml` 的 30×30 m 场地，整体平移为 `[-15,15]²`，同一墙体生成行人场景和规划 PCD。规划器读取完整静态地图，仿真点云也使用同一份 PCD。`--world office` 保留办公室场景。普通 `sim_kin_replan.launch` 的默认地图仍为办公室。

两种地图均支持 `headon`、`overtake`、`crossing`；空场地另有 `crowd_2`、`crowd_5` 多人场景。脚本生成场景并启动 planner 3、pedsim 和桥接，使用独立 ROS master，默认端口 `11551`。空场地的默认配置见 [blank_scenarios.yaml](plan_manage/config/pedsim/blank_scenarios.yaml)，办公室配置见 [scenarios.yaml](plan_manage/config/pedsim/scenarios.yaml)。新场地建议在 RViz 将机器人放在 `(-5,0)`，朝向 `+X`，终点设置为 `(5,0)`（超越场景为 `(6,0)`）；启动器只打印建议，不自动设置起终点。无人测试可加 `--no-rviz`。

启动器在自有 master 上先启用 `/use_sim_time`，再启动单调时钟驱动的 `/clock`；机器人、行人、桥接和 RViz 共用该仿真时间，按实际单调时间以 1 倍速推进，避免 WSL/系统校时造成观测突然过期。真实机器人输入中断仍按原 0.5 s 规则锁定；时钟进程退出会结束本轮。沿用上面的命令重启即可使用。直接手动 launch 的部署需自行提供一致的时钟，不能在运行中切换时间模式；Gazebo 使用其自身时钟。

默认 `--pedestrian-mode interactive` 中，行人只对当前朝向左右各 110°、总共 220° 视野内的人杖产生避让响应；视野外关闭对人杖的社会力。运动时朝向随实际速度更新，静止后保留最后朝向，编辑复位时使用设置的起始朝向；旧 XML 场景在未指定朝向时以初始目标方向初始化。这采用论文的 220° 角度，并按本项目实验要求增加“视野外为零”的规则，论文只明确了视野内增强。视野不包含墙体遮挡判断，墙体与行人之间的交互保持原样。检验规划器自身避障能力时，使用独立模式：

```bash
bash "$(rospack find plan_manage)/scripts/start_pedsim_navigation.sh" \
  start --world blank --scenario crowd_5 --pedestrian-mode independent
```

独立模式只关闭仿真端行人对机器人的社会力，保留目标驱动、墙体和行人间社会力；行人可能减速或绕开其他行人，但不会主动让开人杖。模式在整轮启动时选择，编辑、复位和加载场景不改变它；终端打印当前模式。规划端社会力凸包与 CV 预测碰撞检查不变，橙色机器人力箭头仍表示规划端估计，不代表仿真端行人还在避让。手动 launch 对应 `pedestrians_avoid_robot:=false`；切回交互模式使用 `--pedestrian-mode interactive`。

空场地使用专用“社会力行人”面板，可编辑零至五人。点“新增”，再用“行人起点”（P）在地图点击并拖拽设置起点/朝向，“行人终点”（K）设置目标，“选择行人”（U）或下拉框切换行人。交互模式下选中行人后显示青色 220° 视野扇区和当前朝向箭头；扇区 1 m 半径仅示意角度，不表示作用距离，独立模式不画该扇区。面板设置期望速度和终点停止、返回起点后停止或持续往返；参考单程时间用于按朝向计算终点，实际到达时间由社会力运动决定。

修改起终点、应用、增删或加载会把全部行人复位等待，机器人保持当前状态。“暂停行人”冻结行人并持续发布真实静止观测。“保存场景／加载场景”操作已应用的多人 YAML 配置；默认按预设场景分别记忆，下次启动恢复配置并复位等待。加 `--fresh-scene` 可忽略且不写自动记忆，回到 YAML 预设；`--editor-state-file PATH` 可指定独立记忆文件。办公室入口暂不支持交互编辑。详见 [社会力场景编辑说明](docs/development/operator-visualization/social-scene-editor.md) 与 [实施记录](docs/PEDSIM_IMPLEMENTATION_PROGRESS.md)。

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

现有实机入口仍以 planner 1、2 的 L1 路径跟踪为基础，例如：

```bash
roslaunch plan_manage kin_replan.launch planner:=2
```

该入口会启动 RealSense、Livox 驱动和 Faster-LIO，需另外部署 `realsense2_camera`、`livox_ros_driver2`、`faster_lio`。实际传感器、串口及 TF 配置需与设备一致；启用行人时还需要单独运行有效检测源。

**planner 3 的实机控制链尚未接通。** 当前 `L1_controller_v2` 只为 planner 1、2 订阅路径，未订阅 planner 3 的局部控制路径或 STOP 建议；非 Gazebo 的 planner 3 仍包含仿真式状态推进。`/mpc/path` 是累积轨迹，`/mpc/best_traj` 是可视化 Marker，均不是已经接入 L1 的滚动控制路径。

待完成内容包括真实里程计重锚定、局部控制路径发布、L1 订阅、STOP 接入和串口输出处理。现有 [实机接入计划](docs/PLANNER3_MPC_REAL_HARDWARE_PLAN.md) 与 [L1 自适应前瞻方案](docs/MPC_L1_ADAPTIVE_LOOKAHEAD_PLAN.md) 可作为设计背景，其中旧 MPPI 参数和部分状态描述需按当前代码核对。

## Planner 3 参数

公共配置在 [algorithm.launch](plan_manage/launch/include/algorithm.launch)。下表为当前 launch 加载值，参数位于 `/kin_replan_node/` 私有命名空间；直接使用 C++ 缺省值时可能不同。

| 参数 | 当前值 | 含义 |
| --- | --- | --- |
| `mpc/horizon_steps` | `10` | 预测步数 |
| `mpc/num_samples` | `256` | 每轮序列数，可由启动参数 `mpc_num_samples` 覆盖 |
| `mpc/mpc_iters` | `2` | 加权优化迭代轮数 |
| `mpc/temperature` | `0.4` | 指数权重温度；越小越偏向低代价样本 |
| `mpc/sigma_api` | `0.35 rad` | 连续转角高斯扰动标准差，兼顾冷启动转弯探索 |
| `mpc/random_seed` | `0` | 初始化随机种子；运行中不逐周期重新播种 |
| `mpc/timed_collision_enable` | `true` | 启用 MPC 行人匀速预测几何 |
| `mpc/timed_rollout_reject` | `false` | 开启时以全预测期 SAT 筛选轨迹；默认仅在首步执行前复检 |
| `mpc/timed_corridor_enable` | `false` | 用各层空间并集约束全程，按各步对应层计算越界软代价 |
| `mpc/timed_corridor_violation_weight` | `6.0` | 各步预测的时间层越界代价权重 |
| `mpc/timed_corridor_footprint_check` | `false` | 加权后对完整人杖凸包检查全程时间层 |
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

`/mpc/debug_metrics` 保留原有 0–25 索引，5 为动态拒绝数，19 为仅空间模式标志；新增 26=时间检查启用且有行人，27=时间检查点数，28=已执行时间原点复查，29=复查安全。距离和 CPA 指标仍为 `-1`，SAT 相交结果不冒充欧氏距离。

MPPI 模式下，索引 1 为全部采样中的可行比例，7 为实际采样总数，16/17 为可行采样数，20/21 为加权检查／全轮加权失败后回退标志；拒绝计数包含加权检查与重演，不是独立轨迹数。索引 2 是本轮所有已验证候选的最低代价，22 是实际执行序列代价，两者可能不同。`optimization_evidence` 的 0–13 为固定头，随后依次为各轮最低已验证代价、各轮加权结果代价；`-1` 表示不可用。最低代价曲线非增只表示保留了最佳候选，不是最优性证明；执行前时效与碰撞复查仍以 STOP 和索引 28/29 为准。

里程计和点云输入由 launch remap 决定：轻量仿真使用仿真生成器；FAST-LIO 使用 `/Odometry`、`/cloud_registered`；重定位入口使用 `/localization_odom`、`/corrected_current_pcd`。

STOP 时先检查 `/mpc/stop_reason`，再查看 `/mpc/convex_corridor_debug`。常见原因有 `DYNAMIC_DATA_INVALID`、`DYNAMIC_REFERENCE_BLOCKED`、`INVALID_STATIC_CORRIDOR` 和 `NO_FEASIBLE_TRAJECTORY`。`Float64MultiArray` 的字段含义应按消息的 `layout.dim[].label` 和发布代码读取；采样可行比例不是碰撞概率。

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

项目已撤下 Trellis 工作流，直接使用 Codex 进行开发与验证。旧任务、研究记录和集成文件保留在 [历史归档](docs/archive/trellis/README.md)。

`docs/archive/`、`docs/superpowers/` 和 [混合场景调试记录](docs/MIXED_CORRIDOR_DEBUG_NOTES.md) 保留历史方案与实验记录；其中的 DRF-MPPI、时空走廊、旧参数和验证结果不能直接作为当前 planner 3 的运行说明。

<details>
<summary>早期系统图与实验展示</summary>

以下图片和动画记录较早版本，用于展示硬件、定位与实验场景；算法名称和交互行为以本文当前实现说明为准。

![早期系统结构](figure/current_system_overview.png)
![早期 RViz 运行界面](figure/runtime_rviz.png)
![早期 DRF-MPPI 横穿让行实验](figure/stage2_crossing.gif)
![早期多行人实验](figure/mixed_scenario.gif)
![FAST-LIO 重定位示例](figure/fast_lio_relocalization.png)
![Gazebo 走廊行人场景](figure/gazebo_world_pedestrians.png)
![Gazebo 重定位运行界面](figure/gazebo_relocalization_runtime.png)
![Gazebo 重定位界面细节](figure/gazebo_relocalization_runtime_detail.png)

</details>
