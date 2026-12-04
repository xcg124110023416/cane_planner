# Planner 3 时空走廊可行性

可以用现有的二维 FIRI 实现 SANDO 的时间分层方式。每个未来时段使用同一份静态地图，排除该时段的行人占用，再围绕参考路段生成一组凸多边形。第一版以独立的时空走廊预览接入 Planner 3。

## SANDO 如何生成时空走廊

- 论文把走廊表示为 `走廊[时间层][空间路段]`。同一空间路段可以在不同时间层有不同的凸区域。源码先为每层准备障碍集合，再逐个分解各参考路段。动态模式的主程序也调用这个函数。[论文第 IV 节](https://arxiv.org/html/2604.07599v1#S4) · [分层生成源码](https://github.com/mit-acl/sando/blob/1a738df919f9abe60cee3c1afbecd72579da8f6f/src/hgp/hgp_manager.cpp#L464-L557) · [主程序调用](https://github.com/mit-acl/sando/blob/1a738df919f9abe60cee3c1afbecd72579da8f6f/src/sando/sando.cpp#L1249-L1301)
- SANDO 以障碍物观测位置为中心，按 `最大速度 × 时间层结束时刻 + 位置误差` 向各轴膨胀包围盒，并考虑未知区域边界。未来层的障碍包围盒随时间增大。这一模型适用于有速度上界、运动方向不确定的情况。[论文第 IV-B、IV-C 节](https://arxiv.org/html/2604.07599v1#S4) · [膨胀半径](https://github.com/mit-acl/sando/blob/1a738df919f9abe60cee3c1afbecd72579da8f6f/src/hgp/hgp_manager.cpp#L620-L654) · [动态障碍体素](https://github.com/mit-acl/sando/blob/1a738df919f9abe60cee3c1afbecd72579da8f6f/src/hgp/hgp_manager.cpp#L958-L1011)
- 上游包依赖 ROS 2 和三维分解库。其 CMake 要求 Gurobi，分层几何函数本身调用的是 `EllipsoidDecomp3D`。复用时间层的组织方式和本地二维 FIRI 可以避开这些新增依赖。上游是 BSD 3-Clause，若直接移植源码，需要保留相应的版权声明和许可条款。[上游 CMake](https://github.com/mit-acl/sando/blob/1a738df919f9abe60cee3c1afbecd72579da8f6f/CMakeLists.txt#L21-L51) · [走廊几何](https://github.com/mit-acl/sando/blob/1a738df919f9abe60cee3c1afbecd72579da8f6f/src/hgp/hgp_manager.cpp#L481-L553) · [许可证](https://github.com/mit-acl/sando/blob/1a738df919f9abe60cee3c1afbecd72579da8f6f/LICENSE)

## 在 Planner 3 中的实现方式

1. 复用 `ConvexCorridor` 现有输入，使用局部参考折线、静态占用格和行人多边形。目前 Planner 3 按观测时间戳将凸包平移到走廊生成时刻，再生成一层空间走廊。时空版本基于同一地图和观测快照生成多层，各层明确记录起止时间和对应的空间路段。[当前行人凸包](../plan_manage/src/planner_manager.cpp) · [当前走廊调用](../plan_manage/src/planner_manager.cpp) · [FIRI 接口](../path_searching/include/path_searching/convex_corridor.h)
2. 第一版采用现有行人凸包和匀速预测。计算同一层起点和终点的凸包，将两者一起取凸包。在凸包形状、朝向固定且匀速平移的假设下，这恰好覆盖整段时间内扫过的区域。观测年龄计入平移时间，预测误差可通过额外膨胀处理。在横穿场景中，行人离开的位置可以在更晚一层恢复为自由空间。[预览观测](../plan_manage/src/planner_manager.cpp) · [SANDO 的占用模型](https://arxiv.org/html/2604.07599v1#S4.SS2)
3. 若行人扫掠区压住某层的参考路段，该层该路段可能没有可生成的凸区域，应标记缺失并保留其他可认证的区域。当前 FIRI 完整构建会报告 `DYNAMIC_REFERENCE_BLOCKED`，前缀构建只能保留从起点连续认证的部分。时空预览按空间路段单独处理，保留阻挡点后的有效区域。SANDO 上游遇到任意一层的一段分解失败就停止本次构建。[本地阻挡判定](../path_searching/src/convex_corridor.cpp) · [本地前缀保留](../path_searching/src/convex_corridor.cpp) · [上游错误处理](https://github.com/mit-acl/sando/blob/1a738df919f9abe60cee3c1afbecd72579da8f6f/src/hgp/hgp_manager.cpp#L515-L549)

Planner 4 的 `TimedWalkingCorridor` 可参考其时间字段。它沿已有中心线给每个空间段指定时间，查询返回首个匹配段。这里的分层结果需要在同一时间窗内保存所有有效空间段。[Planner 4 初始化](../plan_manage/src/planner_manager.cpp) · [时间字段与查询](../path_searching/include/path_searching/timed_walking_corridor.h)

## 已实现的预览

实验入口使用已发布的完整 A* 路线，从当前位置开始在占用格和当前行人凸包允许时合并连续顶点，保留前 3 段，每段最长 1 m。完整的 MPPI 预测步数分成最多 5 层，层边界对齐 LFPC 实际步时。每个 `[时间层][参考段]` 独立生成二维 FIRI 凸区域，失败处在 RViz 标记，其他段仍可显示。背景线程使用同一地图与观测快照，整个预览沿用 100 ms 的生成预算。上游用速度上界膨胀包围盒，本实验用已有观测速度生成各时间段的扫掠凸包。[SANDO 默认参数](https://github.com/mit-acl/sando/blob/1a738df919f9abe60cee3c1afbecd72579da8f6f/config/sando.yaml#L45) · [取前 N 段](https://github.com/mit-acl/sando/blob/1a738df919f9abe60cee3c1afbecd72579da8f6f/src/sando/sando.cpp#L788-L795) · [Planner 3 生成器](../path_searching/src/convex_corridor.cpp)

首轮 10 层验证中，轻量确定性横穿与 pedsim 独立模式横穿均到达。轻量仿真收到 29 帧完整预览，其中 13 帧包含不可用参考段。两个场景的抽样日志中，生成耗时为 0.6–3.7 ms。Pedsim 一轮只验证了接入和几何预览，绕行由原有导航流程执行。[pedsim 验证记录](PEDSIM_IMPLEMENTATION_PROGRESS.md)

## SANDO 怎样使用时间层

- **每层代表一整段时间的安全要求。** 以 `1 m/s` 为例，`0–0.5 s` 和 `0.5–1.0 s` 的行人占用在同一个当前包围盒上分别外扩 `0.5 m` 和 `1.0 m`，再计入位置误差。走廊分解另计无人机半径。第一段只要整个执行期间都避开首层占用并满足静态安全，就可以提前通过稍后才会被第二层占用覆盖的位置。按速度上界累计外扩时，后层认证的安全区域也避开更小的早期占用集合。这个结论依赖静态环境与障碍起点快照相同、外扩集合随时间包含前一层。[论文 IV-B 节](https://arxiv.org/html/2604.07599v2#S4.SS2) · [每层障碍生成](https://github.com/mit-acl/sando/blob/1a738df919f9abe60cee3c1afbecd72579da8f6f/src/hgp/hgp_manager.cpp#L481-L510) · [膨胀公式](https://github.com/mit-acl/sando/blob/1a738df919f9abe60cee3c1afbecd72579da8f6f/src/hgp/hgp_manager.cpp#L620-L631)
- **SANDO 的局部求解把时间层用于硬约束。** 第 `n` 段可在第 `n` 层的多个空间区域里选任意一个 `p`，再把该段四个 Bézier 控制点都约束在选中的凸区域中。依靠凸包性质，整段曲线随之留在其中。论文图 4 的选择是 `C[0][0]、C[1][1]、C[2][1]、C[3][2]`，空间区域编号可重复。按固定时间分配求解时，代价目标为最小化加加速度平方和。[论文图 4](https://arxiv.org/html/2604.07599v2#S5.F4) · [对应层选择与包含约束](https://github.com/mit-acl/sando/blob/1a738df919f9abe60cee3c1afbecd72579da8f6f/src/sando/gurobi_solver.cpp#L4034-L4087) · [优化目标](https://github.com/mit-acl/sando/blob/1a738df919f9abe60cee3c1afbecd72579da8f6f/src/sando/gurobi_solver.cpp#L3685-L3697)
- **走廊给出一组经认证的通行区域。** 参考路径旁还可能有其他自由空间。若只要求某时段的人杖包络避开对应的行人占用，并另外检查静态障碍，可以允许走出该层生成的凸区域。当前 Planner 3 按观测速度沿方向平移行人凸包并生成分段扫掠，各层的行人占用可能移走或重新出现。跨层使用空间时，动态风险仍按轨迹实际执行时间计算。[本地分时扫掠](../path_searching/src/convex_corridor.cpp#L734-L776) · [本地空间并集和时间层代价](../path_searching/src/mpc_controller.cpp#L357-L382)

## 热力图 A* 前端

`astar_sando_heatmap:=true` 在轻量仿真切换 Planner 3 的首次与周期 A*，并默认启用时空走廊。用二维占用格约束墙壁和未知区域，当期观测的行人身体框也禁止穿越。每个框生成当前位置的可达热度，以及沿匀速预测分布的热度。后者取各采样时刻中的最大值，越晚权重越低。用 MPPI 时长作为热力预测范围，采样间隔约 0.5 s，最少 5 点、最多 10 点。对静态占用格边缘也加 0.5 m 的衰减热度。A* 每步按 `边长 + 10 × 搜索分辨率 × 落点热度` 计算代价。热度帮助参考路径提前绕行，走廊是否可生成及首步能否执行仍由各自的几何与时序检查决定。[SANDO 热力计算](https://github.com/mit-acl/sando/blob/1a738df919f9abe60cee3c1afbecd72579da8f6f/include/hgp/map_util.hpp#L391-L686) · [A* 边代价](https://github.com/mit-acl/sando/blob/1a738df919f9abe60cee3c1afbecd72579da8f6f/src/hgp/graph_search.cpp#L619-L634)

实验使用仿真场景的 PCD 投影得到的二维占用格。默认关闭本地三维 ESDF 定时计算、全局静态三维 ESDF 和投影二维距离场。保留地图占用处理，走廊及行人建模继续查询二维占用格。地图无法加载时，节点拒绝启动。距离场可通过 `planner3_disable_esdf:=false use_static_global_map:=true` 恢复，便于固定地图来源对照。[仿真命令](../README.md#sando-热力图-a-实验)

轻量仿真使用同一份 `office2_modify.pcd`、同一份已保存的 `dwcg_crossing`、相同 MPPI 种子 0，从 `(-2.34, 5.31)` 导航到 `(4.92, 3.05)`。原 A* 与热力图各跑两轮，均到达。原 A* 两轮各有一次连续的首步碰撞保护停步，约 1.4–1.5 s，走廊日志中最多 3 个区域被行人挡住。热力图两轮均持续行走，日志中 0 个区域被挡住，采样的模拟人杖包络也未与行人身体框重叠。开启 ESDF 的热力图对照同样到达且无停步。已接收的周期 A* 搜索耗时中位数约从 6.5 ms 降到 3.1 ms，两种设置均未出现走廊预算耗尽。以上只覆盖这一组固定场景。运行日志和轨迹在 `/tmp/cane-sando-pair.I12fcW4h`，缺失地图的启动拒绝记录在 `/tmp/cane-sando-no-map.log`。

使用 README 默认参数复跑也顺利到达，日志确认关闭 ESDF 且使用五层走廊。A* 回归 32 项、规划管理器回归 75 项均通过。

### 过渡版的逐轨迹静态墙距对照

轻量仿真以相同的热力 A*、地图、已保存行人场景和 MPPI 种子对照点目标与横向区间。原固定横穿路线两组均到达，无停步，实际人杖包络到膨胀墙格的最近距离为 0.399 m 和 0.420 m。用用户最近一次路线复跑，从 `(-2.672, 2.647)` 到 `(8.012, 8.826)`，两组均到达且无停步，最小墙距为 0.016 m 和 0.127 m，低于 0.15 m 的实际执行采样占比为 16.2% 和 1.4%。同一对照中，人杖和行人身体框的最小 SAT 间距由约 0.54 m 降到 0.31 m，两组均未检测到重叠。MPPI 耗时中位数从约 2.0 ms 升到 5.6 ms。

该线路的首轮点目标在墙边因走廊认证失败而停住，区间轮收到了一次短暂的行人数据无效停步，恢复后到达。45 项控制器回归通过。记录在 `/tmp/cane-goal-section.ovZcVHIb`。

### 固定侧向余量方案对照

固定余量方案用时间层横切面的两侧余量评分，默认各留 0.20 m，并移除了过渡版在每条候选上扫描静态墙边界的计算。同地图、相同行人场景和种子下，固定横穿到达且无停步，最小墙距 0.410 m。贴墙路线复跑两轮都到达，最小墙距分别为 0.070 m 和 0.032 m，行人身体框均未与采样到的人杖包络重叠。其中一轮有一次短暂的行人数据无效停步，随后恢复。MPPI 成功规划耗时中位数约 2.1 ms，过渡版同路线约 5.6 ms。0.20 m 是横切目标的软余量，实际量测取整条已执行路线。45 项回归通过，包含偏离走廊中心但有足够余量时的零代价验证。仿真记录在 `/tmp/cane-goal-side-margin.LM2TjXAC`。

### 横切面左右距离差对照

用 `(|L-R|/(L+R))⁴` 替换固定余量规则，默认权重为 1.0。固定横穿仿真无停步并到达。贴墙线路中，关闭该项与开启该项的第一对起跑时行人位置相差约 0.01 m，两组都走完约 12.99 m，最小墙距分别为 0.065 m 和 0.060 m。复位行人后再次对照，起跑位置相差约 0.09 m，最小墙距分别为 0.052 m 和 0.061 m。两对均到达且无停步，采样的已执行人杖包络未与行人身体框重叠。开启轮各有一帧远期预测显示重叠。另一次复跑的初始行人位置相差约 1.5 m，单独留档。贴墙线路 MPPI 中位耗时约 2.1–2.2 ms。45 项回归通过。运行证据在 `/tmp/cane-goal-balance.UnlIaYMy`。

### 横切面前视距离标定

轻量 SANDO 启动中，启用五层走廊与横切面目标时，`mpc_lookahead_dist` 默认 1.2 m，偏靠权重保持 1.0。该参数同时控制横切面和回退到点目标时的前视距离。

以相同地图、行人配置和种子复跑，3 m / 权重 1 的两条贴墙线路最小墙距分别为 5.5 cm 和 2.3 cm。改为 1.2 m / 权重 1 后，最近测试的线路三轮测到 16.1–17.6 cm，另一条测到 10.0 cm。1.8 m / 权重 2 在两条线上分别测到 17.8 cm 和 2.2 cm。最近测试的线路以正式默认启动项复跑无停步，固定横穿同样到达，无人杖与行人包络重叠，横穿最小墙距为 43.6 cm。探索复跑中曾遇到短暂行人数据无效，之后恢复。运行记录在 `/tmp/cane-lookahead-trial.6L4RSbNG`。

### 到达候选的横切面代价

预测到达终点的候选仍按到达范围结束推演，目标距离为零。到达前已经穿过横切面时，保留该穿越点的左右偏靠代价。46 项控制器回归通过，新用例覆盖经过横切面后抵达与先抵达两种情况。

复跑截图路线 `(-2.849, 3.047)` 至 `(7.395, 8.737)`，同一墙角改前两轮的最小墙距为 8.8 cm 和 9.8 cm，改后两轮为 7.6 cm 和 15.3 cm，改后均到达且无停步。改后两次最贴墙时，评分横切面仍在当轮质心前方约 1.1 m。记录在 `/tmp/cane-wall-corner-review.MnKQxcmK` 与 `/tmp/cane-terminal-section-trial.QamhnMDk`。
