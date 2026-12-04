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
