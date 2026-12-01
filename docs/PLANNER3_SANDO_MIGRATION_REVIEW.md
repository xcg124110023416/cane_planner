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
