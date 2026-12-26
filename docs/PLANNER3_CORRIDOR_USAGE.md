# Planner 3 走廊与人杖形状使用说明

选择 Planner 3 后，轻量仿真和 pedsim 默认启用 SANDO 热力图 A* 和四层时空走廊。启动、设置起终点和选择行人场景见 [README](../README.md#sando-热力图-a-仿真)。

## RViz 显示

| 显示项 | 含义 |
| --- | --- |
| `MPC_ActiveCorridor` | 蓝色区域显示有效时间层在空间中的并集，并可显示当前行人包络和力箭头 |
| `MPC_CorridorPreview` | 彩色线框分别显示四个时间层，橙色凸包是行人在相应时段内扫过的区域 |
| `MPC_HumanCane` | 黄色轮廓显示实际人杖姿态 |
| `MPC_TimedCollision` | 显示当前步剩余部分的时间同步检查。红色标记表示碰撞样本被拒绝 |
| `MPC_TimedPlan` | 显示最终选中局部轨迹上几个预测时刻的人杖与行人凸包 |
| `Astar_SandoHeatmap` | 显示当前移动窗口里的热度格 |

默认时空模式下，彩色层来自本轮实际用于规划的结果。使用空间走廊对照时，`MPC_CorridorPreview` 用于显示独立的预览。以上开关控制 RViz 绘图。

时空走廊各层沿同一条参考路径独立推进。每个凸区域从一个参考点开始膨胀，默认以质心为起点。设为 `mpc_point_corridor_enable:=false` 时，第 1 层首个区域还需包含当前人杖包络。下一次膨胀从连续覆盖的末端开始，遇阻时保留已覆盖部分。参考段数只限制路径长度，实际生成的凸区域数可因层而异。`convex_corridor/adaptive_sampling` 控制空间走廊的采样方式，时空走廊始终使用自适应推进。

## 调整走廊范围

| 启动参数 | 默认值 | 含义 |
| --- | --- | --- |
| `timed_corridor_max_segments` | 3 | 从实际位置向前最多取多少段参考路径 |
| `timed_corridor_max_segment_length` | 1 m | 每个参考段的长度上限 |
| `convex_corridor_local_radius` | 3 m | 单块凸区域相对种子的扩张范围 |
| `mpc_timed_corridor_violation_weight` | 6.0 | 杖端（含转向扫掠）越出对应时间层时的线性评分权重 |

默认走廊用 A* 的 11 × 11 m 局部窗口。四层对应 MPPI 的预测时间，每层分别排除行人的预测扫掠区域。轨迹的质心和落脚点须落在所有有效区域的空间并集内。

空间走廊对照用 `mpc_timed_corridor_enable:=false`。其活动范围由 `convex_corridor_planning_length` 控制，默认 8 m。独立预览由 `convex_corridor_preview_length` 控制，默认 20 m。自适应空间走廊可以保留已验证的连续前缀。

## 调整人杖尺寸

| 启动参数 | 默认值 | 含义 |
| --- | --- | --- |
| `human_cane_body_radius` | 0.25 m | 人体包络半径 |
| `human_cane_cane_length` | 0.65 m | 从人体中心到前方小圆中心的水平距离 |
| `human_cane_front_radius` | 0.12 m | 手杖前端包络半径 |
| `human_cane_margin` | 0.03 m | 两个圆额外增加的安全余量 |
| `human_cane_enabled` | true | 完整人杖模型；false 供旧中心点/圆包络对照实验 |

例如将前伸距离改为 0.8 m，添加 `human_cane_cane_length:=0.8`。这些默认值来自项目已有仿真配置，实际人和设备需要标定。距离为平面投影，不等于手杖杆件的三维总长度。

人杖按刚性整体建模，方向采用 LFPC 预测的躯干朝向。两个圆由外接多边形覆盖后取凸包。质心走廊保留原有地图膨胀及杖端越界软代价。质心在走廊内不能保证完整人杖包络无接触。

## 调整行人形状

`pedestrian_social_radius` 默认 0.4 m，控制论文方向性关键点；`pedestrian_body_margin` 默认 0.03 m，控制身体矩形的独立余量。最终避障凸包同时包含身体和社会三角形，反向力也不会漏掉身体。

零合力且正在走动时，第三点沿速度朝向。静止时目前没有独立朝向输入，使用有余量的身体矩形；不把噪声速度当成可靠朝向。规划端使用地图、机器人与其他行人的简化斥力；仿真端由 pedsim 完整运动社会力驱动，两者独立。

人工地图裁剪边缘不再产生斥力。地图分量仍基于选定地图的不可通行栅格，包含该模型的膨胀和未知区规则；它不是 pedsim 的墙力真值，裁剪范围外未提供的障碍也不会参与估计。合力限幅对各分量采用相同缩放，使地图、机器人、其他行人三个分量相加等于绘制的合力。力箭头长度为向量乘 0.3 s²，速度箭头乘 0.8 s，仅用于显示，不表示预测时间。

## 刷新与停步

`global_replan_period` 默认 0.2 s，可设置为 0.1–5 s。搜索在后台运行，新路线在步态边界经过走廊、MPPI 和执行检查后才提交到 `/astar/path`。检查失败时可用当期观测复查旧路线一次。

`/mpc/stop_reason` 显示主动停步建议的原因。无可执行步时查看 `Step unavailable` 日志，`/mpc/convex_corridor_debug` 给出失败位置、覆盖长度和路线候选状态。`/mpc/execution_diagnostics` 记录实际步态阶段、推进量、停车状态和复检耗时。停步和恢复逻辑见 [行为说明](PLANNER3_BEHAVIOR_NOTES.md)，调度和提交条件见 [周期全局参考](development/planning-runtime/periodic-global-reference.md)。
