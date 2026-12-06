# pedsim 仿真状态

更新于 2026-12-05。社会力单人和多人仿真、场景编辑、两种行人交互模式均已接通。pedsim 和轻量仿真共用 Planner 3 的默认规划配置，包括统一局部观测窗口、SANDO 热力图 A* 和时空走廊。五人空场与轻量仿真的对照中，核对了 216 项规划器参数，差异为地图路径。五人独立模式连续配置两个目标均到达。

## 启动与操作

```bash
bash "$(rospack find plan_manage)/scripts/start_pedsim_navigation.sh" \
  start --world blank --scenario crowd_5 --pedestrian-mode independent
```

- `blank` 从同一份墙体几何生成 pedsim 场地和规划点云，提供单人横穿、迎面、超越及两人、五人场景。RViz 可在线编辑、暂停、保存和加载零至五个行人。加 `--fresh-scene` 可从预设开始。办公室场景仍通过 YAML 配置。[场地与启动选项](../plan_manage/config/pedsim/USAGE.txt) · [场景编辑说明](development/operator-visualization/social-scene-editor.md)
- `independent` 的行人忽略人杖，仍受墙体、邻居和自身目标影响。默认 `interactive` 仅在人杖位于行人朝向左右各 110° 内时计算相互作用。两种模式均向规划器提供行人观测，规划器使用观测速度做匀速预测。[行人观测与规划接口](development/planning-runtime/current-frame-pedestrian-corridor.md)
- 启动器使用单调仿真时钟。重新设置起点后的第二轮启动故障已修复。仍需持续收到有效成对观测，真实观测中断会触发输入保护。[运行与复位说明](../plan_manage/config/pedsim/USAGE.txt)

pedsim 与轻量仿真默认用同一局部地图逻辑。场景点云按人杖位置裁剪，膨胀体素和 RViz 的 `local_inflated_obstacles` 同源，二维投影供 A*、走廊与执行复检读取。2026-12-06 在五人独立模式下重新设置起点，连续两个目标均到达，并成功导出记录。

## 验证与下一步

加载 ROS、主工作区和 pedsim overlay 后，可运行五人导航冒烟测试。测试使用独立 ROS master。

```bash
python3 plan_manage/test/pedsim_navigation_smoke.py crowd_5 --pedestrian-mode independent
```

空场 `crowd_5` 独立模式用种子 `20261205` 测试了 16 组穿过人群活动区的随机起终点。16 轮均到达，其中 13 轮无几何重叠，3 轮出现人杖包络与行人身体框重叠，按身体参考几何细分有 2 轮涉及人体。重叠根据实际仿真位姿和行人身体框统计。第 16 轮从 `(-2.672, 3.338)` 到 `(3.198, -3.783)`，停在两股相向行人的路径附近后发生两次重叠。复跑原起终点及附近起终点仍出现重叠。

后续优先用第 16 轮区分提前选路与停步位置对重叠的影响。正式对照应固定场景和种子，分别统计到达、停步、间距与实际重叠。旧版裕度和绕行分组消融数据见[阶段 3 结果](PLANNER3_MPPI_STAGE3_RESULTS.md)。

完整实施与历史测试记录可用 `git show 16a9644:docs/PEDSIM_IMPLEMENTATION_PROGRESS.md` 查看。
