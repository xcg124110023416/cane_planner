# 历史实验索引

[README](../../README.md) 和[规划运行说明](../development/planning-runtime/index.md)描述当前版本。

- [早期轻量仿真对照](MPC_STAGE1_EXPERIMENT_TABLES.md)保留 Stage 1 数据。[裕度与绕行分组的配对结果](../PLANNER3_MPPI_STAGE3_RESULTS.md)保留后续闭环与定点重放结果。
- 早期 LFPC MPPI 的转弯、混合场景和未来横穿均到达，单次 MPPI 调用中位数约 2.07–2.28 ms。对应的是旧版质心／圆形包络。原记录见 `git show 16a9644:docs/LFPC_MPPI_VALIDATION.md`，更早的 beam 对照见同一提交的 `docs/LFPC_TIMED_COLLISION_VALIDATION.md`。
- 周期全局刷新把同一办公环境中的 A* 平均发布间隔从 0.535 s 降到 0.192 s。随后接入后台搜索与按时间执行后，两条办公室路线均到达，运动更新间隔平均 20 ms，最大 43.4–55.7 ms。起终点、测试条件和完整表格见 `git show 16a9644:docs/PLANNER3_ASYNC_EXECUTION_VALIDATION.md` 及同一提交的 `docs/PLANNER3_GLOBAL_REFRESH_VALIDATION.md`。
- 局部修路、早期混合场景调试和 Stage 2 横穿命令可从提交 `16a9644` 的 `docs/` 和 `docs/archive/` 查到。原始轨迹与日志可查提交 `d1a2554` 的 `docs/archive/trellis/tasks/10-28-planner3-local-route-repair/research/`。
