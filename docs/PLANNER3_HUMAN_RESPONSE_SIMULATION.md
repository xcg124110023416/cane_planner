# Planner 3 转向反应延迟仿真记录

2026-11-02 的历史实验。人体转向反应延迟是本项目记录的已知局限，延迟建模与补偿在当前项目范围之外。

可选仿真扰动默认关闭，作用于轻量 LFPC 的实际首步执行。模拟使用者先按已响应的方向行走，到期的转向提示在步态边界生效。现有走廊与行人碰撞保护会重新校验实际动作。这个实验测量名义规划对转向延迟的敏感性，实际生效时间还包含步态边界等待和调度耗时。

## 实施与验证记录

- [x] 纯响应模型：延迟绝对朝向提示、保持已响应方向、不添加随机扰动。
- [x] 接入实际 LFPC 首步、实际动作走廊与原有执行检查，保留理想执行路径。
- [x] 确定性行人和 pedsim 入口参数、实际/期望方向 RViz、录制诊断。
- [x] 验证零延迟、延迟生效、重复提示、重置、输入保护与实际动作检查。
- [x] catkin 构建、相关回归及自有私有 master 闭环测试，记录结果和测试方式。

## 实际执行与显示

`SteeringResponse` 在每个可规划的步态边界接收一条绝对朝向提示，保存发出时间
和 `due=issued+delay`。从已到期提示中选最新的一条，未到期时保持此前响应的
绝对方向。只有成功推进真实 LFPC 后，才记录这条提示已经被实际采用。
没有每周期累加旧相对转角，也没有用 `sleep` 暂停 ROS。

仅修改实际首步的 `api`，`al/aw` 保持原值。MPPI 仍预测理想响应的名义轨迹，
没有把延迟模型纳入优化器；下一步则从实际完整 LFPC 状态规划。这一差异用于
评估现有算法对响应延迟的敏感性，不等于算法已经具备延迟补偿。

若动作不同于名义动作，复用执行校验器，为实际首步质心折线重新建立走廊，
校验落脚点、全部质心样本及与行人时间同步的相交情况。预检不推进 LFPC；
失败的实际动作不会因为名义计划安全就被放行。之后仍执行原有每 20 ms
剩余步态检查。源过期、地图变化或未来相交可以导致保护冻结。

`/mpc/best_traj` 和 `MPC_TimedPlan` 仍是名义预测，`MPC_TimedCollision` 是实际
延迟动作的已检查剩余步态，`/sim_odom` 和 `/mpc/path` 是实际执行状态。
`MPC_HumanResponse` 黄色箭头为最新提示，蓝色为实际朝向，文字为延迟及保护
介入次数。所有录制脚本已采集两个新话题，默认 RViz 配置已添加该图层。

## 参数与实验入口

- 默认关闭：不传参数就是原理想执行。
- 轻量启动：追加 `human_response_enable:=true human_reaction_delay:=0.3`。
- pedsim 启动器：追加 `--human-response --reaction-delay 0.3`；与行人的
  `--pedestrian-mode interactive|independent` 相互独立。
- 零延迟对照：启用模型并设为 `0.0`。延迟必须有限且非负；只支持 planner 3
  的轻量执行，不支持 Gazebo 或实机适配器。
- 新目标、起点和初始化清除队列与每目标保护计数；到达清除待执行提示。

连续 STOP 区间计为一次保护介入。恢复 OK 后再次 STOP 才增加计数。
启动时等数据也可能触发保护，可用 `/mpc/stop_reason` 区分原因。

## 响应诊断 v1

`/mpc/human_response_diagnostics` 的 `Float64MultiArray.layout` 自带索引说明：

| 索引 | 含义 |
| --- | --- |
| 0–3 | 版本、ROS 时间、启用标记、配置延迟 |
| 4–5 | 最新提示序号与绝对朝向 |
| 6–9 | 当前选中提示序号、发出时间、到期时间、绝对朝向 |
| 10–12 | 实际采用提示序号、首次推进时间、实际延迟；尚未采用时延迟为 -1 |
| 13–14 | 实际 LFPC 朝向、等待提示数 |
| 15–16 | 当前是否保护冻结、连续保护区间累计次数 |
| 17–18 | 已实际采用提示的发出时间与绝对朝向 |

提示序号在新目标时重置，跨目标统计须结合发出时间。时间使用 ROS 时钟，
pedsim 标准入口继续使用自有单调 `/clock`。

## 验证记录（2026-11-02）

- `catkin build plan_manage --no-deps --no-status --make-args test_steering_response test_sim_odom_stop kin_replan_node` 构建通过。
- `test_steering_response` 5 项通过；manager 原 69 项加本次 6 项共 75 项通过。
  覆盖延迟前真实运动、边界生效、零延迟、绝对方向不累加、真实 LFPC 状态一致、
  重置、输入过期冻结与恢复、实际步态被新障碍阻挡，以及名义可行而延迟动作
  碰撞时在预检中拒绝且不发布 OK。
- 启动 XML/RViz YAML、话题与标准消息形状、Python 语法和 diff 检查通过。
  启动参数展开确认 `human_response/enabled=true`、`reaction_delay=0.3`；
  CLI 拒绝不启用模型却给延迟、负值及 NaN。实际 marker 消息已收到并检查；
  本轮未重新截图检查 RViz/Ogre，仍需操作者观察方向箭头与文字的视觉效果。
- 所有运行测试使用自有空闲私有 master，清理本次进程，没有重启用户的 master
  或读取/改写记忆场景；pedsim 使用 `--fresh-scene`。

真实 pedsim `blank/crossing`、`independent` 模式：行人 `(0,-3)` 向 `(0,6)`
以期望速度 0.5 m/s 行走，模拟人起点 `(-5,0)` 朝 +X。测试包括：

| 模式与终点 | 观察窗口内到达 | 实际提示生效延迟 | 备注 |
| --- | --- | --- | --- |
| 理想执行，`(5,2)` | 是，9 s 观察结束时已到达 | 无响应队列 | 私有端口 48181 |
| 启用模型，0.0 s，`(5,2)` | 是，9 s 观察结束时已到达 | 0.002–0.021 s | 包含执行回调等待，26 条实际采用提示，端口 45099 |
| 启用模型，0.3 s，`(5,0)` | 是，9 s 观察结束时已到达 | 0.305–0.605 s | 17 条实际采用提示，端口 45401；该直行轮没有方向差 |
| 启用模型，0.3 s，`(5,2)` | **否，45 s 内未到达** | 0.303–0.607 s | 105 条实际采用提示，端口 46507；终点附近反复修正，最终 `(7.157,1.880)` |

转弯延迟轮的最新提示与实际朝向最大差约 0.659 rad，延迟前有真实位移；
保护计数为 1，日志对应启动等待行人数据，之后没有保护 STOP。
未到达是现有名义规划与延迟执行不匹配的负面实验结果，**不能说延迟模式下
导航已稳定或所有闭环测试通过**。本阶段不修改代价、步长或目标判定来掩盖它。
该轮执行检查 p95 约 0.397 ms，完整规划事务 p95 约 20.173 ms，仅代表本场景。

首个转弯轮另触发过 `conflicting duplicate batch`，桥接按原规则锁定为
`FAULT_RESTART_ROUND`；重跑得到上表的完整 45 s 结果。本次没有修改 pedsim
配对/时效保护，若后续复现应单独诊断，不能归为跟随成功或方向延迟效应。

复现命令（已加载 ROS 与 pedsim 两个工作区）：

```bash
# 原理想执行
python3 plan_manage/test/pedsim_navigation_smoke.py crossing \
  --pedestrian-mode independent --goal-offset-y 2
# 零延迟对照
python3 plan_manage/test/pedsim_navigation_smoke.py crossing \
  --pedestrian-mode independent --goal-offset-y 2 \
  --human-response --reaction-delay 0.0
# 延迟压力测试：当前负面结果会使 smoke 的到达断言失败，JSON 已先保存
python3 plan_manage/test/pedsim_navigation_smoke.py crossing \
  --pedestrian-mode independent --goal-offset-y 2 \
  --human-response --reaction-delay 0.3
```

测试日志与 JSON 的前缀为 `/tmp/cane-pedsim-stage3-independent-`，带
`response-0.0` / `response-0.3` 与 `goal-y2.0` 区分；临时文件可能被系统清理。
