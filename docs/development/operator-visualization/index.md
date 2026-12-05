# Operator Visualization Guidelines

> RViz and ROS-facing operator tools are the project's actual UI layer.

## Scope

There is no web frontend in this repository. Operator-facing work belongs in RViz, ROS scripts, and the `plan_manage` Qt/RViz pedestrian plugin. Do not invent browser component, hook, or client-store conventions.

| Guide | Applies to |
|---|---|
| [RViz and launch layout](./rviz-and-launch.md) | RViz configs, launch composition, frames, and displays |
| [Markers and topic contracts](./markers-and-topics.md) | Paths, point clouds, markers, obstacles, and goal topics |
| [Operator verification](./operator-verification.md) | Simulation, RViz inspection, and visualization quality |
| [Pedestrian editor](./pedestrian-editor.md) | Single-pedestrian RViz panel, placement tool, and simulator control |
| [Social-force scene editor](./social-scene-editor.md) | Real pedsim multi-person editing, pause, persistence and scene revisions |

## Operator interaction

RViz is the primary operator UI. The simulation launcher selects its display
configuration and passes it to `plan_manage/launch/rviz.launch`. Operators set
targets with `2D Nav Goal`, which publishes `/move_base_simple/goal`.

## Evidence files

- `plan_manage/config/planner3_sando.rviz`
- `plan_manage/config/pedsim.rviz`
- `plan_manage/launch/rviz.launch`
- `plan_manage/launch/sim_kin_replan.launch`
- `plan_manage/src/planner_manager.cpp`
- `plan_ctrl/src/L1_controller_v2.cpp`
