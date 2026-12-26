# Cane Planner

The current focus is planner 3 on `mpc-lfpc-prototype`. Read `README.md` for
architecture, launch commands and supported modes.

## Scope

User reaction delay is a known limitation. Keep the existing optional simulation
as experiment evidence. Leave delay modeling, compensation, and related tasks
outside the project scope unless the user explicitly changes it.

## Build and verification

- Use `catkin build`; never mix it with `catkin_make` in this workspace.
- Run checks relevant to the change. Update documentation when behavior changes.

## ROS processes

- Preserve user-owned ROS masters and nodes unless the user requests a restart.
- Unattended tests use an unused private master port, verify process ownership,
  and clean up only their own processes.

## Project references

- Planning contracts: `docs/development/planning-runtime/index.md`.
- RViz/operator guidance: `docs/development/operator-visualization/index.md`.
- Social-force simulation: see `plan_manage/config/pedsim/USAGE.txt`. Before
  continuing map, pedsim, multi-pedestrian or scene-editor work, read the local
  `docs/PEDSIM_IMPLEMENTATION_PROGRESS.md` if present. Update its status and next
  step locally when ending a stage.
- Use the repository guides above for development and verification. Trellis
  was retired from this project.
