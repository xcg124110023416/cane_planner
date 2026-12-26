# Planner-3 LFPC time-synchronized collision contract

## Geometry and timing

`TimedPedestrianCollision` in path_searching is pure domain geometry, independent
of ROS. Bind the exact accepted social hull and world velocity already used for
the current accepted geometry transaction. FIRI always excludes the current pedestrian hull as spatial DWCG, independently
of this future check; see
[periodic-global-reference.md](periodic-global-reference.md). No additional SFM solve, FIRI inflation, intent inference or
polygon rasterization. CV occupancy at future relative time tau is
`P0 + velocity * (execution_epoch - source_stamp + tau)`.

The robot defaults to the rigid full human-cane envelope shared with FIRI and
visualization (human_cane parameters). Rotate it by LFPC torso yaw at each queried
pose; cache SAT normals/support intervals for that yaw. Same-yaw LFPC samples and
execution queries reuse intervals. Contact is collision with 1e-9 m tolerance.
Explicit human_cane/enabled=false retains the fixed circumscribed COM octagon for
historical comparisons. Invalid geometry/time fails closed. The optional timed
ablation does not bypass source freshness, COM/foot corridor-union checks or current-frame
pedestrian exclusion in FIRI.
See [directional-footprint-corridor.md](directional-footprint-corridor.md).

LFPC records actual integration phases alongside COM samples. Copy/reset/prepare
preserve or clear both arrays together. Use the same sampling rule for integration and
stepDuration(). Snap ratios within floating-point roundoff of an integer to
that integer and use the configured endpoint. Otherwise keep only full
intervals. The default .35 s phase contains five .07 s intervals, so the default
eight launch steps cover 2.8 s. Z still represents height. Controller edges consider newly generated samples,
subtract the incoming phase, and accumulate actual elapsed time through ancestry.
Re-roll the selected sequence with identical model times and corridor checks.
Full-footprint mode adds <=5-degree intermediate turn poses at each
step root, at that root model time. Keep path/yaw/time arrays together through replay
and actual execution-age recheck. Legacy point/circle mode retains original samples.

## Support-foot containment

Each rollout checks foot placement against the spatial union of corridor regions.
Execution also checks support-foot containment when rebuilding the remaining
step. Neither rollout nor admission separately tests whether a predicted
pedestrian crosses the stationary foot during the support interval. Spatial
membership alone does not rule out such a crossing.

## Transaction and execution

Manager binds hulls/velocities/source age under the existing nonrecursive accepted
observation lock, after geometry and before MPPI optimization. Freshness, original stamp,
receipt and generation authorization remain mandatory. The default rollout gate
checks corridor containment. With `mpc/timed_rollout_reject=true`, rollouts
also reject collisions at time zero and across the full prediction horizon.
Default walking admission skips the human-cane overlap query. The observation
token is still required. STOP recovery checks the
current pose and first support phase including the turn and endpoint. A predicted
overlap prevents recovery. The optional full-horizon mode retains the selected
trajectory overlap diagnostic at admission. A pending global reference still needs a valid
planning corridor, MPPI result and current observation token before adoption.
The optional full-horizon rollout gate still controls candidate filtering.
One bounded collision witness retains COM, future offset and source age at check.

Production lightweight mode (planner3 && simulation && !gazebo) queues the first
step from an immutable boundary LFPC copy. A 20ms timer samples the exact LIPM
solution at elapsed ROS time, using the same discrete phase duration and switching
support only once at completion. One advance is capped at 40ms; delayed callbacks
and STOP reanchor the clock instead of catching up by jumping multiple steps.
The timer and FSM serialize through fsmMutex_, then dynObsMutex_; pedestrian
callbacks take only dynObsMutex_. At a completed phase the timer may request the
next plan immediately, avoiding an extra 100ms FSM idle wait. Global scheduling
continues during the phase, but controls/reference adoption wait for its boundary.

Before EACH advance, bind a fresh accepted observation and rebuild its geometry.
Check COM samples and support-foot containment in the admitted corridor union.
No per-point static-map query is made. An unchanged selected-map revision retains
the admitted corridor while it passes containment. On a selected-map change or a
failed spatial certificate, rebuild current-frame FIRI from the actual pose along
the COMPLETE remaining support-phase COM polyline, using the same selected-grid
classifier and current pedestrian hulls. Protect the actual current human-cane
hull and the current support foot in the root region. Validate the support foot,
all remaining COM samples, and the map revision before committing the replacement.
Do not rebuild execution free space from the
remote global reference: an obstructed reference suffix must not freeze an
otherwise safe remaining support phase. A successful execution rebuild is private
to that admitted phase; it neither replaces the planning reference/visible planning
corridor nor bypasses full FIRI/MPPI authorization at the next boundary. A failed
remaining-step rebuild/containment freezes the original phase and leaves a rebuild
pending. Fresh observations can clear the failure even with an unchanged map
revision. Reject a map revision change during planning before admission.
Grid snapshots and revision reads use the local producer mutex. The local
revision changes on changed ESDF distance values/reset, not identical recomputes;
unselected local updates do not invalidate a fixed global static backend. Do not apply future full-hull static SAT or
full-hull containment in that spatial corridor. Dynamic checks retain the complete
human-cane envelope at current/proposed poses, nominal LFPC samples, additional
20ms samples and root yaw sweep. Reauthorize that original current token immediately
before advance. Dynamic query time is source_age + max(0,sample_phase-target_phase).
Current/proposed poses use the current epoch. Remaining poses use their
remaining phase offset. Overlap during this check is logged. If the execution
corridor, observation token, clock or LFPC state cannot support a step, the
lightweight plant holds its current pose and publishes a zero-twist heartbeat.
Fresh valid inputs may resume the checked remainder. The diagnostic preserves
the cause and phase for analysis.

`/mpc/stop_advice` and `/mpc/stop_reason` carry active advice only. The planner
issues it for `CORRIDOR_YIELD`, excessive first-step turns or an optimization
with a valid corridor and no feasible trajectory. During STOP the 10 Hz FSM
requires consecutive feasible plans within the turn limit. An admission overlap
resets the recovery count and keeps STOP active (`STOP_RECOVERY_OVERLAP`). Unavailable steps are logged as `Step unavailable`.
A stop reason of `OK` indicates the absence of active advice. The execution
diagnostics separately report actual advancement and plant holds.

Default FIRI excludes static cells and current pedestrians, with the actual
current human-cane hull protected. The optional `mpc/timed_corridor_enable` mode
uses FIRI regions certified against the swept pedestrian occupancy of each
window and retains the same execution-age SAT check. Candidate and output rollouts
require the COM and support feet to stay in the spatial union of all windows.
Only cane-tip window violations incur a time-discounted distance cost.
First-step execution uses the spatial union and the execution-age SAT check.
The lightweight simulation can enable
`mpc_timed_corridor_yield_enable:=true` (`--timed-corridor-yield` in pedsim) to
test yielding from the existing layers before scheduling a support phase.
The check uses the selected rollout and finds its first footprint outside the
matching layer. A timed obstruction must fit in another layer to establish that
there is a change in availability. The current pose must fit in every layer until
that obstruction clears or the prediction ends. If the certified prefix reaches
a later support boundary with enough room to wait, execution can continue.
For a later waiting pose, the required distance from the corridor boundary is
the maximum observed pedestrian travel over one support phase. A yield publishes
`CORRIDOR_YIELD`, holds the current phase boundary, and plans again using current
observations. No resampling or separate corridor construction is needed. The
execution-time overlap check still produces diagnostics.

This certifies only sampled configured rigid-envelope poses
under CV; no continuous swept LIPM, acceleration/turning uncertainty or physical
braking claim. Lightweight motion now follows model time within callback jitter;
stalls/STOP slow or freeze that motion rather than skipping unchecked phases.

## Outputs and regressions

`/mpc/timed_best_path` is nav_msgs/Path in world. The initial header stamp is the
execution epoch in the default mode, or the shared prediction epoch in time-layered mode;
pose stamps are epoch + actual future offsets, positions keep spatial Z. It is
empty on STOP, an unavailable step, fresh empty/disabled input, reset or arrival.
`/mpc/timed_collision` is a dedicated world MarkerArray with DELETEALL before each
frame, bounded lifetimes and stable timed_robot/timed_pedestrian/timed_labels
namespaces. At most ten matched pairs with +seconds text; cyan-to-magenta
encodes increasing time. STOP shows one red Rejected witness, never a stale safe
trajectory. Invalid/empty/reset/arrival clears outputs. RViz display name is
MPC_TimedCollision. Recorders include both topics.

During lightweight execution this display is replaced by the checked REMAINING
first support phase, with current authorization epoch and remaining offsets;
markers subsample every third pose and expire after .15s. It must not keep old
whole-horizon timestamps. An unavailable step clears the path. MPC_HumanCane shows actual pose in this mode; best_traj
remains the last MPPI prediction, not current execution authorization.

`/mpc/timed_plan` independently retains the latest selected full-horizon marker
snapshot (RViz MPC_TimedPlan, enabled by default). Publish it alongside the
planning visualization, with original epoch/geometry and `Plan +seconds` labels;
do not replace it with 20ms execution markers. It has the same bounded .6s
lifetime. STOP/invalid/empty/reset/arrival clear this snapshot; a fresh empty or
disabled source in the execution path clears it immediately as well. This topic
can show overlap after the admitted first step with default corridor-only sampling. Recorders
capture both planning and execution visualizations. Regress that a >1s planning
horizon remains visible after a .02s execution tick while timed_best_path still
contains only the checked remainder, and that expiry/empty input clears the
retained snapshot.

`/mpc/execution_diagnostics` Float64MultiArray v1 has eight fields:
version, ROS epoch, executed phase, effective duration, ACTUAL advance (zero on
STOP), stopped, current accepted generation, validation seconds. The 33-field
planning diagnostic keeps21=1 when a step is queued without immediate integration.

Debug indices 0–25 retain positions; 5=timed rejected edge/query count,
19=spatial-only mode. Append 26=timed active, 27=point checks (search/replay/final),
28=admission overlap checked, 29=check passed (only meaningful if 28=1). Distance/CPA metrics remain unavailable;
SAT axis projection gaps must not be reported as Euclidean clearance. Final plan
validity is false after execution rejection. MPPI optimization evidence describes
sampling/weighted-update replay; execution safety is independently indicated by
28/29 at admission, then execution_diagnostics and STOP while the lightweight
plant advances. See [lfpc-mppi.md](./lfpc-mppi.md) for the optimizer contract.

Tests cover SAT contact/containment/rotated separation/invalid/empty/CV;
controller sample timing/copy/reset, first-step admission with a colliding suffix, full-horizon opt-in rejection, source age,
latency rejection and ablation; manager captured snapshot and source-age binding,
matched future marker/path stamps and empty cleanup, continued advancement during
reported overlap, and frozen odometry without STOP advice when a step is unavailable. Add exact LFPC endpoint equivalence, phase and
support switching; a blocked retained reference must allow a safe remaining step
to finish and a fresh global candidate/MPPI plan to be adopted at the boundary;
an actual midphase blocker must preserve state/foot/phase and resume after clear.
Also cover enqueue without motion, timed advance/catch-up bound, new-frame
STOP/resume, source expiry, goal reset, idle heartbeat, mode guards, delayed global
worker progress and current execution display time/geometry. Existing transaction/
arrival/static tests remain.
Opt-in same-budget benchmark (10 steps, 256 samples, 2 iterations): test_static_mpc with
`--gtest_filter=TimedMpcRuntime.DISABLED_BenchmarkSameMppiWork --gtest_also_run_disabled_tests`.
