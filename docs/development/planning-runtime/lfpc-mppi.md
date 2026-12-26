# Planner-3 LFPC MPPI contract

## Scope and objective

`MpcController` replaces the intermediate five-angle beam controller with
MPPI-style continuous steering optimization. Planner 4 remains separate.
Optimize only the N relative heading increments `api`; validated nominal al/aw
remain fixed. The objective penalizes turn magnitude and changes between steps:

```text
J = sum(w_steer * abs(api[n]))
  + sum(n > 0 ? w_dapi * abs(api[n] - api[n-1]) : 0)
  + (local_arrived ? 0 : w_goal / N * terminal_goal_distance)
```

Local arrival only suppresses distance cost. It never truncates later walking
costs or checks. Only a fully safe incoming step inside the actual final-goal
radius can terminate a rollout; the manager supplies that goal separately.
Retain the exact LFPC discretization and model state copying. Do not restore
old local-goal early termination, velocity optimization or planner-4 risk costs.

## Optional margin scoring

When `mpc/margin_cost_enable` is true, take the minimum Euclidean gap between
the predicted human-cane hull and the boundary of the corridor union over the
rollout poses, including intermediate turns. Internal seams are removed before
sampling. Touching or crossing the boundary gives zero clearance. Charge
`w_corridor_margin * max(0, d_corridor_comfort - min_gap)^2` once per sequence.
When the footprint is disabled the geometry reduces to the COM point. The
corridor score is disabled by default. Pedestrian SAT still applies at
STOP recovery and optionally during full-horizon rejection.

When margin diagnostics are enabled, `/mpc/optimization_evidence` appends
`[min_sat_gap_m,sat_gap_observation_age_s]` after both iteration cost arrays.
The gap is from the selected replay at the planning epoch, including root and
turn poses. A value of `-1` with a valid age marks contact or overlap. Measure physical clearance separately
from executed poses and reference geometry.

## Time-layered corridor

With `mpc/timed_corridor_enable=true`, each rollout must keep its COM samples
and support feet in the spatial union of certified regions across all time
windows. Only the cane tip contributes to the time-layer penalty. Each step
uses the maximum discounted violation across turn sweeps and walking samples,
including tip positions outside the spatial union. Disabling the human-cane
model removes this penalty.
The per-step maxima are summed across the rollout and multiplied
by `mpc/timed_corridor_violation_weight` (default `6.0`). Each penalty is the
Euclidean distance to the assigned window divided by `1 + t`, with `t` in
seconds. An empty window incurs the equivalent of a one-metre violation. On
shared time boundaries the larger distance applies.

The spatial union supplies the corridor for nominal first-step execution.
Time-layered mode skips the optional corridor-union margin cost.

With a valid corridor, PlannerManager issues STOP when MPPI finds no
feasible trajectory (`NO_FEASIBLE_TIMED_TRAJECTORY` or
`NO_FEASIBLE_TRAJECTORY`). In timed mode the manager also checks the
selected rollout, including any fallback, before issuing the first step.
The first two support phases must keep the human-cane polygon area centroid
inside the union of regions for each matching time layer. The point model
uses the COM. The check uses nominal rollout times, includes turn sweeps,
requires both layers at shared boundaries and ends at the last available
step for a shorter terminal plan. A failure triggers `TIME_LAYER_INFEASIBLE`
without another candidate search and resets the recovery streak.
This point check does not certify the entire envelope or a safe waiting pose.
Once in STOP, the
robot holds pose, keeps refreshing observations/reference/corridor, and resumes
walking only after `mpc/stop_recovery_cycles` (default `3`) consecutive feasible
cycles passing temporal admission and clear of predicted pedestrian overlap.
Only the 10 Hz FSM replans during STOP. The 50 Hz execution timer cannot
advance the streak. The planner publishes `STOP_RECOVERY_WAIT` while confirming.
An overlap in the admission check (first step by default, full horizon with
`timed_rollout_reject`) resets the streak and publishes `STOP_RECOVERY_OVERLAP`.
Infeasible plans and invalid inputs also reset the streak.

The lightweight SANDO launch enables `mpc/timed_goal_section_enable` and sets
`mpc_lookahead_dist` to 1.2 m for the timed goal section. After building the
corridor, take a cross-section perpendicular to the reference segment at the
lookahead station, capped at the end of the timed reference.
Each layer starts at the reference origin and grows convex regions up to
the farthest continuously covered station. A blockage ends that layer's
expansion and preserves its certified prefix. Intersect the cross-section
with all certified regions in each layer, merge overlapping intervals, and
keep only the connected interval containing the reference point. At the interpolated first forward crossing,
let `L` and `R` be the distances from the CoM to the section boundaries.
Add `mpc/timed_goal_balance_weight * (abs(L - R) / (L + R))^4` to the rollout
cost. The ratio is capped at one outside the interval, where the goal
distance term also charges the lateral gap. For a rollout that falls short,
score the point with the greatest forward progress and include the remaining
distance to the section. At time boundaries use the larger score across the
two active layers for each cost term.
When no layer supplies an interval or the station reaches the final goal, use
the point objective. When a rollout ends within the final goal tolerance, its
remaining goal distance is zero. A goal section crossed before termination
still contributes the imbalance cost. The timed containment and execution
checks remain active.

Set `mpc_timed_goal_balance_weight:=0` to isolate the new cost, or append
`mpc_timed_goal_section_enable:=false` for a point-goal comparison.

The manager builds these windows from the current transaction's accepted map
and pedestrian observations, before MPPI. It publishes the same window set
for RViz and uses the same prediction epoch for the selected-plan display.
The existing spatial-only snapshot message is published in spatial mode.

## Sampling and update

Optional `mpc/passing_mode_enable` groups samples in a single plan call. The
controller uses the observed body center with the same time offset as SAT.
It chooses one interaction from the initial LFPC proposal, classifies valid
rollouts by relative turn after approach and departure, and compares groups
only when each direction has at least three feasible samples. All verified samples
remain eligible for the existing fallback. The optimizer retains its normal
weighted and final rollout checks and writes no cross-cycle passing state.

With grouping enabled, `/mpc/optimization_evidence` appends the optimizer's
selected rollout mode after the legacy arrays and the optional two margin
fields, followed by five values per iteration: positive count, negative count,
weighted group, count with nonzero weight, and effective sample size. Zero in
the weighted group means ordinary weighting across all valid samples. A
manager rejection can still prevent the optimizer's selected rollout from
being executed.

Launch defaults: N=8, K=256, iterations=2, temperature=.4, sigma_api=.35 rad,
seed=0. Direct C++ default N remains 6. Supported N=1..32,
K=1..4096, iterations=1..16; finite positive temperature, finite nonnegative
sigma, nonnegative seed and validated fixed gait/weights are mandatory.
Configuration failure returns invalid zero command and clears warm start.

Planner-3 nominal_aw defaults to .1 m in both launch and C++. This is an LFPC
lateral control bias, not the distance between foot centers. With h=1 m,
t_sup=.35 s and delta_t=.07 s, each support phase has five samples and
straight walking settles to about .536 m lateral separation with this setting.
Planner 4 retains its zero-width launch setting. Existing zero-width geometry
fixtures explicitly select aw=0; a nonzero-width regression checks actual LFPC
placements, bounded lateral COM motion and left/right interpretation at rotated
headings.

At the previous aw=.15 setting, the nominal straight-placement regression passed,
but the existing 1.8 m-wide cold-start right-angle fixture and its
reference-seeded variant did not find a feasible full rollout at the original
budget. Recheck cornering when changing gait parameters; straight-placement
checks alone do not establish it. The prior cornering evidence below used
smaller lateral settings.

The .35 rad launch/default spread was selected after the mixed_turn_upper
lightweight route repeatedly stopped with .15 rad cold-start exploration.
Both that cornering route and mixed_stress reached their final goals with the
same 256x2 budget at .35 rad. Keep a default-budget cold-start 90-degree corridor
regression; do not repair sampling failure by shortening the checked horizon or
relaxing geometry. This evidence is scenario-specific, not completeness.

Each rollout starts at the current LFPC state. The manager seeds an empty
control sequence from the reference path. When the reference is retained,
the previous plan shifts forward one step with a zero appended. A new route
candidate clears that sequence before seeding by default. With
`mpc_keep_warm_start_on_replan:=true`, a nonempty shifted sequence remains
the sampling mean under the updated goal and corridor. An empty sequence
still uses the candidate reference. A withheld command also clears
the sequence. If no seed is available, MPPI starts from zero relative turns.
MPPI limits every predicted turn to `mpc/first_step_turn_limit_deg` (default
45 degrees). Setting the limit to zero or disabling `mpc/horizon_turn_limit_enable`
removes the bound for all steps, including the first.
Spatially invalid samples receive zero weight. The time-layer penalty ranks
valid samples.
Seed the RNG once at initialization; reset
does not silently reseed it. Identical seed and identical calls/inputs reproduce
the samples on the same toolchain; live sensor timing may differ between runs.

Each iteration reserves slot 0 for the proposal and slot 1 for this cycle's
best verified candidate, or zero steering if none. Both slots use the same rollout checks. Remaining slots are paired
positive/negative Gaussian perturbations around the proposal. Represent each
sampled turn by the shortest equivalent angle to keep the yaw sweep within one
half revolution.
K<3 has no random exploration. Samples are full control sequences, not branches
of a quantized tree. Unsafe/nonfinite rollouts have infinite cost and zero weight.

```text
rho = min(finite J)
w[k] = exp(-(J[k]-rho)/temperature) / sum(exp(-(J-rho)/temperature))
proposal[n] = sum(w[k] * sampled_api[k][n])
```

All-invalid batches have all-zero weights; never assign uniform weights to
unsafe sequences. This finite sampled update with hard rejection is
an MPPI-style optimizer, not a certificate of strict local/global optimality.
No penalty or safety guarantee is inferred from the Gaussian distribution.

## Feasibility, selection and execution

One production rollout evaluator checks the support foot and every generated COM
sample for containment in the certified spatial corridor union. They may occupy
different regions. Do not query the static map per rollout point: FIRI owns that
certificate, and the manager checks its selected-map revision before admission.
FIRI certifies current-pose hull containment and current pedestrian exclusion
before MPPI. During rollout, future human-cane envelopes provide the geometry
for optional corridor scoring and full-horizon SAT when
`mpc/timed_rollout_reject=true`. By default, only the corridor gate determines
rollout geometry feasibility. Intermediate step-root turn poses retain their
yaw and time. Default walking admission skips timed SAT for the human-cane envelope. STOP recovery checks the root and first step.
See [lfpc-timed-collision.md](./lfpc-timed-collision.md).
A sequence must complete the horizon under the active rollout checks, or
terminate at the actual final goal.

The weighted mean must pass the same full rollout evaluator: a mean of feasible
controls can cross the gap in a nonconvex union. When full-horizon rejection is
enabled, the reevaluation also catches time-dependent collisions. The first
step must pass the admission check before it can be executed.
If valid, it becomes the next proposal. Retain the lowest-cost verified weighted
iterate as the optimized candidate. Raw seeds participate in sampling and
remain eligible for fallback only when all weighted updates fail. Separately
retain the best verified sample or weighted iterate from this planning cycle.
On weighted failure, use that current-cycle candidate as the next proposal.
If at least one weighted update is valid, select the optimized candidate;
otherwise select the current-cycle best verified fallback. This preserves
weighted optimization as the primary result rather than merely selecting a
random minimum. No feasible candidate means STOP. A final independent full
rollout from the original LFPC state must reproduce finite cost, step count and
terminal status exactly before returning its first command.

Only that final replay captures one support placement per accepted step in
`getBestFootsteps()`, including its physical target-foot side and model heading
before `prepareNextStep()` flips the leg. The legacy LEFT_LEG formula uses a
negative local-y lateral bias, so the visual target-foot side decodes the opposite
of that legacy branch identifier; the dynamics and stored LFPC state stay intact.
Weighted optimization averages controls,
not foot positions. Failed plans, reset and failed execution-epoch revalidation
clear placements with the selected COM path. No sampled-rollout foot storage is
allocated. The manager publishes `/mpc/selected_footsteps` after authorization;
the RViz display is a nominal plan snapshot and does not promise execution of
the whole horizon. See the operator marker contract for colors and clearing.

The manager validates the original observation token and the certified corridor
before accepting a step. Time-matched pedestrian overlap is recorded. An
unavailable step clears the warm start and holds the lightweight plant in place.
The final source check can make an apparently successful optimizer result
unavailable. Lightweight
mode queues the first support phase after authorization and executes exact LFPC
samples on a 20ms timer, rechecking current geometry and remaining-step times before
each actual advance. Reoptimize steering at support boundaries, not each timer tick.

## Diagnostics and visualization

The optional steering-delay diagnostic reproduces a known limitation. Delay
compensation is outside the current project scope. It is applied **after** nominal
MPPI selection, not inside its cost or rollout model. `human_response/enabled`
defaults false; `human_response/reaction_delay` defaults .3 seconds. The response
queue stores absolute headings with issue/release times. At a support boundary,
the latest due cue replaces the responded heading; pending cues retain the
previous heading while the actual LFPC continues moving. There is no timer sleep,
pose snap, odometry-only delay or second authoritative plant. MPPI replans from
the actual full LFPC state. Other response effects are not enabled.

When the delayed first action differs from the nominal one, build its own COM
reference corridor with the current-pose hull and current pedestrians, then
check its support foot/COM union and time-matched pedestrian SAT with the same
executor validator. Preflight does not advance the plant. It can reject a safe
nominal plan's unsafe delayed action before publishing OK. Normal 20ms execution
checks continue afterward; nominal MPPI snapshots remain reference predictions,
not the actual delayed future. Only successful actual advancement acknowledges
cue application. The diagnostics separate issue, due, selection and first
actual use; boundary scheduling and callback/compute time increase realized delay.

Existing protection freezes phase/pose on a failed check. Count each continuous
STOP episode separately from successful responses; do not claim reaction/braking
distance or unguarded human-navigation success. Goal/start/init reset pending
cues and per-goal counters, and arrival clears queued cues.

`/mpc/sample_trajectories` shows a bounded uniform subset of actual last-iteration
rollouts without drawing extra random values. Existing selected trajectory,
time-matched hull pairs and timed path outputs remain. Historical beam_evidence
is replaced by optimization_evidence (Float64MultiArray, version 1):

| Index | Meaning |
|---|---|
| 0 | schema version |
| 1,2,3 | horizon, samples per iteration, completed iterations |
| 4,5 | evaluated sampled sequences, valid sampled sequences |
| 6,7 | weighted rollout checks, weighted rejections |
| 8 | last iteration effective sample size, `1/sum(w*w)`; zero if all invalid |
| 9,10,11 | selected steps, actual-final terminal, independent replay valid |
| 12,13 | best verified cost across all candidates, selected executed cost |
| 14.. | I retained-best costs, followed by I weighted costs |

Nonfinite/unavailable costs serialize as -1. Retained-best cost is nonincreasing
by construction; weighted costs need not be monotonic. Evidence is published
before final execution authorization and does not certify that integration
occurred. Debug fields 28/29 record the admission-time overlap check.
STOP topics report stop advice and lightweight execution diagnostics report plant holds and advancement.

Existing debug indices are retained. Field 1 is valid/evaluated sampled ratio,
7 is sampled count, 16/17 are valid sampled counts, 15 is -1 unavailable, 20 is
weighted-check performed, 21 is fallback because every weighted update failed.
Field 6 retains the legacy static-reject slot but now counts invalid LFPC model
outputs only; COM/foot union failures use field 12 (convex corridor rejects).
Field 19 remains spatial-only mode (zero when timed collision checking is active).
Fields 2/22 differ when a sampled fallback is cheaper than the selected weighted
solution. Counts include proposal/retained anchors in every iteration, so they
are not independent Monte Carlo trials or a collision probability. Rejection
counters additionally include weighted/replay/final checks.

## Regression and limits

Test actual production sampling, stable weights/all-invalid behavior, collision
of a mean across a nonconvex union, support-foot rejection/fallback, deterministic
seed, warm-start shifting, continuous cost reduction and exact sequence replay.
Keep local-arrival suffix cost/full-horizon checks, true final termination,
timed crossing/latency and real manager transaction/STOP/arrival tests.

Measure the full-footprint overhead with the opt-in same-budget benchmark in
[the corridor usage guide](../../PLANNER3_CORRIDOR_USAGE.md).
Finite sampling can miss feasible routes. Fixed gait does not add waiting/speed
actions. Current-frame DWCG excludes currently occupied pedestrian space even if timed SAT
predicts it will later be vacated; timed SAT remains an additional future check.
Periodic full global A* supplies candidate references before MPPI; see
[periodic-global-reference.md](periodic-global-reference.md). Sampled CV
collision checks and time-driven lightweight execution retain the timed-checker limitations;
no continuous-motion, physical-braking or real-hardware tracking claim.
