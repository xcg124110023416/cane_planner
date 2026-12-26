# Periodic full global reference (planner 3)

Planner 3 refreshes the route to the final goal independently of local MPPI success.

## Scheduling and search

After the existing initial-route activation, check manager/global_replan_period
(default .2s, finite .1..5s) every active planning transaction. The first active
cycle refreshes immediately. Keep a fixed next-deadline ROS phase instead of adding the period to every
actual late start. On each due attempt (including failures), advance that deadline
past now once; skip missed slots without catch-up bursts. Goal reset clears both
last-start and next-deadline times; clock rollback reanchors the schedule, without
bypassing original source/receipt freshness. This is best-effort cadence on the
existing 100ms FSM, not a hard 5Hz deadline. One background job is allowed at a
time; busy slots are skipped. Lightweight route adoption occurs only at support
boundaries, so path publication is not a 5Hz guarantee.

Astar::snapshotGlobalReference copies the selected grid and configuration under
the manager transaction. Astar::evaluateGlobalReference evaluates this immutable
value in a background worker, without a live manager, map, Astar object or mutex.
Projected 2D occupancy snapshots crop the aligned map by integer index, using the
same inflated-occupancy and known-region masks as point queries. The planner and
execution checks share this grid reader.
The synchronous `searchGlobalReference` wrapper remains available for algorithm callers.
Reference search uses a 2D lattice of CoM positions and terminates at the exact goal.
The lightweight and pedsim defaults use SANDO heat for initial and periodic A*.
Current pedestrian body rectangles are hard obstacles. Predicted pedestrian motion
and static occupancy boundaries contribute heat to the edge cost via the destination
cell. The simulation launch defaults to `astar/sando_pedestrian_heat_weight=4.0`.
The search scales each pedestrian's heat before choosing the hottest contribution
from the walls and all pedestrians. Each cell has a single heat value for the
whole search. This mode defaults to a projection of the inflated local simulation
cloud with ESDF disabled.
[Launch and details](../../../README.md#sando-热力图-a-仿真)

For the non-SANDO comparison, the immutable query carries the current pedestrian
hulls, translated to the search epoch, as a hard overlay. Its forecast uses the LFPC
nominal speed and step duration. Within the MPPI horizon, a segment that intersects
a moving hull at the estimated arrival time adds
`astar/w_pedestrian_prediction * edge_length` once. The default weight is 4.
The hard edge checks cover whole occupied cells and use the configured route margin.
The original pedestrian observation is used for execution-age collision checks.

Lightweight SANDO simulation reads inflated local cloud columns inside the
configured local map update range. Initial and background A* keep the map
extent and goal, assuming cells beyond that window are free. The heatmap
marker uses the exact observed cell indices saved with the search snapshot.
FIRI uses the same range at its planning pose and clips the continuous
reference prefix to the grid edge. Execution retains the admitted corridor
and checks sampled positions against the current window. Each window is
centered on the pose used to construct it. The PCD supplies a range-limited
snapshot, without ray occlusion or observation history.

Each search uses a static-grid snapshot and cached
point/segment certificates.
Occupancy prefix sums may skip an AABB only when every covered
cell is free. Preserve full SAT/cell checking otherwise. The comparison search
uses a search-scoped comfort field as a soft cost. Deadline <=.2s and, when source enabled, half remaining original
header/receipt freshness. Grid/field work is bounded but not preemptible; check
deadline after it and inside expansion, geometry, prefix and comfort loops.

## Worker lifecycle and pending candidate transaction

Poll the single future without waiting. Keep at most one completed result in the
mailbox while a lightweight support phase executes. A goal/start reset increments
the revision and clears that mailbox; it never replaces or waits for a running
future. Old-revision, wrong-enable-mode, clock-invalid and originally expired
results cannot become candidates. A new observation generation alone does not
invalidate spatial guidance: the result is never execution authorization. Reattach
its full path to the nearest segment from the CURRENT actual CoM, then certify
that connector with the current FIRI result. The worker has no manager capture, so
its bounded shutdown completion cannot access destroyed runtime state.

Under one nonrecursive accepted-observation lock: capture current frame, build
geometry, poll and schedule global work, build FIRI for the candidate or retained
reference, seed copied LFPC, run MPPI and check original-frame authorization,
execution-epoch revalidation and route commit. Lightweight mode queues the first
support phase without moving the plant; other adapters retain immediate integration.
All candidate headings enter the same feasibility checks, including reversals.
The MPPI turn limit still applies to each walking step.
A new candidate resets optimizer warm start by default. The experimental
`mpc/keep_warm_start_on_replan` option retains the shifted optimizer proposal.
The actual LFPC state is unchanged in either mode. The candidate target
and reference are temporary; only successful final execution authorization replaces
global_waypoints_/index/lookahead. Publish accepted A* afterward. Search failure
may use the retained route only after fresh FIRI/MPPI/all execution checks.
Candidate corridor or MPPI rejection retries the retained route once in the same
observation transaction, rebuilding geometry and resetting/seeding MPPI from the
actual LFPC state. Do not schedule another search or reuse old corridor/controls.
Report RETAINED_AFTER_REBUILD_FAILED or RETAINED_AFTER_MPPI_REJECTED on successful
fallback; rejected candidates never replace the authoritative route. Invalid or
expired observations still withhold execution. Keep the zero-twist hold heartbeat,
current-root containment, COM/foot certified-corridor-union checks, selected-map
revision validation and exact goal. Log time-matched pedestrian overlap.

With the default time-layered corridor, FIRI separates each layer
from static cells and the pedestrian envelopes swept during that interval.
The spatial comparison separates static cells and accepted current pedestrian hulls.
Nonempty frames report CURRENT_FRAME; empty/disabled frames remain STATIC_BASE.
In spatial mode, new global candidates require complete active-length FIRI.
For the retained reference, adaptive FIRI may return a connected independently certified prefix
when a farther geometric obstruction prevents full coverage. The full MPPI
prediction and execution checks must fit that fresh prefix to produce an executable step.
Never substitute a static-only corridor or accept invalid/numerical/expired work
as a prefix. A geometric output-certificate failure after one or more certified
regions may retain only that prior prefix after re-certification; a first-region
or failed re-certification withholds the step. `complete`, `covered_length`, `suffix_reason` diagnostics distinguish
this from full coverage; the truncation marker is orange. Preview still requires
complete coverage and has no STOP authority. Preview defaults to .2s (.1..5s),
with fixed next deadlines initialized from the global search phase, not the
variable completion time after MPPI. Both global and preview eligibility use one
scheduling epoch captured after acquiring the accepted-observation mutex: using
wall time before search for one and after MPPI for the other can cross a deadline
within a non-refresh cycle and launch a doomed preview. This epoch is ONLY for
scheduling; source age, CV extrapolation, deadlines, authorization, static preview
creation stamps and execution checks still use their original real times.
Keep its independent parameter, pure async
value-copy job, source/receipt expiry and route/goal revision rejection. This
avoids launching due previews on intervening non-refresh cycles merely because
previous search duration moved the relative launch phase. No stale job acceptance
or continuous/guaranteed display rate is implied.

In `mpc/timed_corridor_enable` mode, build time-layered FIRI on the pending or
retained reference under the same observation lock. The spatial union of all
layers certifies the root and supplies first-step execution geometry.
The selected MPPI rollout must fit this union. Distance outside the assigned
time layer contributes to its score throughout the horizon. RViz shows the
exact planning layers from that transaction.

Spatial ablation retains current-frame pedestrian FIRI exclusion and periodic
search. Source/receipt max age stays .5s.
All samples, yaw/time arrays, weighted validation and selected replay remain.
The search uses a nominal walking speed and has no wait action.
Lightweight execution now follows elapsed model time; see the timed collision contract.

## Outputs and regressions

Existing A* path, preview, human-cane and timed displays remain. Text debug declares
route_scope=FULL_GLOBAL, period and global_replan status/attempts/seconds. READY is
pending, SUCCESS means execution-authorized commit. Failure statuses distinguish
NO_PATH, TIMEOUT, REBUILD_FAILED, MPPI_REJECTED, EXPIRED and EXECUTION_REJECTED.
NOT_NEEDED means no attempt this transaction; SEARCHING means a job is pending,
SUPERSEDED means its goal/source mode changed. Keep metric array positions. In the
33-field transaction array, 14 and 22..28 describe a completed global worker
result; they are NOT time spent searching in this local callback. Field24 is
request snapshot cost on the manager thread; 15 measures candidate FIRI, 16 one
MPPI pass. Fields18/19 measure actual callback cost. Queuing a lightweight step
keeps field21=1; actual motion has its own execution diagnostics.

Regress proactive refresh while MPPI already succeeds, preview publication despite changing search durations,
configurable .5s boundary, default .2s timing, .1s jitter
phase preservation, skipped-slot handling, newly acquired
static occupancy, temporary current pedestrian overlay, exact nonlattice goal and
full-map detour outside former local bounds. Keep no-path/fresh-clear resumption,
source/search/rebuild/MPPI/execution failure with no commit, queued callbacks, current-root
hull/FIRI, actual arrival and STOP/idle heartbeat. Replay the real office
start/goal under an owned private master, plus a still-present pedestrian bypass.
Record actual timings and intermittent STOP; do not infer continuous safety.
Regress delayed search with continued plant/observation updates, immutable map
snapshots, single in-flight work, revision/expiry rejection and exact point/segment checks
against an independent whole-cell/pedestrian oracle.
