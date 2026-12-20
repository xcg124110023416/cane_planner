#!/usr/bin/env python3
"""Optional real pedsim/navigation smoke check; run after sourcing both ROS workspaces.

python3 plan_manage/test/pedsim_navigation_smoke.py crowd_5
Add --repeat-goals to verify arrival, pose reset, idle heartbeats and a second goal.
Add --clock-jumps to inject realtime jumps into owned processes and check input loss.
Uses a free private master, sends the configured robot poses, checks all people
and force/prediction markers, writes /tmp evidence, and stops only its own round.
Not registered in catkin: the pinned pedsim overlay is optional.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import shlex
import socket
import subprocess
import sys
import tempfile
import time
import xmlrpc.client

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('scenario', nargs='?', default='crowd_2')
parser.add_argument('--rviz', action='store_true', help='Show the live round in RViz')
parser.add_argument('--edit-scene', action='store_true')
parser.add_argument('--repeat-goals', action='store_true')
parser.add_argument('--clock-jumps', action='store_true')
parser.add_argument('--pedestrian-mode', choices=['interactive', 'independent'], default='interactive')
parser.add_argument('--human-response', action='store_true')
parser.add_argument('--reaction-delay', type=float, default=.3)
parser.add_argument('--margin-cost', action='store_true')
parser.add_argument('--passing-mode', action='store_true')
parser.add_argument('--goal-offset-y', type=float, default=0., help='Offset the preset robot goal to exercise steering')
parser.add_argument('--astar-pedestrian-heat-weight', type=float, help='Override only the SANDO pedestrian heat weight')
parser.add_argument('--mpc-seed', type=int, default=0)
parser.add_argument('--corridor-comfort', type=float, default=.25)
parser.add_argument('--trial-dir', type=Path, help='Write a new directory with paired-trial evidence')
parser.add_argument('--capture-input', action='store_true', help='Save first bilateral and supported MPPI inputs')
parser.add_argument('--calibration-yaml', type=Path, help='Load a blank experiment scene before the goal and record its tracks')
parser.add_argument('--empty-reference', action='store_true', help='Clear pedestrians for a calibration reference')
args = parser.parse_args()
if args.empty_reference and not args.calibration_yaml:
    parser.error('empty-reference requires calibration-yaml')
if args.calibration_yaml and (not args.trial_dir or args.edit_scene or args.repeat_goals or args.clock_jumps or args.capture_input):
    parser.error('calibration requires trial-dir and a single unmodified round')
if args.capture_input and not (args.passing_mode and args.trial_dir):
    parser.error('capture-input requires passing-mode and trial-dir')
if args.trial_dir:
    args.trial_dir.mkdir(parents=True, exist_ok=False)
scenario = args.scenario
edit_scene = args.edit_scene
repeat_goals = args.repeat_goals
evidence_tag = 'repeat-goals' if repeat_goals else ('stage4-edited' if edit_scene else 'stage3')
if args.pedestrian_mode == 'independent': evidence_tag += '-independent'
if args.clock_jumps: evidence_tag += '-clock-jumps'
if args.human_response: evidence_tag += '-response-'+str(args.reaction_delay)
if args.margin_cost: evidence_tag += '-margin'
if args.passing_mode: evidence_tag += '-passing'
if args.goal_offset_y: evidence_tag += '-goal-y'+str(args.goal_offset_y)
package=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(package/'scripts'))
from export_pedsim_blank import load_blank_scene
scene=load_blank_scene(scenario, args.calibration_yaml)
if args.empty_reference:
    scene['pedestrians'] = []
expected_people=len(scene['pedestrians'])
with socket.socket() as sock:
    sock.bind(('127.0.0.1', 0)); port = sock.getsockname()[1]
os.environ['ROS_MASTER_URI'] = 'http://127.0.0.1:%d' % port
os.environ['ROS_HOSTNAME'] = '127.0.0.1'
if not args.rviz:
    os.environ['QT_QPA_PLATFORM'] = 'offscreen'
os.environ.pop('ROS_IP', None)
logpath = Path('/tmp/cane-pedsim-%s-%s.log' % (evidence_tag, scenario))
if args.trial_dir: logpath = args.trial_dir/'ros.log'
log = logpath.open('w')
round_env = os.environ.copy()
clock_test = tempfile.TemporaryDirectory(prefix='cane-pedsim-clock-test.') if args.clock_jumps else None
if clock_test:
    offset_file = Path(clock_test.name)/'offset_ns'
    offset_file.write_text('0')
    shim = Path(clock_test.name)/'wall_clock_offset.so'
    flags=shlex.split(subprocess.check_output(['pkg-config','--cflags','--libs','rostime'],text=True))
    subprocess.run(['c++','-shared','-fPIC','-std=c++14','-O2',str(package/'test/wall_clock_offset.cpp'),
                    '-ldl','-o',str(shim)]+flags,check=True)
    round_env['LD_PRELOAD'] = str(shim)
    round_env['CANE_TEST_WALL_OFFSET_FILE'] = str(offset_file)
    (Path(clock_test.name)/'sitecustomize.py').write_text((package/'test/clock_offset_sitecustomize.py').read_text())
    round_env['PYTHONPATH'] = clock_test.name+os.pathsep+round_env.get('PYTHONPATH','')
    def realtime_offset():
        return int(subprocess.check_output(['/usr/bin/python3','-c',
            'import time; print(time.time_ns()-time.monotonic_ns())'],env=round_env,text=True))
    baseline_offset = realtime_offset()
clock_changes = []
round_command = ['bash', str(package/'scripts/start_pedsim_navigation.sh'),
                            'start', '--world', 'blank', '--scenario', scenario, '--fresh-scene',
                            '--pedestrian-mode', args.pedestrian_mode, '--port', str(port)]
if args.astar_pedestrian_heat_weight is not None:
    round_command += ['--astar-pedestrian-heat-weight', str(args.astar_pedestrian_heat_weight)]
if not args.rviz: round_command.append('--no-rviz')
if args.human_response: round_command += ['--human-response', '--reaction-delay', str(args.reaction_delay)]
round_command += ['--mpc-seed', str(args.mpc_seed), '--corridor-comfort', str(args.corridor_comfort)]
if args.margin_cost: round_command += ['--margin-cost']
if args.passing_mode: round_command += ['--passing-mode']
process = subprocess.Popen(round_command,
                           stdout=log, stderr=subprocess.STDOUT, start_new_session=True, env=round_env)
try:
    from pedsim_round import TimeoutTransport
    master = xmlrpc.client.ServerProxy(os.environ['ROS_MASTER_URI'], transport=TimeoutTransport())
    deadline = time.monotonic()+25
    while time.monotonic() < deadline:
        if process.poll() is not None: raise RuntimeError('round exited; inspect '+str(logpath))
        try:
            if master.lookupNode('/stage3_check', '/kin_replan_node')[0] == 1: break
        except (OSError, xmlrpc.client.Error): pass
        time.sleep(.1)
    else: raise RuntimeError('round startup timed out')
    import rospy
    from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry, Path as NavPath
    from onboard_detector.msg import DynamicObstacles
    from pedsim_msgs.msg import AgentStates
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import String,Float64MultiArray
    from visualization_msgs.msg import MarkerArray
    from rosgraph_msgs.msg import Log
    rospy.init_node('cane_stage3_check', anonymous=True, disable_signals=True)
    odoms = []; agents = []; observations = []; statuses = []; paths = []; clouds = []; force_frames = []; timed_frames=[]; execution=[]; transactions=[]; guards=[]; arrivals=[]
    response_diagnostics=[];response_visuals=[]
    optimization_evidence=[]
    subscribers = [
        rospy.Subscriber('/rosout_agg', Log, lambda m: arrivals.append(m.msg) if '[MPC] Reached final goal' in m.msg else None, queue_size=20),
        rospy.Subscriber('/mpc/human_response_diagnostics',Float64MultiArray,lambda m:response_diagnostics.append(list(m.data)),queue_size=100),
        rospy.Subscriber('/mpc/human_response',MarkerArray,response_visuals.append,queue_size=100),
        rospy.Subscriber('/mpc/timed_collision',MarkerArray,timed_frames.append,queue_size=100),
        rospy.Subscriber('/mpc/execution_diagnostics',Float64MultiArray,lambda m: execution.append(list(m.data)),queue_size=100),
        rospy.Subscriber('/mpc/optimization_evidence', Float64MultiArray, optimization_evidence.append, queue_size=100),
        rospy.Subscriber('/mpc/transaction_diagnostics',Float64MultiArray,lambda m: transactions.append(list(m.data)),queue_size=100),
        rospy.Subscriber('/mpc/convex_corridor', MarkerArray, force_frames.append, queue_size=30),
        rospy.Subscriber('/sim_odom', Odometry, odoms.append, queue_size=100),
        rospy.Subscriber('/pedsim_simulator/simulated_agents', AgentStates, agents.append, queue_size=100),
        rospy.Subscriber('/onboard_detector/dynamic_obstacles_info', DynamicObstacles, observations.append, queue_size=100),
        rospy.Subscriber('/pedsim_single_bridge/status', String, lambda msg: statuses.append(msg.data), queue_size=10),
        rospy.Subscriber('/pedsim_simulator/guard_status', String, lambda msg: guards.append(msg.data), queue_size=10),
        rospy.Subscriber('/mpc/path', NavPath, lambda msg: paths.append(len(msg.poses)), queue_size=10),
        rospy.Subscriber('/simulation_generator/global_cloud', PointCloud2,
                         lambda msg: clouds.append((msg.width*msg.height, msg.header.frame_id)), queue_size=1)]
    if args.calibration_yaml:
        routes = []
        def record_route(msg):
            routes.append((rospy.Time.now().to_sec(), msg.header.stamp.to_sec(),
                           [[p.pose.position.x, p.pose.position.y] for p in msg.poses]))
        subscribers.append(rospy.Subscriber('/astar/path', NavPath, record_route, queue_size=20))
    recorder = None
    if args.trial_dir:
        from mppi_trial_record import TrialRecord
        recorder = TrialRecord(args.trial_dir, args.capture_input)
        assert recorder.config['mpc']['random_seed'] == args.mpc_seed
        assert recorder.config['mpc']['d_corridor_comfort'] == args.corridor_comfort
    startpub = rospy.Publisher('/initialpose', PoseWithCovarianceStamped, queue_size=1, latch=True)
    goalpub = rospy.Publisher('/move_base_simple/goal', PoseStamped, queue_size=1, latch=True)
    deadline = time.monotonic()+15
    while time.monotonic() < deadline:
        if startpub.get_num_connections() >= 2 and goalpub.get_num_connections() >= 2 and clouds: break
        time.sleep(.1)
    else: raise RuntimeError('planner subscribers or shared map not ready')
    start = PoseWithCovarianceStamped(); start.header.frame_id = 'world'; start.header.stamp = rospy.Time.now()
    start.pose.pose.position.x, start.pose.pose.position.y = scene['robot_start']; start.pose.pose.orientation.w = 1.
    startpub.publish(start)
    time.sleep(1.)
    if edit_scene or args.calibration_yaml:
        from cane_pedestrian import social_scene
        from plan_manage.msg import SocialSceneState
        from plan_manage.srv import ControlSocialScene, ControlSocialSceneRequest
        rospy.wait_for_service('/pedsim_scene/control', timeout=10.)
        state = rospy.wait_for_message('/pedsim_scene/state', SocialSceneState, timeout=5.)
        assert state.ready
        robot_before = odoms[-1].pose.pose.position
        edited = social_scene.from_startup(scene)
        if edit_scene:
            for config, expected in zip(edited['pedestrians'], scene['pedestrians']):
                config['desired_speed'] *= .85
                config['start'][1] += .2
                config['goal'][1] += .2
                expected['desired_max_speed'] = config['desired_speed']
        response = rospy.ServiceProxy('/pedsim_scene/control', ControlSocialScene)(
            ControlSocialSceneRequest(command='load',expected_revision=state.revision,
                                     scenario_yaml=social_scene.dumps(edited)))
        assert response.success, response.message
        time.sleep(.25)
        robot_after = odoms[-1].pose.pose.position
        assert math.hypot(robot_after.x-robot_before.x, robot_after.y-robot_before.y) < 1e-9, 'scene editing reset robot'
    goal = PoseStamped(); goal.header.frame_id = 'world'; goal.header.stamp = rospy.Time.now()
    goal.pose.position.x, goal.pose.position.y = scene['robot_goal']; goal.pose.orientation.w = 1.
    goal.pose.position.y += args.goal_offset_y
    goalpub.publish(goal)
    began = time.monotonic(); deadline = began+45.; reached = False
    next_clock_change = began+2.
    while time.monotonic() < deadline:
        if process.poll() is not None: raise RuntimeError('navigation round exited')
        if 'FAULT_RESTART_ROUND' in statuses:
            def max_gap(messages):
                stamps=[m.header.stamp.to_sec() for m in messages]
                return max((b-a for a,b in zip(stamps,stamps[1:])),default=0.)
            print(json.dumps(dict(fault=True,port=port,guards=guards,odom_max_gap=max_gap(odoms),
                                  agents_max_gap=max_gap(agents),observation_max_gap=max_gap(observations))),flush=True)
            raise RuntimeError('pedsim bridge fault')
        if args.clock_jumps and 'RUNNING' in statuses and len(clock_changes)<3 and time.monotonic()>=next_clock_change:
            offset = (1082000000,-800000000,0)[len(clock_changes)]
            replacement = offset_file.with_suffix('.new')
            replacement.write_text(str(offset)); replacement.replace(offset_file)
            measured = realtime_offset()-baseline_offset
            assert abs(measured-offset)<50000000, 'test did not inject the requested realtime jump'
            clock_changes.append(dict(offset_ns=offset,measured_ns=measured,ros_time=rospy.Time.now().to_sec()))
            print('Injected owned-process realtime offset:',offset,'ns',flush=True)
            next_clock_change = time.monotonic()+1.5
        if odoms:
            p = odoms[-1].pose.pose.position
            reached = math.hypot(p.x-goal.pose.position.x, p.y-goal.pose.position.y) < .2
            if (reached or (args.calibration_yaml and arrivals)) and time.monotonic()-began >= 9. and (not (repeat_goals or recorder) or arrivals): break
        time.sleep(.1)
    if args.calibration_yaml:
        # Wait for ground truth bracketing arrival. Do not extrapolate the last pedestrian pose.
        if recorder.arrivals:
            cutoff = recorder.arrivals[0]
            until = time.monotonic() + 1.
            while time.monotonic() < until:
                if all(stream and stream[-1].header.stamp.to_sec() >= cutoff
                       for stream in (agents, observations, odoms)):
                    break
                time.sleep(.01)
        stamp = goal.header.stamp.to_sec()
        batches = [b for b in agents if b.header.stamp.to_sec() >= stamp]
        inputs = [m for m in observations if m.header.stamp.to_sec() >= stamp]
        assert len(batches) >= 20 and len(inputs) >= 20 and 'RUNNING' in statuses
        assert all(m.num == expected_people for m in inputs)
        assert all(sum(a.type != 2 for a in b.agent_states) == expected_people for b in batches)
        assert clouds and all(n == 162120 and frame == 'world' for n, frame in clouds)
        recorder.save(goal, scene, odoms, batches, inputs, execution, transactions, optimization_evidence)
        (args.trial_dir/'routes.json').write_text(json.dumps(
            [row for row in routes if row[0] >= stamp], allow_nan=False))
        print('Calibration', scenario, 'people', expected_people, 'frames', len(inputs), 'arrival', recorder.arrivals)
        sys.exit(0)
    if recorder:
        recorder.save(goal, scene, odoms, agents, observations, execution, transactions, optimization_evidence)
    if repeat_goals:
        assert reached and arrivals, 'first navigation did not complete arrival'
        # Re-place the robot, then take two seconds to choose the next goal
        # while pedsim remains running, as an operator does in RViz.
        start.header.stamp = rospy.Time.now()
        start.pose.pose.position.y += .5
        startpub.publish(start)
        reset_at = rospy.Time.now()
        time.sleep(2.)
        assert 'FAULT_RESTART_ROUND' not in statuses, 'robot pose reset interrupted the live pedsim input heartbeat'
        held = [m for m in odoms if m.header.stamp > reset_at+rospy.Duration(.3)]
        assert len(held) >= 10, 'no stationary odometry while selecting the second goal'
        assert all(math.hypot(m.pose.pose.position.x-start.pose.pose.position.x,
                              m.pose.pose.position.y-start.pose.pose.position.y)<1e-8 for m in held), 'robot moved before the second goal'
        assert all(abs(m.twist.twist.linear.x)+abs(m.twist.twist.linear.y)<1e-9 for m in held)
        goal.header.stamp = rospy.Time.now();goal.pose.position.y += .5
        goalpub.publish(goal)
        deadline = time.monotonic()+45.;reached = False
        while time.monotonic()<deadline:
            assert process.poll() is None, 'second navigation round exited'
            assert 'FAULT_RESTART_ROUND' not in statuses, 'pedsim fault during second navigation'
            p = odoms[-1].pose.pose.position
            reached = math.hypot(p.x-goal.pose.position.x,p.y-goal.pose.position.y)<.2
            if reached and len(arrivals)>=2:break
            time.sleep(.1)
        assert reached and len(arrivals)>=2, 'second navigation did not complete arrival'
    people = [a for batch in agents for a in batch.agent_states if a.type != 2]
    observed_max_speeds=[0.]*expected_people
    for batch in agents:
        ordered=sorted((a for a in batch.agent_states if a.type!=2),key=lambda a:a.id)
        assert len(ordered)==expected_people, 'wrong simulator pedestrian count'
        for i,person in enumerate(ordered):
            speed=math.hypot(person.twist.linear.x,person.twist.linear.y)
            assert speed<=scene['pedestrians'][i]['desired_max_speed']+1e-6, 'per-person speed not applied'
            observed_max_speeds[i]=max(observed_max_speeds[i],speed)
    force_max = max((math.hypot(a.forces.social_force.x, a.forces.social_force.y) for a in people), default=0.)
    checked = 0
    namespaces = set()
    for frame in force_frames:
        arrows = {m.ns: m for m in frame.markers if m.action == 0 and m.type == 0 and m.id==expected_people-1}
        namespaces.update(m.ns for m in frame.markers if m.action == 0)
        if 'mpc_pedestrian_force' not in arrows: continue
        def vector(name):
            if name not in arrows: return (0., 0.)
            marker = arrows[name]
            assert len(marker.points) == 2 and marker.header.frame_id == 'world'
            assert 0. < marker.lifetime.to_sec() <= .3
            a, b = marker.points
            return (b.x-a.x, b.y-a.y)
        total=vector('mpc_pedestrian_force'); wall=vector('mpc_pedestrian_map_force'); robot=vector('mpc_pedestrian_robot_force');peer=vector('mpc_pedestrian_peer_force')
        assert math.hypot(total[0]-wall[0]-robot[0]-peer[0],total[1]-wall[1]-robot[1]-peer[1]) < 1e-9
        assert 'mpc_pedestrian_force_label' in {m.ns for m in frame.markers}
        checked += 1
    assert checked > 5, 'force component markers not exercised'
    assert 'mpc_pedestrian_velocity' in namespaces, 'observed velocity not displayed'
    all_hull_frames=sum({m.id for m in batch.markers if m.action==0 and m.ns=='mpc_pedestrian_used_hull'}==set(range(expected_people)) for batch in force_frames)
    all_timed_frames=sum({m.id%32 for m in batch.markers if m.action==0 and m.ns=='timed_pedestrian'}==set(range(expected_people)) for batch in timed_frames)
    assert all_hull_frames>5 and all_timed_frames>5,'not all pedestrians visualized'
    assert 'mpc_pedestrian_peer_force' in namespaces or expected_people==1,'peer force missing'
    def profile(values):
        values=sorted(values)
        return dict(count=len(values),p50_ms=round(values[len(values)//2]*1000,3),p95_ms=round(values[int(.95*(len(values)-1))]*1000,3),max_ms=round(max(values)*1000,3)) if values else {}
    p = odoms[-1].pose.pose.position if odoms else None
    response_report=None
    if args.human_response:
        assert response_diagnostics, 'missing actual response diagnostics'
        applied={}
        for row in response_diagnostics:
            assert len(row)==19 and row[0]==1 and all(math.isfinite(v) for v in row)
            if row[10]:
                assert row[11]-row[17]>=args.reaction_delay-1e-6, 'cue applied before the configured delay'
                applied[(row[17],row[10])]=row[12] # issue epoch disambiguates a goal reset
        assert len(applied)>5, 'delayed cues never reached the actual plant'
        assert any(len(m.points)==2 and m.id==0 for frame in response_visuals for m in frame.markers), 'desired heading arrow missing'
        assert any(len(m.points)==2 and m.id==1 for frame in response_visuals for m in frame.markers), 'actual heading arrow missing'
        response_report=dict(configured_delay=args.reaction_delay,applied_cues=len(applied),
            applied_delay_min=min(applied.values()),applied_delay_max=max(applied.values()),
            guard_interventions=max(row[16] for row in response_diagnostics),
            max_heading_disagreement=max(abs(math.atan2(math.sin(row[5]-row[13]),math.cos(row[5]-row[13]))) for row in response_diagnostics))
        if args.reaction_delay>0:
            assert any(row[14]>0 and row[6]==0 for row in response_diagnostics), 'initial cue was not queued'
            if args.goal_offset_y:
                assert response_report['max_heading_disagreement']>.05, 'steering delay never changed actual heading'
            first_issue=next(row[1] for row in response_diagnostics if row[4]==1)
            first_apply=next(row[11] for row in response_diagnostics if row[10]>0)
            pending_motion=[m for m in odoms if first_issue<=m.header.stamp.to_sec()<first_apply]
            assert pending_motion and max(math.hypot(m.pose.pose.position.x-start.pose.pose.position.x,
                m.pose.pose.position.y-start.pose.pose.position.y) for m in pending_motion)>.01, 'plant waited in place for a cue'
    else:
        assert not response_diagnostics, 'disabled response modified the ideal baseline'
    margin_enabled = rospy.get_param('/kin_replan_node/mpc/margin_cost_enable')
    assert margin_enabled == args.margin_cost
    passing_enabled = rospy.get_param('/kin_replan_node/mpc/passing_mode_enable')
    assert passing_enabled == args.passing_mode
    margins, passing_iterations = [], []
    weighted_checks = weighted_rejects = 0
    for msg in optimization_evidence:
        assert msg.layout.dim and len(msg.data) >= 14
        iterations = int(msg.data[3])
        weighted_checks += int(msg.data[6])
        weighted_rejects += int(msg.data[7])
        offset = 14 + 2*iterations
        label = msg.layout.dim[0].label
        if 'tail[min_sat_gap_m,sat_gap_observation_age_s]' in label:
            if msg.data[offset+1] >= 0.:
                margins.append(max(0., msg.data[offset]))
            offset += 2
        if 'passing[output_mode,' in label:
            assert len(msg.data) == offset+1+5*iterations
            for i in range(iterations):
                start_index = offset+1+5*i
                positive, negative, selected_mode, weighted, ess = msg.data[start_index:start_index+5]
                assert (selected_mode != 0) == (min(positive, negative) >= 3)
                assert 0 <= ess <= weighted + 1e-8
                passing_iterations.append((selected_mode, weighted, ess, positive, negative))
    if args.margin_cost:
        assert margins, 'selected trajectory reported no SAT gap diagnostics'
    if args.passing_mode:
        assert passing_iterations, 'passing-mode diagnostics were not published'
    grouped_iterations = [row for row in passing_iterations if row[0] != 0]
    report = dict(pedestrian_mode=args.pedestrian_mode,edited_scene=edit_scene,repeat_goals=repeat_goals,completed_goals=len(arrivals),expected_people=expected_people,observed_max_speeds=observed_max_speeds,all_hull_frames=all_hull_frames,all_timed_frames=all_timed_frames,execution_seconds=profile([v[7] for v in execution]),transaction_seconds=profile([v[18] for v in transactions if len(v)>18]),mppi_seconds=profile([v[16] for v in transactions if len(v)>16 and math.isfinite(v[16])]),force_frames_checked=checked, marker_namespaces=sorted(namespaces),scenario=scenario, port=port, log=str(logpath), reached=reached,
                  human_response=response_report, margin_cost_enabled=margin_enabled,
                  min_sampled_sat_gap=min(margins, default=None),
                  passing_mode_enabled=passing_enabled, passing_iterations=len(passing_iterations),
                  grouped_iterations=len(grouped_iterations),
                  sparse_bilateral_iterations=sum(0 < min(row[3], row[4]) < 3 for row in passing_iterations),
                  single_nonzero_iterations=sum(row[1] == 1 for row in passing_iterations),
                  grouped_weighted_samples=[int(row[1]) for row in grouped_iterations],
                  grouped_effective_samples=[round(row[2], 3) for row in grouped_iterations],
                  weighted_checks=weighted_checks, weighted_rejects=weighted_rejects,
                  elapsed=round(time.monotonic()-began, 3), robot_final=[p.x, p.y] if p else None,
                  agent_frames=len(agents), observation_frames=len(observations), statuses=statuses,
                  path_max_points=max(paths, default=0), cloud_counts=sorted(set(clouds)),
                  planner_map=rospy.get_param('/kin_replan_node/Collision/static_map_pcd'),
                  max_social_force=force_max,
                  pedestrian_first=[people[0].pose.position.x, people[0].pose.position.y] if people else None,
                  pedestrian_last=[people[-1].pose.position.x, people[-1].pose.position.y] if people else None)
    reportpath = Path('/tmp/cane-pedsim-%s-%s.json' % (evidence_tag, scenario))
    if recorder:
        reportpath = args.trial_dir/'report.json'
        report.update(mpc_seed=args.mpc_seed, config_sha256=recorder.config_hash)
    reportpath.write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report, indent=2), flush=True)
    assert reached, 'robot did not reach the requested goal'
    assert len(observations) >= 20 and people and all(m.num == expected_people for m in observations), 'multi-pedestrian data missing'
    assert 'RUNNING' in statuses, 'social simulation did not run'
    if expected_people > 1 or args.pedestrian_mode == 'interactive':
        assert force_max > 0., 'social interaction missing'
    assert clouds and all(count == 162120 and frame == 'world' for count, frame in clouds), 'wrong simulation map'
    assert report['planner_map'].endswith('/world.pcd'), 'wrong planner map'
    assert max(paths, default=0) > 10, 'local trajectory was not published'
    if args.clock_jumps:
        assert len(clock_changes)==3 and rospy.get_param('/use_sim_time'), 'owned round is missing the stable simulation clock'
        # Resolve and verify only children belonging to this private test round.
        def owned_node_pid(name):
            uri=master.lookupNode('/clock_test',name)[2]
            pid=xmlrpc.client.ServerProxy(uri,transport=TimeoutTransport()).getPid('/clock_test')[2]
            ancestor=pid
            while ancestor!=process.pid and ancestor>1:
                stat=Path('/proc/%d/stat'%ancestor).read_text()
                ancestor=int(stat[stat.rindex(')')+2:].split()[1])
            assert ancestor==process.pid, 'refusing to signal a node outside the owned test round'
            return pid
        planner_pid=owned_node_pid('/kin_replan_node')
        try:
            os.kill(planner_pid,signal.SIGSTOP)
            deadline=time.monotonic()+3.
            while time.monotonic()<deadline and 'FAULT_RESTART_ROUND' not in statuses:time.sleep(.05)
            assert 'FAULT_RESTART_ROUND' in statuses, 'stable clock hid actual robot input loss'
            deadline=time.monotonic()+2.
            while time.monotonic()<deadline and not any('LATCHED_TF_STALE' in g for g in guards):time.sleep(.05)
            assert any('LATCHED_TF_STALE' in g for g in guards), 'upstream TF loss guard did not latch'
            time.sleep(.2);count=len(observations);time.sleep(.6)
            assert len(observations)==count, 'faulted bridge emitted fallback observations'
        finally:
            os.kill(planner_pid,signal.SIGCONT)
        clock_pid=owned_node_pid('/pedsim_monotonic_clock')
        os.kill(clock_pid,signal.SIGTERM)
        process.wait(timeout=10.)
        assert process.returncode!=0, 'clock death did not fail the owned round'
        report.update(clock_changes=clock_changes,input_loss_latched=True,clock_death_ends_round=True)
        reportpath.write_text(json.dumps(report,indent=2)+'\n')
        print('Clock jump, real input-loss and clock-death checks passed',flush=True)
finally:
    if 'rospy' in locals(): rospy.signal_shutdown('stage3 test finished')
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try: process.wait(timeout=20)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM); process.wait(timeout=10)
    log.close()
    if clock_test: clock_test.cleanup()
