"""Record pedsim ground truth and optional support-boundary inputs for paired MPPI trials."""
from collections import Counter
import hashlib
import json
import math

import rospy
import yaml
from rosgraph_msgs.msg import Log
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from plan_manage.msg import MppiReplayInput


class TrialRecord:
    def __init__(self, directory, capture):
        self.directory = directory
        self.snapshots = {}
        self.stops = []
        self.arrivals = []
        self.occupied = None
        self.corridor_status = []
        params = rospy.get_param('/kin_replan_node')
        map_params = params['sdf_map']
        projection = params['Collision']
        self.resolution = map_params['resolution']
        self.map_origin = (-map_params['map_size_x'] / 2, -map_params['map_size_y'] / 2)
        self.wall_height = (projection['static_map_min_height'], projection['static_map_max_height'])
        self.min_points_per_cell = projection['static_map_min_points_per_cell']
        if projection['use_static_global_map']:
            map_topic, map_callback = '/sdf_map/static_global_occupied', self.grid
        else:
            map_topic, map_callback = '/simulation_generator/global_cloud', self.scene_cloud
        self.subs = [
            rospy.Subscriber('/mpc/stop_reason', String, lambda m:
                             self.stops.append((rospy.Time.now().to_sec(), m.data)), queue_size=100),
            rospy.Subscriber('/rosout_agg', Log, self.arrival, queue_size=40),
            rospy.Subscriber(map_topic, PointCloud2, map_callback, queue_size=1),
            rospy.Subscriber('/mpc/convex_corridor_debug', String, lambda m:
                             self.corridor_status.append((rospy.Time.now().to_sec(), m.data)), queue_size=100)]
        if capture:
            self.subs.append(rospy.Subscriber('/mpc/replay_input', MppiReplayInput, self.snapshot, queue_size=20))
        self.config = {key: params[key] for key in ('mpc', 'lfpc', 'human_cane') if key in params}
        config = yaml.safe_dump(self.config, sort_keys=True).encode()
        self.config_hash = hashlib.sha256(config).hexdigest()
        (directory/'config.yaml').write_bytes(config)
        (directory/'planner.yaml').write_text(yaml.safe_dump(params, sort_keys=True))

    def arrival(self, message):
        if ('[MPC] Reached final goal' in message.msg or
                'Reach the destination' in message.msg):
            self.arrivals.append(message.header.stamp.to_sec())

    def grid(self, message):
        if message.header.frame_id == 'world':
            self.occupied = list(point_cloud2.read_points(message, ('x','y'), skip_nans=True))

    def scene_cloud(self, message):
        if self.occupied or message.header.frame_id != 'world':
            return
        # Evaluate contact against physical walls across the scene, independent
        # of the planner's current window and inflated safety boundary.
        ox, oy = self.map_origin
        res = self.resolution
        z_min, z_max = self.wall_height
        cells = Counter((math.floor((x - ox) / res), math.floor((y - oy) / res))
                        for x, y, z in point_cloud2.read_points(message, ('x', 'y', 'z'), skip_nans=True)
                        if z_min <= z <= z_max)
        self.occupied = [(ox + (x + .5) * res, oy + (y + .5) * res)
                         for (x, y), count in sorted(cells.items()) if count >= self.min_points_per_cell]

    def snapshot(self, msg):
        for label, threshold in [('first_bilateral', 1), ('first_supported', 3)]:
            if min(msg.positive, msg.negative) >= threshold:
                self.snapshots.setdefault(label, msg)

    def save(self, goal, scene, odoms, agents, observations, execution, transactions, evidence):
        for label, msg in self.snapshots.items():
            with (self.directory/(label+'.rosbin')).open('wb') as handle:
                msg.serialize(handle)
        def robot(m):
            p = m.pose.pose
            q = p.orientation
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            return [m.header.stamp.to_sec(), p.position.x, p.position.y, yaw]
        people = {}
        for batch in agents:
            for a in batch.agent_states:
                if a.type != 2:
                    people.setdefault(a.id, []).append([batch.header.stamp.to_sec(), a.pose.position.x, a.pose.position.y])
        sizes = sorted({(s.x, s.y) for m in observations for s in m.size})
        assert self.occupied and odoms
        if scene["pedestrians"]:
            assert len(sizes) == 1 and people
        else:
            assert not people and not sizes
        # JSON null denotes unavailable ROS diagnostics.
        def finite(rows):
            return [[v if math.isfinite(v) else None for v in row] for row in rows]
        trace = dict(goal=goal.header.stamp.to_sec(), arrival=self.arrivals, scene=scene,
                     config_sha256=self.config_hash, robot=list(map(robot, odoms)), pedestrians=people,
                     pedestrian_size=sizes[0] if sizes else None, stop_reasons=self.stops, corridor_status=self.corridor_status,
                     resolution=self.resolution, occupied=self.occupied,
                     execution=finite(execution), transactions=finite(transactions),
                     optimization=finite([m.data for m in evidence]))
        (self.directory/'trace.json').write_text(json.dumps(trace, allow_nan=False))
