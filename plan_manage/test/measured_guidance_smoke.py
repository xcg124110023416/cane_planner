#!/usr/bin/env python3
"""Run the hardware ROS graph against a private master and a pseudo-terminal."""
import math
import os
import pty
import signal
import socket
import struct
import subprocess
import tempfile
import time
import xmlrpc.client
from contextlib import contextmanager


@contextmanager
def child(*args):
    process = subprocess.Popen(args, start_new_session=True)
    try:
        yield process
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=12)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()


def exercise(master):
    import rospy
    import tf2_ros
    from geometry_msgs.msg import PoseArray, PoseStamped, TransformStamped, Vector3
    from nav_msgs.msg import Odometry
    from onboard_detector.msg import DynamicObstacles
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs.point_cloud2 import create_cloud_xyz32
    from std_msgs.msg import Header, Bool

    rospy.init_node('measured_guidance_test', disable_signals=True)
    tf = tf2_ros.StaticTransformBroadcaster()
    transforms = []
    for parent, name in [('world', 'camera_init'), ('body', 'cane_base')]:
        t = TransformStamped()
        t.header.frame_id, t.child_frame_id = parent, name
        t.transform.rotation.w = 1.
        transforms.append(t)
    tf.sendTransform(transforms)
    odom = rospy.Publisher('/Odometry', Odometry, queue_size=1)
    cloud = rospy.Publisher('/cloud_registered', PointCloud2, queue_size=1)
    people = rospy.Publisher('/onboard_detector/dynamic_obstacles_info', DynamicObstacles, queue_size=1)
    goal = rospy.Publisher('/move_base_simple/goal', PoseStamped, queue_size=1)
    cues, holds, simulated = [], [], []
    rospy.Subscriber('/cane/heading_cue', PoseArray, cues.append)
    rospy.Subscriber('/cane/hold', Bool, lambda msg: holds.append(msg.data))
    rospy.Subscriber('/sim_odom', Odometry, simulated.append)
    points = [(i/10., y, .25) for i in range(-40, 51) for y in (-3., 3.)]
    pending = bytearray()

    def feed(seconds, x=0., y=0., yaw=0., missing='', obstacle=False):
        until = time.monotonic() + seconds
        frames = []
        while time.monotonic() < until:
            stamp = rospy.Time.now()
            o = Odometry(header=Header(stamp=stamp, frame_id='camera_init'), child_frame_id='body')
            o.pose.pose.position.x, o.pose.pose.position.y = x, y
            o.pose.pose.orientation.z = math.sin(yaw/2)
            o.pose.pose.orientation.w = math.cos(yaw/2)
            if missing == 'tf':
                o.child_frame_id = 'unavailable_body'
            if missing != 'odom':
                odom.publish(o)
            if missing != 'cloud':
                cloud.publish(create_cloud_xyz32(o.header, points))
            if missing != 'people':
                p = DynamicObstacles(header=Header(stamp=stamp, frame_id='world'))
                if obstacle:
                    p.num = 1
                    p.position = [Vector3(x+.2, y, .8)]
                    p.velocity = [Vector3(0., .1, 0.)]
                    p.size = [Vector3(.5, .5, 1.7)]
                people.publish(p)
            time.sleep(.05)
            try:
                pending.extend(os.read(master, 8192))
            except BlockingIOError:
                pass
            while len(pending) >= 4:
                header, cmd, value = struct.unpack('>BBh', pending[:4])
                del pending[:4]
                assert (header, cmd) == (0x43, 1) and abs(value) <= 45
                frames.append(value)
        if seconds > .1:
            print('phase', x, y, yaw, missing, obstacle, 'serial', frames[-8:], 'hold', holds[-4:], flush=True)
        return frames

    def stopped(values):
        assert len(values) >= 4 and values[-4:] == [0]*4 and holds[-3:] == [True]*3

    stopped(feed(2.))
    assert goal.get_num_connections()
    target = PoseStamped(header=Header(stamp=rospy.Time.now(), frame_id='world'))
    target.pose.position.x, target.pose.position.y = 3., 1.5
    target.pose.orientation.w = 1.
    goal.publish(target)
    stationary = feed(3.)
    assert any(a < 0 for a in stationary[-10:]), 'no left cue'
    roots = [c.poses[0].position for c in cues if c.poses]
    assert len(roots) >= 5 and all(abs(r.x)+abs(r.y) < 1e-6 for r in roots)
    assert any(a > 0 for a in feed(1., yaw=1.1)[-8:]), 'no right correction'
    for missing in ('odom', 'cloud', 'people', 'tf'):
        stopped(feed(1.25, missing=missing))
        assert any(feed(1.6)[-10:]), 'no recovery after ' + missing
    stopped(feed(1.3, obstacle=True))
    assert any(feed(1.6)[-10:])
    feed(.8, x=.3)
    feed(.8, x=.4)
    assert any(c.poses and abs(c.poses[0].position.x-.4) < .001 for c in cues)
    # Kinematic test walker. Only the decoded serial angle changes yaw.
    x, y, yaw = .4, 0., 0.
    deadline = time.monotonic() + 12.
    while math.hypot(3.-x, 1.5-y) >= .25 and time.monotonic() < deadline:
        values = feed(.09, x=x, y=y, yaw=yaw)
        if values and not holds[-1]:
            yaw -= math.radians(max(-6., min(6., values[-1])))
            x += .075*math.cos(yaw)
            y += .075*math.sin(yaw)
    assert math.hypot(3.-x, 1.5-y) < .25, (x, y, yaw)
    stopped(feed(1., x=x, y=y, yaw=yaw))
    assert not simulated
    print('PASS measured guidance', flush=True)


def main():
    def terminate(signum, _frame):
        raise SystemExit(128 + signum)

    signal.signal(signal.SIGTERM, terminate)
    with socket.socket() as s:
        s.bind(('127.0.0.1', 0))
        port = s.getsockname()[1]
    uri = 'http://127.0.0.1:%d' % port
    with tempfile.TemporaryDirectory() as tmp:
        os.environ.update(ROS_MASTER_URI=uri, ROS_IP='127.0.0.1', ROS_HOME=tmp)
        os.environ.pop('ROS_HOSTNAME', None)
        with child('roscore', '-p', str(port)) as core:
            for _ in range(100):
                try:
                    pid = xmlrpc.client.ServerProxy(uri).getPid('/test')[2]
                    with open('/proc/%d/stat' % pid) as stat:
                        if int(stat.read().split()[3]) != core.pid:
                            raise RuntimeError('unexpected ROS master owner')
                    break
                except OSError:
                    time.sleep(.1)
            else:
                raise RuntimeError('private ROS master did not start')
            master, slave = pty.openpty()
            os.set_blocking(master, False)
            try:
                with child('roslaunch', 'plan_manage', 'kin_replan.launch', 'planner:=3',
                           'start_sensors:=false', 'use_pedestrians:=true',
                           'heading_port:=' + os.ttyname(slave)):
                    exercise(master)
            finally:
                os.close(master)
                os.close(slave)


if __name__ == '__main__':
    main()
