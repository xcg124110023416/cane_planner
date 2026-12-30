#!/usr/bin/env python3
"""Convert measured heading and a revocable first-step cue to STM32 frames."""
import math
import struct
import threading
import time

import rospy
import serial
from geometry_msgs.msg import PoseArray, PoseStamped
from std_msgs.msg import Bool, Int16


def heading(pose):
    q = pose.orientation
    norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w
    if not math.isfinite(norm) or abs(norm - 1.) > .01:
        return None
    return math.atan2(2*(q.w*q.z + q.x*q.y), norm - 2*(q.y*q.y + q.z*q.z))


def wire_angle(target, measured):
    delta = target - measured
    degrees = math.degrees(math.atan2(math.sin(delta), math.cos(delta)))
    # Remove round-off at exact integer degrees before truncating toward zero.
    return int(max(-45., min(45., round(-degrees, 9))))


def frame(angle):
    return struct.pack('>BBh', 0x43, 0x01, angle)


class Guidance:
    def __init__(self):
        self.lock = threading.Lock()
        self.pose = self.cue = None

    def receive(self, msg):
        with self.lock:
            is_cue = isinstance(msg, PoseArray)
            pose = (msg.poses[0] if len(msg.poses) == 1 else None) if is_cue else msg.pose
            yaw = heading(pose) if pose is not None and msg.header.frame_id == 'world' else None
            record = (msg.header.stamp.to_sec(), time.monotonic(), yaw) if yaw is not None else None
            if is_cue:
                self.cue = record
            else:
                self.pose = record

    def command(self):
        with self.lock:
            now, wall = rospy.get_time(), time.monotonic()
            for sample, limit in ((self.pose, .5), (self.cue, .3)):
                if (sample is None or sample[0] <= 0 or not 0 <= now - sample[0] < limit
                        or wall - sample[1] >= limit):
                    self.cue = None
                    return 0, True
            return wire_angle(self.cue[2], self.pose[2]), False


def main():
    rospy.init_node('heading_bridge')
    state = Guidance()
    angle = rospy.Publisher('/cane/angle_deg', Int16, queue_size=1)
    hold = rospy.Publisher('/cane/hold', Bool, queue_size=1)
    rospy.Subscriber('/cane/measured_pose', PoseStamped, state.receive, queue_size=1)
    rospy.Subscriber('/cane/heading_cue', PoseArray, state.receive, queue_size=1)
    port = rospy.get_param('~port', '')
    device = serial.Serial(port, 115200, write_timeout=.05, exclusive=True) if port else None
    if not device:
        rospy.loginfo('Guidance preview only, serial disabled')
    try:
        # A paused ROS clock must not prevent the command watchdog from running.
        while not rospy.is_shutdown():
            error, stopped = state.command()
            if device:
                if device.write(frame(error)) != 4:
                    raise serial.SerialException('incomplete steering frame')
            angle.publish(error)
            hold.publish(stopped)
            time.sleep(.05)
    finally:
        if device:
            try:
                device.write(frame(0))
            except serial.SerialException as exc:
                rospy.logerr("Cannot deliver neutral frame on shutdown: %s", exc)
            finally:
                device.close()


if __name__ == '__main__':
    main()
