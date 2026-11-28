#!/usr/bin/env python3
"""Audit and replay the distinct captured inputs in a stage 3 batch under a private master."""
import argparse
import os
from pathlib import Path
import socket
import subprocess
import sys

import yaml
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('batch', type=Path)
parser.add_argument('--worker', action='store_true', help=argparse.SUPPRESS)
args = parser.parse_args()
if args.worker:
    import rospy
    rospy.init_node('replay_batch_loader')
    for directory in sorted(args.batch.glob('capture_*/config.yaml')):
        rospy.set_param('/mppi_snapshot_replay', yaml.safe_load(directory.read_text()))
        for snapshot in sorted(directory.parent.glob('*.rosbin')):
            subprocess.run(['rosrun', 'plan_manage', 'mppi_snapshot_replay', str(snapshot),
                            str(snapshot.with_suffix('.csv'))], check=True)
else:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
    from pedsim_round import run_owned
    with socket.socket() as sock:
        sock.bind(('127.0.0.1',0))
        port = sock.getsockname()[1]
    os.environ.update(ROS_MASTER_URI=f'http://127.0.0.1:{port}', ROS_HOSTNAME='127.0.0.1')
    os.environ.pop('ROS_IP', None)
    sys.exit(run_owned(port, lambda: None, lambda _: [sys.executable, __file__, str(args.batch), '--worker']))
