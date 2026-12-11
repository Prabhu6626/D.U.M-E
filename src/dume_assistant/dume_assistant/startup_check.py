"""Observe the stopped workshop graph on Ubuntu before the first controller reset."""
import argparse
import json
import math
import os
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

import rclpy
from controller_manager_msgs.srv import ListControllers
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rclpy.utilities import remove_ros_args
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from .common import config, nanos
from .safety import ACTUATORS


class StartupCheck(Node):
    def __init__(self):
        super().__init__('dume_startup_check')
        spec = config('dume_assistant', 'robot.json')
        self.joints = set(spec['limits'])
        self.clock_ns = None
        self.clock_advanced_at = None
        self.joint_feedback = None
        self.safety_status = None
        self.authority = None
        self.controllers = None
        self.query = None
        self.query_started = -math.inf
        self.query_error = 'waiting for controller manager'
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.listing = self.create_client(ListControllers, '/controller_manager/list_controllers')
        self.create_subscription(Clock, '/clock', self.on_clock, qos_profile_sensor_data)
        self.create_subscription(JointState, '/joint_states', self.on_joints, qos_profile_sensor_data)
        self.create_subscription(String, '/dume/authority', self.on_authority, 1)
        self.create_subscription(String, '/dume/safety_status', self.on_status, 1)

    def on_clock(self, msg):
        stamp = nanos(msg.clock)
        if self.clock_ns is not None:
            if stamp > self.clock_ns:
                self.clock_advanced_at = time.monotonic()
            elif stamp < self.clock_ns:
                self.clock_advanced_at = None
                self.joint_feedback = None
                # The live listener owns the static transforms. Dynamic
                # stamps are checked against the new clock in frame_result().
        self.clock_ns = stamp

    def on_joints(self, msg):
        self.joint_feedback = (time.monotonic(), msg)

    def on_authority(self, msg):
        self.authority = (time.monotonic(), msg.data)

    def on_status(self, msg):
        self.safety_status = (time.monotonic(), msg.data)

    def poll_controllers(self, now):
        if self.query is not None:
            if self.query.done():
                try:
                    controllers = self.query.result().controller
                    self.controllers = (self.query_started, {c.name: c for c in controllers})
                    self.query_error = ''
                except Exception as exc:
                    self.controllers = None
                    self.query_error = str(exc)
                self.query = None
            elif now - self.query_started > 1.5:
                self.listing.remove_pending_request(self.query)
                self.query = None
                self.controllers = None
                self.query_error = 'controller list timed out'
        if self.query is None and self.listing.service_is_ready() and now - self.query_started >= .5:
            self.query_started = now
            self.query = self.listing.call_async(ListControllers.Request())

    def joint_result(self, now):
        if self.joint_feedback is None:
            return False, 'waiting for joint feedback'
        received, msg = self.joint_feedback
        stamp = nanos(msg.header.stamp)
        age = (self.clock_ns - stamp) / 1e9 if self.clock_ns is not None else None
        valid = {j for j, p, v in zip(msg.name, msg.position, msg.velocity)
                 if math.isfinite(p) and math.isfinite(v)}
        missing = sorted(self.joints - valid)
        aligned = len(msg.position) == len(msg.velocity) == len(msg.name) == len(set(msg.name))
        recent = now - received <= .4 and age is not None and -.02 <= age <= .30
        return aligned and recent and not missing, {
            'stamp_ns': stamp, 'simulation_age_s': age, 'wall_age_s': round(now - received, 3),
            'finite_required_joints': len(self.joints & valid), 'missing_or_nonfinite': missing,
            'aligned_arrays_and_unique_names': aligned,
        }

    def controller_result(self, now):
        if self.controllers is None:
            return False, self.query_error
        start, controllers = self.controllers
        expected = dict.fromkeys(ACTUATORS, 'inactive')
        expected['joint_state_broadcaster'] = 'active'
        states = {name: controllers[name].state if name in controllers else 'absent' for name in expected}
        claims = {name: list(controllers[name].claimed_interfaces)
                  for name in ACTUATORS if name in controllers and controllers[name].claimed_interfaces}
        return states == expected and not claims and now - start <= 1.2, {
            'states': states, 'actuator_claims': claims, 'query_age_s': round(now - start, 3),
        }

    def frame_result(self):
        # The base controller owns odom and is deliberately inactive in this profile.
        frames = ('laser_link', 'tool0', 'camera_optical_frame', 'thumb_distal', 'index_distal',
                  'middle_distal', 'ring_distal', 'little_distal')
        issues = {}
        for frame in frames:
            try:
                msg = self.tf.lookup_transform('base_footprint', frame, Time())
            except TransformException:
                issues[frame] = 'transform unavailable'
                continue
            t, q = msg.transform.translation, msg.transform.rotation
            if not all(math.isfinite(v) for v in (t.x, t.y, t.z)) or not math.isclose(
                    math.hypot(q.x, q.y, q.z, q.w), 1., abs_tol=.001):
                issues[frame] = 'invalid rigid transform'
            elif frame != 'laser_link':
                stamp = nanos(msg.header.stamp)
                if self.clock_ns is None or not -20_000_000 <= self.clock_ns - stamp <= 500_000_000:
                    issues[frame] = 'stale or future dynamic transform'
        return not issues, {'root': 'base_footprint', 'frames': frames, 'issues': issues}

    def snapshot(self, now):
        def recent(sample):
            return sample is not None and now - sample[0] <= .4
        safety = self.safety_status[1] if self.safety_status else ''
        authority = self.authority[1] if self.authority else ''
        clock_age = now - self.clock_advanced_at if self.clock_advanced_at is not None else None
        observations = {
            'clock': (clock_age is not None and clock_age <= .4,
                      {'stamp_ns': self.clock_ns, 'seconds_since_advance': clock_age}),
            'joint_feedback': self.joint_result(now),
            'controller_manager': self.controller_result(now),
            'stop_acknowledged': (recent(self.safety_status) and safety.startswith('EMERGENCY_STOP ')
                                  and safety.endswith(', controllers inactive'), safety),
            'supervisor_idle': (recent(self.authority) and authority == 'IDLE', authority),
            'robot_tf': self.frame_result(),
        }
        return {key: {'ok': ok, 'observed': detail} for key, (ok, detail) in observations.items()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--timeout', type=float, default=30., metavar='SECONDS')
    parser.add_argument('--report', type=Path, help='save the JSON evidence to a new file')
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('--timeout must be finite and positive')

    rclpy.init()
    node = StartupCheck()
    start = time.monotonic()
    checks = {}
    next_check = start
    result = 'TIMEOUT'
    try:
        while rclpy.ok() and time.monotonic() - start < args.timeout:
            rclpy.spin_once(node, timeout_sec=.05)
            now = time.monotonic()
            if now < next_check:
                continue
            next_check = now + .10
            node.poll_controllers(now)
            checks = node.snapshot(now)
            if all(check['ok'] for check in checks.values()):
                result = 'PASS'
                break
    except KeyboardInterrupt:
        result = 'INTERRUPTED'
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

    evidence = {'scope': 'stopped_startup_graph', 'result': result, 'checks': checks,
                'utc': datetime.now(timezone.utc).isoformat(), 'ros_distro': os.getenv('ROS_DISTRO'),
                'duration_wall_s': round(time.monotonic() - start, 3)}
    output = json.dumps(evidence, indent=2, allow_nan=False)
    print(output)
    if args.report:
        with args.report.open('x', encoding='utf-8') as file:
            file.write(output + '\n')
    return 0 if result == 'PASS' else 1
