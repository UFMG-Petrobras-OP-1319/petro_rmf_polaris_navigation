"""Closed-loop test of the real avoidance chain against avoidance_sim.py.

Launches avoidance_sim.launch.py (simulator + closest_obstacle_detector +
vector_field_controller + follower_control with the Scout hardware profile) in
an isolated, localhost-only DDS domain and checks the outcome from
/navigation_status and the body clearance the simulator reports.
Needs the installed package (source install/setup.bash); about two minutes.
"""
import os
import random
import signal
import subprocess
import time

import pytest

try:
    from ament_index_python.packages import get_package_share_directory
    get_package_share_directory('polaris_control')
    HAVE_PACKAGE = True
except Exception:  # noqa: BLE001 - not installed / not sourced
    HAVE_PACKAGE = False

pytestmark = pytest.mark.skipif(not HAVE_PACKAGE, reason='polaris_control is not installed')


def _run(log_dir, world, done_status, timeout_s, extra=()):
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import Float64, String

    domain = random.randint(150, 229)
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    log = open(log_dir / f'avoidance_sim_{world}.log', 'w')
    proc = subprocess.Popen(
        ['ros2', 'launch', 'polaris_control', 'avoidance_sim.launch.py', f'world:={world}', *extra],
        env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    statuses, clearance = [], []
    os.environ['ROS_DOMAIN_ID'] = str(domain)
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    rclpy.init()
    node = rclpy.create_node('closed_loop_test')
    try:
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(String, 'navigation_status',
                                 lambda m: statuses.append(m.data), latched)
        node.create_subscription(Float64, 'sim/clearance', lambda m: clearance.append(m.data), 10)
        end = time.time() + timeout_s
        while time.time() < end and done_status not in statuses and proc.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.1)
        # Keep watching briefly: the robot must stay put / clear after the outcome.
        settle = time.time() + 3.0
        while time.time() < settle:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()
        os.killpg(proc.pid, signal.SIGINT)
        try:
            proc.wait(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
            proc.wait()
        log.close()
    return statuses, clearance


def test_course_reaches_goal_without_contact(tmp_path):
    statuses, clearance = _run(tmp_path, 'course', 'GOAL_REACHED', 150.0)
    assert 'AVOIDING' in statuses, statuses
    assert 'BLOCKED' not in statuses, statuses
    assert 'GOAL_REACHED' in statuses, statuses
    assert clearance and min(clearance) > 0.05, min(clearance or [None])


def test_impassable_corridor_reports_blocked_without_contact(tmp_path):
    statuses, clearance = _run(tmp_path, 'corridor_blocked', 'BLOCKED', 120.0, ['blocked_timeout:=10.0'])
    assert 'BLOCKED' in statuses, statuses
    assert 'GOAL_REACHED' not in statuses, statuses
    assert clearance and min(clearance) > 0.0, min(clearance or [None])
