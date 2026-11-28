#!/usr/bin/env python3
# catch goal node - turns the intercept point into joint angles
# picks a cup tilt that faces the incoming ball, moveit IK checks it,
# publishes the 6 joint angles on /intercept/joint_goal (stamp = when the ball gets there)

import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from moveit_msgs.srv import GetPositionIK
from moveit_msgs.msg import MoveItErrorCodes

G = np.array([0.0, 0.0, -9.81])

# arm sizes (m)
SHOULDER_Z = 0.11
UPPER = 0.20
LOWER = 0.20
TOOL = 0.165 # wrist pitch joint to cup center
LIMITS = {'s': (-1.885, 1.990), 'e': (-0.576, 2.618), 'w': (-1.745, 2.147)}
MARGIN = 0.02


def cup_ik(p, phi):
    # cup tilted phi from straight up, roll/yaw stay 0
    # pitch joints all turn about y so shoulder + elbow + wrist = phi
    yaw = math.atan2(p[1], p[0])
    r = math.hypot(p[0], p[1])
    rw = r - TOOL * math.sin(phi)
    zw = p[2] - TOOL * math.cos(phi) - SHOULDER_Z
    c = (rw * rw + zw * zw - UPPER * UPPER - LOWER * LOWER) / (2.0 * UPPER * LOWER)
    if abs(c) > 1.0:
        return None # out of reach
    e = math.acos(c)
    s = math.atan2(rw, zw) - math.atan2(LOWER * math.sin(e), UPPER + LOWER * math.cos(e))
    w = phi - s - e
    for val, key in ((s, 's'), (e, 'e'), (w, 'w')):
        lo, hi = LIMITS[key]
        if val < lo + MARGIN or val > hi - MARGIN:
            return None
    return [yaw, s, e, w, 0.0, 0.0]


def cup_quat(yaw, phi):
    # yaw about z then tilt about y
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    cp, sp = math.cos(phi / 2.0), math.sin(phi / 2.0)
    return (-sy * sp, cy * sp, sy * cp, cy * cp) # x, y, z, w


class CatchGoalNode(Node):
    def __init__(self):
        super().__init__('catch_goal_node')

        self.declare_parameter('group', 'arm')
        self.declare_parameter('ik_link', 'catch_point')
        self.declare_parameter('ik_timeout', 0.05) # s, no time to wait long
        self.declare_parameter('tilt_step', 0.1) # rad
        self.declare_parameter('max_tilt_steps', 8)
        self.declare_parameter('joints', ['base_yaw_joint', 'shoulder_pitch_joint', 'elbow_pitch_joint',
                                          'wrist_pitch_joint', 'wrist_roll_joint', 'wrist_yaw_joint'])
        prm = lambda n: self.get_parameter(n).value
        self.group = prm('group')
        self.ik_link = prm('ik_link')
        self.ik_timeout = prm('ik_timeout')
        self.tilt_step = prm('tilt_step')
        self.max_tilt_steps = prm('max_tilt_steps')
        self.joints = prm('joints')

        self.ik_cli = self.create_client(GetPositionIK, '/compute_ik') # move_group provides this
        self.create_subscription(PointStamped, '/intercept/target', self.on_target, 10)
        self.create_subscription(Odometry, '/ball/state', self.on_ball, 10)
        self.goal_pub = self.create_publisher(JointState, '/intercept/joint_goal', 10)

        self.last_stamp = None # target we already handled (intercept republishes the same one)
        self.busy = False # IK request still out
        self.prev = None # (t, p)
        self.ball = None # (t, v)

    def on_ball(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        pp = msg.pose.pose.position
        p = np.array([pp.x, pp.y, pp.z])
        if self.prev is not None and t > self.prev[0]:
            dt = t - self.prev[0]
            v = (p - self.prev[1]) / dt + 0.5 * G * dt
            self.ball = (t, v)
        self.prev = (t, p)

    def pick_cup_pose(self, p, v):
        # face the cup back along the ball's path, tilt more if it cant reach
        yaw = math.atan2(p[1], p[0])
        out = np.array([math.cos(yaw), math.sin(yaw), 0.0])
        phi_ball = math.atan2(-np.dot(v, out), -v[2])
        for k in range(self.max_tilt_steps + 1):
            for sign in (1.0, -1.0):
                phi = phi_ball + sign * k * self.tilt_step
                q = cup_ik(p, phi)
                if q is not None:
                    return q, phi_ball, phi
        return None, phi_ball, None

    def on_target(self, msg):
        # same target again -> already did it
        stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        if stamp == self.last_stamp or self.busy:
            return
        if not self.ik_cli.service_is_ready():
            self.get_logger().warning('no /compute_ik yet, is move_group running?', throttle_duration_sec=2.0)
            return
        if self.ball is None:
            self.get_logger().warning('no ball velocity yet', throttle_duration_sec=2.0)
            return
        self.last_stamp = stamp

        # velocity at catch time, only gravity changes it
        t_catch = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        t_ball, v_ball = self.ball
        v_catch = v_ball + G * (t_catch - t_ball)

        p = np.array([msg.point.x, msg.point.y, msg.point.z])
        q_seed, phi_ball, phi = self.pick_cup_pose(p, v_catch)
        if q_seed is None:
            self.get_logger().warning(f'no cup pose for ({p[0]:.3f}, {p[1]:.3f}, {p[2]:.3f}), skipping')
            return

        req = GetPositionIK.Request()
        req.ik_request.group_name = self.group
        req.ik_request.ik_link_name = self.ik_link
        req.ik_request.robot_state.is_diff = True
        req.ik_request.robot_state.joint_state.name = list(self.joints)
        req.ik_request.robot_state.joint_state.position = q_seed # seed with the closed form answer
        req.ik_request.avoid_collisions = True # reject answers that hit itself
        req.ik_request.timeout.nanosec = int(self.ik_timeout * 1e9)
        req.ik_request.pose_stamped.header.frame_id = msg.header.frame_id
        req.ik_request.pose_stamped.pose.position = msg.point
        qx, qy, qz, qw = cup_quat(q_seed[0], phi)
        req.ik_request.pose_stamped.pose.orientation.x = qx
        req.ik_request.pose_stamped.pose.orientation.y = qy
        req.ik_request.pose_stamped.pose.orientation.z = qz
        req.ik_request.pose_stamped.pose.orientation.w = qw

        # can't wait inside a callback (deadlock), so hand moveit a function
        # to call when the answer comes back instead
        self.busy = True
        t_sent = time.time()
        fut = self.ik_cli.call_async(req)
        fut.add_done_callback(lambda f: self.on_ik(f, msg, t_sent, phi_ball, phi))

    def on_ik(self, fut, target, t_sent, phi_ball, phi):
        self.busy = False
        ms = (time.time() - t_sent) * 1000.0
        res = fut.result()
        p = target.point
        if res is None or res.error_code.val != MoveItErrorCodes.SUCCESS:
            code = None if res is None else res.error_code.val
            self.get_logger().warning(f'IK failed for ({p.x:.3f}, {p.y:.3f}, {p.z:.3f}) code {code} ({ms:.0f} ms)')
            return

        # moveit sends back every joint in the robot, just grab the arm ones in order
        sol = res.solution.joint_state
        lookup = dict(zip(sol.name, sol.position))
        try:
            q = [lookup[j] for j in self.joints]
        except KeyError as e:
            self.get_logger().error(f'IK answer missing joint {e}')
            return

        goal = JointState()
        goal.header.stamp = target.header.stamp # still = catch time
        goal.header.frame_id = target.header.frame_id
        goal.name = list(self.joints)
        goal.position = q
        self.goal_pub.publish(goal)
        self.get_logger().info(f'IK ok ({ms:.0f} ms): ({p.x:.3f}, {p.y:.3f}, {p.z:.3f}) '
                               f'cup {math.degrees(phi):.0f} deg from up, ball comes in at {math.degrees(phi_ball):.0f} -> '
                               f'[{", ".join(f"{a:.2f}" for a in q)}]')


def main():
    rclpy.init()
    node = CatchGoalNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()