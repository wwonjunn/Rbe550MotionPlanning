#!/usr/bin/env python3
# turns the intercept point into joint angles
# listens to /intercept/target, asks moveit's IK service for the 6 joint angles
# link_7 on that point to publish them on /intercept/joint_goal

import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped
from sensor_msgs.msg import JointState
from moveit_msgs.srv import GetPositionIK
from moveit_msgs.msg import MoveItErrorCodes


class CatchGoalNode(Node):
    def __init__(self):
        super().__init__('catch_goal_node')

        self.declare_parameter('group', 'arm')
        self.declare_parameter('ik_link', 'link_7') # end of the arm
        self.declare_parameter('ik_timeout', 0.05) 
        self.declare_parameter('joints', ['base_yaw_joint', 'shoulder_pitch_joint', 'elbow_pitch_joint',
                                          'wrist_pitch_joint', 'wrist_roll_joint', 'wrist_yaw_joint'])
        prm = lambda n: self.get_parameter(n).value
        self.group = prm('group')
        self.ik_link = prm('ik_link')
        self.ik_timeout = prm('ik_timeout')
        self.joints = prm('joints')

        self.ik_cli = self.create_client(GetPositionIK, '/compute_ik') # move_group provided
        self.create_subscription(PointStamped, '/intercept/target', self.on_target, 10)
        self.goal_pub = self.create_publisher(JointState, '/intercept/joint_goal', 10)

        self.last_stamp = None 
        self.busy = False # IK request still out

    def on_target(self, msg):
        # same target 
        stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        if stamp == self.last_stamp or self.busy:
            return
        if not self.ik_cli.service_is_ready():
            self.get_logger().warning('no /compute_ik yet, is move_group running?', throttle_duration_sec=2.0)
            return
        self.last_stamp = stamp

        req = GetPositionIK.Request()
        req.ik_request.group_name = self.group
        req.ik_request.ik_link_name = self.ik_link
        req.ik_request.robot_state.is_diff = True # empty diff = start from the current arm pose
        req.ik_request.avoid_collisions = True # reject answers that hit itself
        req.ik_request.timeout.nanosec = int(self.ik_timeout * 1e9)
        req.ik_request.pose_stamped.header.frame_id = msg.header.frame_id
        req.ik_request.pose_stamped.pose.position = msg.point
        req.ik_request.pose_stamped.pose.orientation.w = 1.0 # ignored, IK is position only

        self.busy = True
        t_sent = time.time()
        fut = self.ik_cli.call_async(req)
        fut.add_done_callback(lambda f: self.on_ik(f, msg, t_sent))

    def on_ik(self, fut, target, t_sent):
        self.busy = False
        ms = (time.time() - t_sent) * 1000.0
        res = fut.result()
        p = target.point
        if res is None or res.error_code.val != MoveItErrorCodes.SUCCESS:
            code = None if res is None else res.error_code.val
            self.get_logger().warning(f'IK failed for ({p.x:.3f}, {p.y:.3f}, {p.z:.3f}) code {code} ({ms:.0f} ms)')
            return

        # moveit answers 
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
        self.get_logger().info(f'IK ok ({ms:.0f} ms): ({p.x:.3f}, {p.y:.3f}, {p.z:.3f}) -> '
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