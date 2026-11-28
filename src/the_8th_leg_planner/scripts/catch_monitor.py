#!/usr/bin/env python3
# catch monitor 
# ball within attach_radius of the cup center is CAUGHT
# ball hits the ground first is MISSED

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformListener, TransformException
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SpawnEntity, DeleteEntity, SetEntityPose

CARRIED = 'ball_carried' # own name so it never touches the thrown ball

# no physics, just looks like the ball
CARRIED_BALL_SDF = f"""<?xml version='1.0'?>
<sdf version='1.6'>
  <model name='{CARRIED}'>
    <static>true</static>
    <link name='ball_link'>
      <visual name='visual'>
        <geometry><sphere><radius>0.03</radius></sphere></geometry>
        <material><ambient>0.8 0.9 0.1 1</ambient><diffuse>0.8 0.9 0.1 1</diffuse></material>
      </visual>
    </link>
  </model>
</sdf>"""


class CatchMonitor(Node):
    def __init__(self):
        super().__init__('catch_monitor')

        self.declare_parameter('world_name', 'catch_world')
        self.declare_parameter('cup_frame', 'catch_point')
        self.declare_parameter('attach_radius', 0.04) # m
        self.declare_parameter('flight_speed_min', 0.8) # m/s, slower = not thrown yet
        self.declare_parameter('ground_z', 0.05) # m
        prm = lambda n: self.get_parameter(n).value
        world = prm('world_name')
        self.cup_frame = prm('cup_frame')
        self.attach_radius = prm('attach_radius')
        self.speed_min = prm('flight_speed_min')
        self.ground_z = prm('ground_z')

        self.tf_buf = Buffer()
        self.tf_listener = TransformListener(self.tf_buf, self)
        self.create_subscription(Odometry, '/ball/state', self.on_ball, 10)
        self.spawn_cli = self.create_client(SpawnEntity, f'/world/{world}/create')
        self.delete_cli = self.create_client(DeleteEntity, f'/world/{world}/remove')
        self.pose_cli = self.create_client(SetEntityPose, f'/world/{world}/set_pose')
        self.create_timer(0.02, self.follow_cup) # 50 Hz

        self.prev = None # (t, p)
        self.flying = False
        self.done = True # this throw already decided
        self.closest = None
        self.carrying = False # static ball riding in the cup
        self.pose_busy = False
        self.throws = 0
        self.catches = 0

    def cup_position(self):
        try:
            tf = self.tf_buf.lookup_transform('world', self.cup_frame, Time()) # latest
        except TransformException:
            return None
        t = tf.transform.translation
        return np.array([t.x, t.y, t.z])

    def delete_model(self, name, then=None):
        req = DeleteEntity.Request()
        req.entity.name = name
        req.entity.type = Entity.MODEL
        fut = self.delete_cli.call_async(req)
        if then is not None:
            fut.add_done_callback(lambda f: then())

    def on_ball(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        pp = msg.pose.pose.position
        p = np.array([pp.x, pp.y, pp.z])

        # big jump = new ball spawned, drop the carried one
        if self.prev is None or np.linalg.norm(p - self.prev[1]) > 0.5:
            if self.carrying:
                self.carrying = False
                self.delete_model(CARRIED)
            self.flying = False
            self.done = False
            self.closest = None

        # wait for the push
        if not self.flying and self.prev is not None and t > self.prev[0]:
            speed = np.linalg.norm(p - self.prev[1]) / (t - self.prev[0])
            if speed >= self.speed_min:
                self.flying = True
                self.throws += 1
        self.prev = (t, p)
        if self.done or not self.flying:
            return

        cup = self.cup_position()
        if cup is None:
            self.get_logger().warning(f'no tf for {self.cup_frame} yet', throttle_duration_sec=2.0)
            return
        d = np.linalg.norm(p - cup)
        if self.closest is None or d < self.closest:
            self.closest = d

        if d <= self.attach_radius:
            self.catches += 1
            self.done = True
            self.get_logger().info(f'CAUGHT throw {self.throws}: ball {d * 100:.1f} cm from cup center '
                                   f'({self.catches}/{self.throws} caught)')
            self.delete_model('ball', then=lambda: self.spawn_carried(cup)) # swap thrown ball for the carried one
        elif p[2] < self.ground_z:
            self.done = True
            self.get_logger().info(f'MISSED throw {self.throws}: closest {self.closest * 100:.1f} cm from cup center '
                                   f'({self.catches}/{self.throws} caught)')

    def spawn_carried(self, cup):
        sreq = SpawnEntity.Request()
        sreq.entity_factory.name = CARRIED
        sreq.entity_factory.allow_renaming = False
        sreq.entity_factory.sdf = CARRIED_BALL_SDF
        sreq.entity_factory.pose.position.x = float(cup[0])
        sreq.entity_factory.pose.position.y = float(cup[1])
        sreq.entity_factory.pose.position.z = float(cup[2])
        sreq.entity_factory.pose.orientation.w = 1.0
        sreq.entity_factory.relative_to = 'world'
        self.spawn_cli.call_async(sreq).add_done_callback(self.on_spawned)

    def on_spawned(self, fut):
        res = fut.result()
        if res is None or not res.success:
            self.get_logger().warning('couldnt spawn the carried ball')
            return
        self.carrying = True

    def follow_cup(self):
        # keep the carried ball in the cup while the arm moves
        if not self.carrying or self.pose_busy:
            return
        cup = self.cup_position()
        if cup is None:
            return
        req = SetEntityPose.Request()
        req.entity.name = CARRIED
        req.entity.type = Entity.MODEL
        req.pose.position.x = float(cup[0])
        req.pose.position.y = float(cup[1])
        req.pose.position.z = float(cup[2])
        req.pose.orientation.w = 1.0
        self.pose_busy = True
        self.pose_cli.call_async(req).add_done_callback(self.on_pose_set)

    def on_pose_set(self, fut):
        self.pose_busy = False


def main():
    rclpy.init()
    node = CatchMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()