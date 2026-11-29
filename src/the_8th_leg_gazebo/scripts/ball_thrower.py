#!/usr/bin/env python3
"""ball_thrower: spawns a ball in Gazebo and throws it toward a random point near the arm.
"""
import os
import random
import threading
import time

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker
from ros_gz_interfaces.msg import Entity, EntityWrench
from ros_gz_interfaces.srv import SpawnEntity, DeleteEntity

G = np.array([0.0, 0.0, -9.81])


class BallThrower(Node):
    def __init__(self):
        super().__init__('ball_thrower')

        # ---- parameters: real values live in config/thrower.yaml ----
        self.declare_parameter('world_name', 'catch_world')
        self.declare_parameter('seed', 1)
        self.declare_parameter('num_throws', 0)
        self.declare_parameter('throw_period', 4.0)
        self.declare_parameter('spawn_min', [1.5, -0.5, 0.8])
        self.declare_parameter('spawn_max', [2.5, 0.5, 1.2])
        self.declare_parameter('target_center', [0.35, 0.0, 0.45])
        self.declare_parameter('target_radius', 0.08)
        self.declare_parameter('flight_time_min', 0.9)
        self.declare_parameter('flight_time_max', 1.3)
        self.declare_parameter('ball_mass', 0.056)
        self.declare_parameter('physics_step', 0.001)
        self.declare_parameter('push_latency', 0.02)
        self.declare_parameter('start_delay', 8.0) # s, let the arm get to ready first

        prm = lambda n: self.get_parameter(n).value
        world = prm('world_name')
        self.rng = random.Random(prm('seed'))
        self.num_throws = prm('num_throws')
        self.period = prm('throw_period')
        self.spawn_min = np.array(prm('spawn_min'))
        self.spawn_max = np.array(prm('spawn_max'))
        self.target_center = np.array(prm('target_center'))
        self.target_radius = prm('target_radius')
        self.t_min, self.t_max = prm('flight_time_min'), prm('flight_time_max')
        self.mass = prm('ball_mass')
        self.dt = prm('physics_step')
        self.latency = prm('push_latency')
        self.sdf_path = os.path.join(get_package_share_directory('the_8th_leg_gazebo'), 'models', 'ball.sdf')
        self.last_z = None # latest ball height, for the detach check
        self.last_z_time = 0.0

        # ---- ROS interfaces ----
        self.spawn_cli = self.create_client(SpawnEntity, f'/world/{world}/create')
        self.delete_cli = self.create_client(DeleteEntity, f'/world/{world}/remove')
        self.wrench_pub = self.create_publisher(EntityWrench, f'/world/{world}/wrench', 10)
        self.detach_pub = self.create_publisher(Empty, '/ball/detach', 10)
        self.marker_pub = self.create_publisher(Marker, '/ball/target_marker', 10)
        self.create_subscription(Odometry, '/ball/state', self.on_state, 10)

        self.samples = []

        # Throws run in their own thread so it can wait on service replies
        # while rclpy.spin() (main thread) keeps processing those replies.
        threading.Thread(target=self.throw_loop, daemon=True).start()

    def on_state(self, msg):
        # keep only position + its sim-time stamp; Gazebo's velocity field is unreliable here
        self.last_z = msg.pose.pose.position.z
        self.last_z_time = time.time()
        p = msg.pose.pose.position
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.samples.append((t, np.array([p.x, p.y, p.z]), time.time()))
        self.samples = self.samples[-10:]

    def fresh_state(self, after, near=None, tol=0.3):
        """Position + velocity from the last two samples received after `after` (wall time).
        Velocity is a finite difference: (p2 - p1) / (t2 - t1). Returns None if not enough data yet."""
        s = [x for x in self.samples
             if x[2] > after and (near is None or np.linalg.norm(x[1] - near) < tol)]
        if len(s) < 2:
            return None
        (t1, p1, _), (t2, p2, _) = s[-2], s[-1]
        if t2 <= t1:
            return None
        return p2, (p2 - p1) / (t2 - t1)

    def call(self, client, req, timeout=5.0):
        """Call a service and wait for the reply (only safe from a non-spin thread)."""
        fut = client.call_async(req)
        t0 = time.time()
        while not fut.done():
            if time.time() - t0 > timeout:
                return None
            time.sleep(0.01)
        return fut.result()

    def random_target(self):
        while True:  # uniform point inside a sphere
            d = np.array([self.rng.uniform(-1, 1) for _ in range(3)])
            if np.linalg.norm(d) <= 1.0:
                return self.target_center + self.target_radius * d

    def throw_loop(self):
        self.get_logger().info('waiting for Gazebo spawn/remove services...')
        time.sleep(self.get_parameter('start_delay').value)
        self.spawn_cli.wait_for_service()
        self.delete_cli.wait_for_service()
        self.get_logger().info('services ready')
        i = 0
        while rclpy.ok() and (self.num_throws == 0 or i < self.num_throws):
            self.throw_once(i)
            i += 1
            time.sleep(self.period)
        self.get_logger().info('done throwing')

    def throw_once(self, i):
        # remove last throw's ball 
        self.detach_pub.publish(Empty())
        dreq = DeleteEntity.Request()
        dreq.entity.name = 'ball'
        dreq.entity.type = Entity.MODEL
        self.call(self.delete_cli, dreq)
        time.sleep(0.2)

        # spawn anywhere on a ring around the arm, aim at the side facing the thrower
        th = self.rng.uniform(0.0, 2.0 * np.pi)
        R = self.rng.uniform(4.0, 5.0)
        p0 = np.array([R * np.cos(th), R * np.sin(th), self.rng.uniform(1.2, 1.6)])
        target = np.array([0.33 * np.cos(th), 0.33 * np.sin(th), 0.45]) + self.random_target() - self.target_center
        T = self.rng.uniform(self.t_min, self.t_max)

        # spawn the ball at rest at p0
        sreq = SpawnEntity.Request()
        sreq.entity_factory.name = 'ball'
        sreq.entity_factory.allow_renaming = False
        sreq.entity_factory.sdf_filename = self.sdf_path
        sreq.entity_factory.pose.position.x = float(p0[0])
        sreq.entity_factory.pose.position.y = float(p0[1])
        sreq.entity_factory.pose.position.z = float(p0[2])
        sreq.entity_factory.pose.orientation.w = 1.0
        sreq.entity_factory.relative_to = 'world'
        t_spawn = time.time()
        res = self.call(self.spawn_cli, sreq)
        if res is None:
            self.get_logger().warning(f'throw {i}: spawn failed (no reply from Gazebo within 5 s)')
            return
        if not res.success:
            self.get_logger().warning(f'throw {i}: spawn failed (Gazebo refused)')
            return
        # new ball spawns stuck to the cup, keep unsticking until it actually falls
        t0 = time.time()
        while time.time() - t0 < 1.0:
            self.detach_pub.publish(Empty())
            time.sleep(0.02)
            if (self.last_z is not None and self.last_z_time > t0
                    and self.last_z < p0[2] - 0.002):
                break
        else:
            self.get_logger().warning(f'throw {i}: ball never detached')
        st = self.fresh_state(t_spawn, near=p0)
        while st is None:
            if time.time() - t_spawn > 1.0:
                self.get_logger().warning(f'throw {i}: no fresh /ball/state near spawn point, pushing blind')
                st = (p0, np.zeros(3))
                break
            time.sleep(0.005)
            st = self.fresh_state(t_spawn, near=p0)

        # aim from where the ball WILL be when the push lands 
        p, v = st
        tau = self.latency
        p_now = p + v * tau + 0.5 * G * tau ** 2
        v_now = v + G * tau
        v_need = (target - p_now - 0.5 * G * T ** 2) / T

        # push
        F = self.mass * (v_need - v_now) / self.dt
        w = EntityWrench()
        w.entity.name = 'ball::ball_link'
        w.entity.type = Entity.LINK
        w.wrench.force.x, w.wrench.force.y, w.wrench.force.z = float(F[0]), float(F[1]), float(F[2])
        t_push = time.time()
        self.wrench_pub.publish(w)
        self.publish_markers(target, p_now, v_need, T)
        self.get_logger().info(f'throw {i}: from {np.round(p0, 2)} -> target {np.round(target, 2)} '
                               f'in {T:.2f} s, v_cmd {np.round(v_need, 2)}  (v before push {np.round(v, 2)})')

        time.sleep(0.15)
        st = self.fresh_state(t_push)
        if st is not None:
            self.get_logger().debug(f'throw {i}: measured v {np.round(st[1], 2)} '
                                   f'(vx, vy should match v_cmd; vz ~ v_cmd_z - 1.5)')
    def publish_markers(self, target, p, v, T):
        tgt = Marker()
        tgt.header.frame_id = 'world'
        tgt.ns, tgt.id = 'ball_target', 0
        tgt.type, tgt.action = Marker.SPHERE, Marker.ADD
        tgt.pose.position = Point(x=float(target[0]), y=float(target[1]), z=float(target[2]))
        tgt.pose.orientation.w = 1.0
        tgt.scale.x = tgt.scale.y = tgt.scale.z = 2 * self.target_radius
        tgt.color.r, tgt.color.g, tgt.color.b, tgt.color.a = 0.2, 0.6, 1.0, 0.4
        self.marker_pub.publish(tgt)

        arc = Marker()
        arc.header.frame_id = 'world'
        arc.ns, arc.id = 'ball_target', 1
        arc.type, arc.action = Marker.LINE_STRIP, Marker.ADD
        arc.pose.orientation.w = 1.0
        arc.scale.x = 0.005
        arc.color.r, arc.color.g, arc.color.a = 1.0, 1.0, 0.7
        for t in np.arange(0.0, T + 0.3, 0.02):
            q = p + v * t + 0.5 * G * t * t
            if q[2] < 0.0:
                break
            arc.points.append(Point(x=float(q[0]), y=float(q[1]), z=float(q[2])))
        self.marker_pub.publish(arc)


def main():
    rclpy.init()
    node = BallThrower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()