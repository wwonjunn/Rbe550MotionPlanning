#!/usr/bin/env python3
"""intercept_node: the robot's "brain" for catching.
Listens to the ball, predicts its flight, and decides WHERE and WHEN the arm should catch it.
"""

import numpy as np
import rclpy
from rclpy.node import Node
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Point, PointStamped
from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker

G = np.array([0.0, 0.0, -9.81])


def to_sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def to_stamp(t):
    s = int(t)
    return Time(sec=s, nanosec=int((t - s) * 1e9))


class InterceptNode(Node):
    def __init__(self):
        super().__init__('intercept_node')

        # params, real values in config/intercept.yaml
        self.declare_parameter('shoulder', [0.0, 0.0, 0.11]) # shoulder pitch joint in world
        self.declare_parameter('reach_min', 0.15) # closer than this arm folds into itself
        self.declare_parameter('reach_max', 0.45) # full reach ~.53, leaving margin
        self.declare_parameter('min_height', 0.10) # basically on the floor
        self.declare_parameter('min_lead_time', 0.3) # arm needs at least this long
        self.declare_parameter('horizon', 2.0) # how far ahead to predict
        self.declare_parameter('time_step', 0.01)
        self.declare_parameter('pick', 'middle') # earliest, latest, or middle
        self.declare_parameter('flight_speed_min', 0.8) # slower = sitting / rolling / just spawned
        self.declare_parameter('flight_speed_max', 20.0) # faster = spawn teleport, ignore
        self.declare_parameter('commit_after_samples', 3) # skip the messy samples right after push

        prm = lambda n: self.get_parameter(n).value
        self.shoulder = np.array(prm('shoulder'))
        self.reach_min, self.reach_max = prm('reach_min'), prm('reach_max')
        self.min_height = prm('min_height')
        self.min_lead = prm('min_lead_time')
        self.horizon, self.dt = prm('horizon'), prm('time_step')
        self.pick = prm('pick')
        self.speed_min, self.speed_max = prm('flight_speed_min'), prm('flight_speed_max')
        self.commit_after = prm('commit_after_samples')

        self.create_subscription(Odometry, '/ball/state', self.on_state, 10)
        self.target_pub = self.create_publisher(PointStamped, '/intercept/target', 10)
        self.marker_pub = self.create_publisher(Marker, '/intercept/marker', 10)

        self.prev = None # last sample (t, p)
        self.flight_count = 0 # in-flight samples in a row
        self.commit = None # (t_catch, point) for this throw
        self.checked = False # already graded the prediction?

    def on_state(self, msg):
        # runs every ball sample 
        t = to_sec(msg.header.stamp)
        pp = msg.pose.pose.position
        p = np.array([pp.x, pp.y, pp.z])
        prev, self.prev = self.prev, (t, p)
        if prev is None or t <= prev[0]:
            return
        dt = t - prev[0]
        # own velocity - plain diff = velocity at the midpoint,
        v = (p - prev[1]) / dt + 0.5 * G * dt
        speed = np.linalg.norm(v)

        # not flying and reset
        if not (self.speed_min < speed < self.speed_max and p[2] > 0.05):
            if self.commit is not None:
                self.get_logger().debug('ball landed -> ready for next throw')
            self.flight_count, self.commit, self.checked = 0, None, False
            return
        self.flight_count += 1

        # already picked a catch point this throw, grade it once its time comes
        if self.commit is not None:
            t_c, q_c = self.commit
            if not self.checked and t >= t_c:
                a = (t_c - prev[0]) / (t - prev[0]) # where ball was exactly at t_c
                actual = prev[1] + a * (p - prev[1])
                err = np.linalg.norm(actual - q_c)
                self.get_logger().debug(f'prediction check: ball was {err * 100:.1f} cm from the predicted point')
                self.checked = True
            if t < t_c:
                self.publish_target(t_c, q_c) # keep republishing for late listeners
            return

        # wait out the first few samples after the push
        if self.flight_count < self.commit_after:
            return
        result = self.predict(t, p, v)
        if result is None:
            self.get_logger().debug('ball in flight but never reachable', throttle_duration_sec=1.0)
            return
        t_c, q_c, arc = result
        self.commit, self.checked = (t_c, q_c), False
        self.get_logger().info(f'INTERCEPT: catch at {np.round(q_c, 3)} in {t_c - t:.2f} s '
                               f'({np.linalg.norm(q_c - self.shoulder):.2f} m from shoulder)')
        self.publish_target(t_c, q_c)
        self.publish_markers(q_c, arc)

    def predict(self, t0, p, v):
        # returns (t_catch, point, arc) or None if never reachable
        ts = np.arange(0.0, self.horizon, self.dt)
        Q = p + np.outer(ts, v) + 0.5 * np.outer(ts ** 2, G) # ball position at every future time

        # once it drops too low stop looking
        low = np.nonzero(Q[:, 2] < self.min_height)[0]
        n = low[0] if len(low) else len(ts)
        ts, Q = ts[:n], Q[:n]

        d = np.linalg.norm(Q - self.shoulder, axis=1) # dist from shoulder
        ok = (ts >= self.min_lead) & (d >= self.reach_min) & (d <= self.reach_max)
        idx = np.nonzero(ok)[0]
        if len(idx) == 0:
            return None

        if self.pick == 'earliest':
            k = idx[0]
        elif self.pick == 'latest':
            k = idx[-1]
        else: # middle = most comfortable mid reach
            k = idx[np.argmin(np.abs(d[idx] - 0.5 * (self.reach_min + self.reach_max)))]
        return t0 + ts[k], Q[k], Q

    def publish_target(self, t_c, q):
        msg = PointStamped()
        msg.header.frame_id = 'world'
        msg.header.stamp = to_stamp(t_c) # future time = when to catch
        msg.point = Point(x=float(q[0]), y=float(q[1]), z=float(q[2]))
        self.target_pub.publish(msg)

    def publish_markers(self, q, arc):
        def base(mid, mtype):
            m = Marker()
            m.header.frame_id = 'world'
            m.ns, m.id = 'intercept', mid
            m.type, m.action = mtype, Marker.ADD
            m.pose.orientation.w = 1.0
            return m

        # green dot = catch point
        pt = base(0, Marker.SPHERE)
        pt.pose.position = Point(x=float(q[0]), y=float(q[1]), z=float(q[2]))
        pt.scale.x = pt.scale.y = pt.scale.z = 0.08
        pt.color.g, pt.color.a = 1.0, 0.9
        self.marker_pub.publish(pt)

        # predicted flight
        line = base(1, Marker.LINE_STRIP)
        line.scale.x = 0.006
        line.color.g, line.color.b, line.color.a = 1.0, 1.0, 0.8
        line.points = [Point(x=float(a[0]), y=float(a[1]), z=float(a[2])) for a in arc[::3]]
        self.marker_pub.publish(line)

        # faint bubble = reach limit
        shell = base(2, Marker.SPHERE)
        shell.pose.position = Point(x=float(self.shoulder[0]), y=float(self.shoulder[1]),
                                    z=float(self.shoulder[2]))
        shell.scale.x = shell.scale.y = shell.scale.z = 2 * self.reach_max
        shell.color.r, shell.color.g, shell.color.b, shell.color.a = 0.5, 0.5, 1.0, 0.08
        self.marker_pub.publish(shell)


def main():
    rclpy.init()
    node = InterceptNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()