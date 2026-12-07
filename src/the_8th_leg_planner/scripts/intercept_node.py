#!/usr/bin/env python3
"""intercept_node: the robot's "brain" for catching.
Listens to the ball, predicts its flight (with Kalman wind estimation), and decides WHERE and WHEN to catch.
"""

import numpy as np
import rclpy
from rclpy.node import Node
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Point, PointStamped
from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker
from the_8th_leg_interfaces.srv import InterceptPlan, InterceptData
import threading
import time

G = np.array([0.0, 0.0, -9.81])
H_POS = np.hstack([np.eye(3), np.zeros((3, 6))])

# log targeting error 


def to_sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def to_stamp(t):
    s = int(t)
    return Time(sec=s, nanosec=int((t - s) * 1e9))


def kf_init(p, v):
    """Initializes 9-state vector [px, py, pz, vx, vy, vz, awx, awy, awz] and covariance."""
    x = np.hstack([p, v, np.zeros(3)])
    var = 5.0
    P = np.diag([1e-4] * 3 + [0.2] * 3 + [var] * 3)
    return x, P


def kf_step(x, P, dt, p_meas, sigma_meas, sigma_wind_jerk, gate_thresh):
    """Runs one predict + update step of the 9-state ball + wind Kalman filter."""
    if dt <= 0.0:
        return x, P

    F = np.eye(9)
    F[0:3, 3:6] = np.eye(3) * dt
    F[0:3, 6:9] = 0.5 * np.eye(3) * (dt ** 2)
    F[3:6, 6:9] = np.eye(3) * dt

    u_grav = np.hstack([0.5 * G * (dt ** 2), G * dt, np.zeros(3)])
    x = F @ x + u_grav

    Q = np.zeros((9, 9))
    Q[6:9, 6:9] = np.eye(3) * ((sigma_wind_jerk ** 2) * dt)
    P = F @ P @ F.T + Q

    R = np.eye(3) * (sigma_meas ** 2)
    y = p_meas - (H_POS @ x)

    # reject wild measurement jumps so they don't kick velocity or wind
    if np.linalg.norm(y) > gate_thresh:
        P = 0.5 * (P + P.T)
        return x, P

    S = H_POS @ P @ H_POS.T + R
    K = P @ H_POS.T @ np.linalg.inv(S)
    x = x + K @ y

    # symmetric covariance form stays conditioned over many steps
    I_KH = np.eye(9) - K @ H_POS
    P = I_KH @ P @ I_KH.T + K @ R @ K.T
    P = 0.5 * (P + P.T)
    return x, P

class InterceptNode(Node):
    def __init__(self):
        super().__init__('intercept_node')

        # params, real values in config/intercept.yaml
        self.declare_parameter('shoulder', [0.0, 0.0, 0.11])  # shoulder pitch joint in world
        self.declare_parameter('reach_min', 0.15)  # closer than this arm folds into itself
        self.declare_parameter('reach_max', 0.45)  # full reach ~.53, leaving margin
        self.declare_parameter('min_height', 0.10)  # basically on the floor
        self.declare_parameter('min_lead_time', 0.3)  # arm needs at least this long
        self.declare_parameter('horizon', 2.0)  # how far ahead to predict
        self.declare_parameter('time_step', 0.01)
        self.declare_parameter('pick', 'middle')  # earliest, latest, or middle
        self.declare_parameter('flight_speed_min', 0.8)  # slower = sitting / rolling / just spawned
        self.declare_parameter('flight_speed_max', 20.0)  # faster = spawn teleport, ignore
        self.declare_parameter('commit_after_samples', 15)  # ~150ms observation window for wind estimation
        self.declare_parameter('use_kalman', True)
        self.declare_parameter('kf_sigma_meas', 0.002)  # m (Gazebo pose noise; bump to ~0.01 for real camera)
        self.declare_parameter('kf_sigma_wind_jerk', 0.2)  # m/s^3 (allows slow gust drift)
        self.declare_parameter('max_wind_accel_est', 0.5)  # m/s^2 clamp against initial transient spikes
        self.declare_parameter('USE_LOGGER', True)

        prm = lambda n: self.get_parameter(n).value
        self.USE_LOGGER = bool(prm('USE_LOGGER'))
        self.shoulder = np.array(prm('shoulder'))
        self.reach_min, self.reach_max = prm('reach_min'), prm('reach_max')
        self.min_height = prm('min_height')
        self.min_lead = prm('min_lead_time')
        self.horizon, self.dt = prm('horizon'), prm('time_step')
        self.pick = prm('pick')
        self.speed_min, self.speed_max = prm('flight_speed_min'), prm('flight_speed_max')
        self.commit_after = prm('commit_after_samples')
        self.use_kalman = prm('use_kalman')
        self.sigma_meas = prm('kf_sigma_meas')
        self.sigma_wind_jerk = prm('kf_sigma_wind_jerk')
        self.max_wind_est = prm('max_wind_accel_est')

        self.create_subscription(Odometry, '/ball/state', self.on_state, 10)
        self.target_pub = self.create_publisher(PointStamped, '/intercept/target', 10)
        self.live_target_pub = self.create_publisher(PointStamped, '/intercept/live_target', 10)
        self.marker_pub = self.create_publisher(Marker, '/intercept/marker', 10)
        if self.USE_LOGGER:
            self.create_service(InterceptPlan, '/intercept/set_kalman', self.handle_set_kalman_request)
            self.create_service(InterceptData, '/intercept/get_wind', self.handle_intercept_data_request)

        self.prev = None  # last sample (t, p)
        self.t_state = 0 # time on ball state callback
        self.flight_count = 0  # in-flight samples in a row
        self.commit = None  # (t_catch, point) for this throw
        self.checked = False  # already graded the prediction?
        self.kf_x = None # kalman ball state 
        self.kf_P = None
        self.kalman_update_dt = 0.1
        self.a_wind = np.array([0.0, 0.0, 0.0])
        # state parsed from kalman filter 
        self.v = None # ball velocity / 
        self.p = None # position 

        self.mtx = threading.Lock() # run goal pose updates based on kalman filter state self.Kf_x; publish as live target
        threading.Thread(target=self.on_live_kalman_update, daemon=True).start()

    def handle_intercept_data_request(self, request, response):
        """Handles returning results of a goal pose estimation with kalman. """
        response.wind_ax_guess = float(self.a_wind[0])
        response.wind_ay_guess = float(self.a_wind[1])
        response.wind_az_guess = float(self.a_wind[2])
        with self.mtx:
            self.flight_count = 0 # reset flight count after pulling wind estimation
            self.kf_x, self.kf_P = None, None
        return response 
    
    def handle_set_kalman_request(self, request, response):
        """Handles updating ball model state estimation to kalman filter for ballistics intercept predictions. """
        self.commit_after = max(3, int(request.flight_sample_count))
        
        self.use_kalman = bool(request.use_kalman)
        return response

    def on_live_kalman_update(self):
        # runs on every kalman update
        while rclpy.ok():
            if not self.use_kalman:
                time.sleep(self.kalman_update_dt)
                continue
            with self.mtx:
                t = self.t_state
                commit = self.commit
                if self.kf_x is not None:
                    p_pred = self.kf_x[0:3]
                    v_pred = self.kf_x[3:6]
                    a_wind = np.clip(self.kf_x[6:9], -self.max_wind_est, self.max_wind_est)
                    a_total = G + a_wind
                elif self.v is not None and self.p is not None:
                    p_pred, v_pred, a_wind, a_total = self.p, self.v, np.zeros(3), G
                else:
                    time.sleep(self.kalman_update_dt)
                    continue                
            # compute kalman-informed goal pose 
            result = self.predict(t, p_pred, v_pred, a_total)
            if result is not None:
                t_c, q_c, _ = result
                if commit is not None and t < t_c:
                    self.publish_live_target(t_c, q_c)
            # add fixed delay
            time.sleep(self.kalman_update_dt)

    def on_state(self, msg):
        # runs every ball sample
        with self.mtx:
            if self.flight_count == 0: # record time of throw (when intercept sees it)
                self.time_of_throw = self.get_clock().now()
            self.t_state = to_sec(msg.header.stamp)
            pp = msg.pose.pose.position
            self.p = np.array([pp.x, pp.y, pp.z])
            prev, self.prev = self.prev, (self.t_state, self.p)
            if prev is None or self.t_state <= prev[0]:
                return
            dt = self.t_state - prev[0]
            # own velocity - plain diff = velocity at the midpoint
            self.v = (self.p - prev[1]) / dt + 0.5 * G * dt
            v, p = self.v, self.p
            commit = self.commit
        speed = np.linalg.norm(v)

        # not flying -> reset state & Kalman filter
        if not (self.speed_min < speed < self.speed_max and p[2] > 0.05):
            if commit is not None:
                self.get_logger().debug('ball landed -> ready for next throw')
            with self.mtx:
                self.commit, self.checked = None, False
                if not self.USE_LOGGER: # auto-reset flight count without logger
                    self.flight_count = 0
                self.kf_x, self.kf_P = None, None
            return
        
        with self.mtx: # track callback count 
            self.flight_count += 1

        # update Kalman filter on every flight sample before committing
        with self.mtx:
            if self.use_kalman and self.flight_count < self.commit_after:
                if self.kf_x is None:
                    self.kf_x, self.kf_P = kf_init(p, v)
                else:
                    self.kf_x, self.kf_P = kf_step(
                        self.kf_x, self.kf_P, dt, p, self.sigma_meas, self.sigma_wind_jerk, 0.5
                    )
    
        # already picked a catch point this throw, grade it once its time comes
        if commit is not None:
            t_c, q_c = commit
            if not self.checked and self.t_state >= t_c:
                a = (t_c - prev[0]) / (self.t_state - prev[0])  # where ball was exactly at t_c
                actual = prev[1] + a * (p - prev[1])
                err = np.linalg.norm(actual - q_c)
                self.get_logger().info(f'prediction check: ball was {err * 100:.1f} cm from the predicted point')
                self.checked = True
            if self.t_state < t_c:
                self.publish_target(t_c, q_c)  # keep republishing for late listeners
            return

        # wait out the observation window to filter noise and estimate wind
        if self.flight_count < self.commit_after:
            return

        if self.use_kalman and self.kf_x is not None:
            with self.mtx:
                p_pred = self.kf_x[0:3]
                v_pred = self.kf_x[3:6]
                a_wind = np.clip(self.kf_x[6:9], -self.max_wind_est, self.max_wind_est)
                self.a_wind = a_wind
            a_total = G + a_wind
        else:
            p_pred, v_pred, a_wind, a_total = p, v, np.zeros(3), G

        result = self.predict(self.t_state, p_pred, v_pred, a_total)
        if result is None:
            self.get_logger().debug('ball in flight but never reachable', throttle_duration_sec=1.0)
            return
        t_c, q_c, arc = result
        with self.mtx:
            self.commit, self.checked = (t_c, q_c), False
        self.get_logger().info(
            f'INTERCEPT: catch at {np.round(q_c, 3)} in {t_c - self.t_state:.2f} s '
            f'({np.linalg.norm(q_c - self.shoulder):.2f} m from shoulder, '
            f'wind_est={np.round(a_wind, 3)} m/s^2)'
        )
        self.publish_target(t_c, q_c)
        self.publish_markers(q_c, arc)

    def predict(self, t0, p, v, a_total=G):
        # returns (t_catch, point, arc) or None if never reachable
        ts = np.arange(0.0, self.horizon, self.dt)
        Q = p + np.outer(ts, v) + 0.5 * np.outer(ts ** 2, a_total)  # ball position at every future time

        # once it drops too low stop looking
        low = np.nonzero(Q[:, 2] < self.min_height)[0]
        n = low[0] if len(low) else len(ts)
        ts, Q = ts[:n], Q[:n]

        d = np.linalg.norm(Q - self.shoulder, axis=1)  # dist from shoulder
        ok = (ts >= self.min_lead) & (d >= self.reach_min) & (d <= self.reach_max)
        idx = np.nonzero(ok)[0]
        if len(idx) == 0:
            return None

        if self.pick == 'earliest':
            k = idx[0]
        elif self.pick == 'latest':
            k = idx[-1]
        else:  # middle = most comfortable mid reach
            k = idx[np.argmin(np.abs(d[idx] - 0.5 * (self.reach_min + self.reach_max)))]
        return t0 + ts[k], Q[k], Q

    def publish_target(self, t_c, q):
        msg = PointStamped()
        msg.header.frame_id = 'world'
        msg.header.stamp = to_stamp(t_c)  # future time = when to catch
        msg.point = Point(x=float(q[0]), y=float(q[1]), z=float(q[2]))
        self.target_pub.publish(msg)

    def publish_live_target(self, t_c, q):
        msg = PointStamped()
        msg.header.frame_id = 'world'
        msg.header.stamp = to_stamp(t_c)  # future time = when to catch
        msg.point = Point(x=float(q[0]), y=float(q[1]), z=float(q[2]))
        self.live_target_pub.publish(msg)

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
