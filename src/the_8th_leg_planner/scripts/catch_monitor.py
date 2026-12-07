#!/usr/bin/env python3
# catch monitor 
# ball within attach_radius of the cup center is CAUGHT
# ball hits the ground first is MISSED

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformListener, TransformException
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SpawnEntity, DeleteEntity, SetEntityPose
from the_8th_leg_interfaces.srv import InterceptData, InterceptPlan, ThrowPlan
import threading
import csv
import math
import time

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

LOGGER = 'logger.csv'
def init_logger():
    """Initializes the logger. """
    with open(LOGGER, mode='w', newline='', encoding='utf-8') as file:
        writer = csv.writer(file)
        writer.writerow(["Wind (m/s^2)", "Est Wind (m/s^2)", "Wind-X Err", "Wind-Y Err", "Wind-Z Err", "Caught", "N_commit", "Moved", "Closest (m)"])

def log_trial(wind: tuple, est_wind: tuple, caught: bool, n_commit: int, moved: bool, closest: float):
    """Record the logger trial. """
    with open(LOGGER, mode='a', newline='', encoding='utf-8') as file:
        writer = csv.writer(file)
        # calculate fields 
        wind_mag = math.hypot(*wind)
        est_wind_mag = math.hypot(*est_wind)
        errs = [(wind[i]-est_wind[i])/wind[i] if abs(wind[i]) >= 0.001 else 0.0 for i in range(3)]
        
        writer.writerow([
            wind_mag, est_wind_mag, 
            errs[0], errs[1], errs[2], 
            1 if caught else 0, 
            n_commit, 
            1 if moved else 0, 
            closest])

class CatchMonitor(Node):
    def __init__(self):
        super().__init__('catch_monitor')

        self.declare_parameter('world_name', 'catch_world')
        self.declare_parameter('cup_frame', 'catch_point')
        self.declare_parameter('attach_radius', 0.04) # m
        self.declare_parameter('flight_speed_min', 0.8) # m/s, slower = not thrown yet
        self.declare_parameter('ground_z', 0.05) # m
        self.declare_parameter('USE_LOGGER', True)
        self.declare_parameter('LOG_BATCHES', 45)

        prm = lambda n: self.get_parameter(n).value
        self.USE_LOGGER = bool(prm('USE_LOGGER'))
        self.LOG_BATCHES = int(prm('LOG_BATCHES'))
        world = prm('world_name')
        self.cup_frame = prm('cup_frame')
        self.attach_radius = prm('attach_radius')
        self.speed_min = prm('flight_speed_min')
        self.ground_z = prm('ground_z')

        self.tf_buf = Buffer()
        self.tf_listener = TransformListener(self.tf_buf, self)
        self.create_subscription(Odometry, '/ball/state', self.on_ball, 10)
        self.create_subscription(JointState, '/joint_states', self.on_joint_state, 10)
        self.spawn_cli = self.create_client(SpawnEntity, f'/world/{world}/create')
        self.delete_cli = self.create_client(DeleteEntity, f'/world/{world}/remove')
        self.pose_cli = self.create_client(SetEntityPose, f'/world/{world}/set_pose')
        self.create_timer(0.02, self.follow_cup) # 50 Hz

        # logger clients 
        self.throw_cli = self.create_client(ThrowPlan, '/thrower/throw')
        self.set_kalman_cli = self.create_client(InterceptPlan, '/intercept/set_kalman')
        self.wind_est_cli = self.create_client(InterceptData, '/intercept/get_wind')

        # logger testing fields 
        self.kalman_updated = False
        self.actual_wind = None
        self.est_wind = None
        self.caught = None
        self.closest_dist = None
        self.moved = None

        self.prev = None # (t, p)
        self.flying = False
        self.done = True # this throw already decided
        self.closest = None
        self.carrying = False # static ball riding in the cup
        self.pose_busy = False
        self.at_ready_pose = False
        self.throws = 0
        self.catches = 0

        while not self.set_kalman_cli.wait_for_service(timeout_sec=10.0):
            self.get_logger().info('Waiting for set_kalman service...')
        while not self.wind_est_cli.wait_for_service(timeout_sec=10.0):
            self.get_logger().info('Waiting for Wind Est service...')
        while not self.throw_cli.wait_for_service(timeout_sec=10.0):
            self.get_logger().info('Waiting for throw service...')

        self.mtx = threading.Lock()
        threading.Thread(target=self.logger_loop, daemon=True).start()
        
    def logger_loop(self):
        """Runs trials and writes to CSV LOGGER. """
        batch_idx = 0
        init_logger()
        while rclpy.ok() and self.USE_LOGGER:
            # run n=3 twice
            self.run_trial(n=3, use_kalman=False, seed_throw=True)
            self.run_trial(n=3, use_kalman=False, seed_throw=False)
            # run n=30 twice
            self.run_trial(n=30, use_kalman=True, seed_throw=False)
            self.run_trial(n=30, use_kalman=True, seed_throw=False)
            # run n=50 twice
            self.run_trial(n=50, use_kalman=True, seed_throw=False)
            self.run_trial(n=50, use_kalman=True, seed_throw=False)
            # run n=100 twice
            self.run_trial(n=100, use_kalman=True, seed_throw=False)  
            self.run_trial(n=100, use_kalman=True, seed_throw=False)
            self.get_logger().info(f"COMPLETED BATCH [{batch_idx+1}/{self.LOG_BATCHES}]")
            time.sleep(1)

            batch_idx += 1
            if batch_idx >= self.LOG_BATCHES: 
                break 

    def trial_reset(self):
        """Resets after running trial. """
        with self.mtx:
            self.kalman_updated = False
            self.actual_wind = None
            self.est_wind = None
            self.caught = None 
            self.closest_dist = None
            self.moved = None

    def run_trial(self, n: int, use_kalman: bool, seed_throw: bool):
        """Runs a trial of kalman filter. """
        # update kalman settings 
        self.request_set_kalman(n=n, use_kalman=use_kalman)
        while True:
            time.sleep(1)
            with self.mtx: 
                if self.kalman_updated is not None:
                    break 
        # throw ball 
        self.request_throw(seed=seed_throw)
        while True:
            time.sleep(1)
            with self.mtx:
                if self.actual_wind is not None:
                    break
        
        # wait for monitor to complete its catch observation (say when trial is over)
        while True: 
            self.get_logger().info("*** RUNNING TRIAL: Ball Moving ***")
            time.sleep(1)
            with self.mtx:
                if (self.closest_dist is not None):
                    break
        # get estimated wind 
        self.request_est_wind()
        while True: 
            time.sleep(1)
            with self.mtx:
                if self.est_wind is not None:
                    break

        # record trial 
        with self.mtx:
            log_trial(
                wind=self.actual_wind, est_wind=self.est_wind,
                caught=self.caught, n_commit=n, moved=self.moved, closest=self.closest)

        # reset all fields 
        self.trial_reset()

    def request_set_kalman(self, n:int=30, use_kalman: bool=True):
        """Sets the sample count for kalman ball state estimation. """
        req = InterceptPlan.Request()
        req.use_kalman = use_kalman
        req.flight_sample_count = n
        # wait for service
        fut = self.set_kalman_cli.call_async(req)
        fut.add_done_callback(self.response_set_kalman)
    def response_set_kalman(self, fut):
        res = fut.result()
        with self.mtx:
            self.kalman_updated = True
        self.get_logger().info("*** KALMAN SET DONE ***")

    def request_est_wind(self): 
        """Retrieves kalman-estimated wind and resets the modeler for next throw. """
        req = InterceptData.Request()
        fut = self.wind_est_cli.call_async(req)
        fut.add_done_callback(self.response_est_wind)
    def response_est_wind(self, fut):
        res = fut.result()
        with self.mtx:
            self.est_wind = (
                float(res.wind_ax_guess), 
                float(res.wind_ay_guess), 
                float(res.wind_az_guess))
        self.get_logger().info("*** EST-WIND RECIEVED / DONE ***")

    def request_throw(self, seed: bool=True):
        """Calls a throw to start. Seeds a new random initial position/velocity and wind params if specified. """
        req = ThrowPlan.Request()
        req.update_seed = seed 
        fut = self.throw_cli.call_async(req)
        fut.add_done_callback(self.response_throw)
    def response_throw(self, fut):
        res = fut.result()
        with self.mtx:
            self.actual_wind = (
                float(res.ax), 
                float(res.ay),
                float(res.az))
        self.get_logger().info("*** THROW QUEUED ***")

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

    def on_joint_state(self, msg: JointState):
        """Tracks if robot is at ready/rest pose"""
        for p in msg.position:
            if abs(p) >= 0.05:
                self.at_ready_pose = False 
                return
        self.at_ready_pose = True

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
            # record catch for trial
            with self.mtx:
                self.closest_dist = round(d*100.0, 1)
                self.caught = True
                self.moved = True

        elif p[2] < self.ground_z:
            self.done = True
            self.get_logger().info(f'MISSED throw {self.throws}: closest {self.closest * 100:.1f} cm from cup center '
                                   f'({self.catches}/{self.throws} caught)')
            # record catch for trial
            with self.mtx:
                self.closest_dist = round(self.closest*100.0, 1)
                self.caught = False 
                self.moved = not self.at_ready_pose # away from start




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