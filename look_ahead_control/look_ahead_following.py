#!/usr/bin/env python3
"""Look-Ahead path following controller node (ROS2).

Ported from references/qgc_look_ahead.py (ROS1).
"""

import os
import signal
import threading

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rclpy.signals import SignalHandlerOptions

from pyproj import Proj

from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray, UInt16, UInt16MultiArray
from geometry_msgs.msg import Twist

from rcl_interfaces.msg import ParameterEvent
from bme_common_msgs.msg import AutoLog
from bme_common_msgs.msg import ControlParams
from bme_common_msgs.msg import GnssSolution
from bme_common_msgs.msg import MavModes

from tf_transformations import quaternion_from_euler
from tf_transformations import euler_from_quaternion
from tf_transformations import quaternion_multiply

# translation value
FORWARD_CONST = 1
BACKWARD_CONST = -1

# frequency [Hz]
FREQUENCY = 10
CONTROL_PARAMS_PERIOD_SEC = 10.0

# MAVLink number
MAV_CMD_NAV_WAYPOINT = 16
ARDUPILOT_AUTO_BASE = 217
ARDUPILOT_AUTO_CUSTOM = 10


class LookAheadFollowing(Node):
    def __init__(self):
        super().__init__('look_ahead_following')

        self.waypoint_x = []
        self.waypoint_y = []
        self.last_waypoint_x = 0.0
        self.last_waypoint_y = 0.0
        self.waypoint_seq = []
        self.waypoint_total_seq = 0
        self.x = 0.0
        self.y = 0.0
        self.q = np.empty(4)
        self.yaw = np.pi / 2
        self.prev_relative_bearing = 0.0
        self.ch1_pwm = 1500
        self.ch2_pwm = 1500
        self.ch3_pwm = 1500
        self.cte_integral = 0.0
        self.itow = 0.0
        self.rtk_status = 0
        self.movingbase_status = 0
        self.requested_mission_seq = None
        self.mission_seq_lock = threading.Lock()

        # Shutdown request from SIGINT/SIGTERM (see main()). The control
        # loop's Rate is kept so the request can wake a pending sleep.
        self._stop_requested = threading.Event()
        self._rate = None

        # mav_modes
        self.mission_start = False
        self.base_mode = 0
        self.custom_mode = 0

        # Declare parameters with defaults
        self.declare_parameter('Kp', 0.0)
        self.declare_parameter('Kcte', 0.0)
        self.declare_parameter('Ki_cte', 2.0)
        self.declare_parameter('Kd', 0.0)
        self.declare_parameter('look_ahead', 0.0)
        self.declare_parameter('pivot_threshold', 40.0)
        self.declare_parameter('cte_threshold', 0.1)
        self.declare_parameter('cte_i_limit', 1.5)
        self.declare_parameter('cte_i_active', 0.8)
        self.declare_parameter('cte_i_decay', 0.98)
        self.declare_parameter('wp_arrival_dist', 0.1)
        self.declare_parameter('wp_skip_dist', 0.8)
        self.declare_parameter('throttle_range', 250.0)
        self.declare_parameter('pivot_range', 250.0)
        self.declare_parameter('driver_mix', 0.0)
        self.declare_parameter('pwm_center', 1500.0)
        self.declare_parameter('pwm_min', 1000.0)
        self.declare_parameter('pwm_max', 2000.0)
        self.declare_parameter('steering_reverse', 0.0)
        self.declare_parameter('throttle_reverse', 0.0)
        self.declare_parameter('left_motor_reverse', 0.0)
        self.declare_parameter('right_motor_reverse', 0.0)
        self.declare_parameter('K_rudder', 0.0)
        self.declare_parameter('rudder_center', 1500.0)
        self.declare_parameter('rudder_min', 1000.0)
        self.declare_parameter('rudder_max', 2000.0)
        self.declare_parameter('rudder_reverse', 0.0)
        self.declare_parameter('cmd_vel_speed', 0.5)
        self.declare_parameter('cmd_vel_steer_scale', 0.002)
        self.declare_parameter('cmd_vel_pivot_rate', 0.5)
        self.declare_parameter('gnss_ofs_fwd', 0.0)
        self.declare_parameter('gnss_ofs_left', 0.0)
        self.declare_parameter('gnss_ofs_up', 0.0)
        self.declare_parameter('gnss_ofs_yaw', 0.0)
        self.declare_parameter('odom_source', 'odom')

        # Subscribers — select odometry source by parameter
        odom_source = self.get_parameter(
            'odom_source').get_parameter_value().string_value

        if odom_source == 'gnss':
            self.create_subscription(
                GnssSolution, '/gnss/solution', self.gnss_callback,
                QoSProfile(depth=1))
            self.get_logger().info("odom_source: /gnss/solution (GnssSolution)")
        else:
            self.create_subscription(
                Odometry, '/gnss_odom', self.odom_callback,
                QoSProfile(depth=1))
            self.get_logger().info("odom_source: /gnss_odom (Odometry)")

        # /mav/mission: Float64MultiArray [seq, total_seq, command, lat, lon]
        self.create_subscription(
            Float64MultiArray, '/mav/mission', self.load_waypoint,
            QoSProfile(depth=1000))

        self.create_subscription(
            MavModes, '/mav/modes', self.mav_modes_callback,
            QoSProfile(depth=1))

        self.create_subscription(
            UInt16, '/mav/mission_set_current',
            self.mission_set_current_callback, QoSProfile(depth=10))

        # Publishers
        self.auto_log_pub = self.create_publisher(
            AutoLog, '/auto_log', QoSProfile(depth=1))
        self.control_params_pub = self.create_publisher(
            ControlParams, '/control_params', QoSProfile(depth=1))

        self.rc_pwm_pub = self.create_publisher(
            UInt16MultiArray, '/rc_pwm', QoSProfile(depth=1))

        self.cmdvel_pub = self.create_publisher(
            Twist, '/cmd_vel', QoSProfile(depth=1))
        self.cmdvel = Twist()

        # Sync parameters from mavlink_bridge_node (QGC PARAM_SET)
        self.create_subscription(
            ParameterEvent, '/parameter_events',
            self.param_event_callback, QoSProfile(depth=10))

        self.control_params_timer = self.create_timer(
            CONTROL_PARAMS_PERIOD_SEC, self.publish_control_params)

        # Load saved QGC parameters at startup
        self._load_bridge_params()

    def odom_callback(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

        # vehicle's quaternion data in /odom (odometry of ROS message)
        self.q[0] = msg.pose.pose.orientation.x
        self.q[1] = msg.pose.pose.orientation.y
        self.q[2] = msg.pose.pose.orientation.z
        self.q[3] = msg.pose.pose.orientation.w

    def gnss_callback(self, msg):
        self.x = msg.utm_easting
        self.y = msg.utm_northing
        self.itow = float(msg.itow)
        self.rtk_status = msg.position_rtk_status
        self.movingbase_status = msg.heading_rtk_status

        # heading_deg (ENU: East=0, CCW positive) → quaternion
        heading_rad = msg.heading_deg * np.pi / 180.0
        self.q = quaternion_from_euler(0.0, 0.0, heading_rad)

    def load_waypoint(self, msg):
        """Load waypoint from Float64MultiArray [seq, total_seq, command, lat, lon]."""
        if len(msg.data) < 5:
            return

        seq = int(msg.data[0])
        total_seq = int(msg.data[1])
        command = int(msg.data[2])
        latitude = msg.data[3]
        longitude = msg.data[4]

        # UTM coordinate calculation
        if command == MAV_CMD_NAV_WAYPOINT:
            utmzone = int((longitude + 180) / 6) + 1
            convertor = Proj(proj='utm', zone=utmzone, ellps='WGS84')
            x, y = convertor(longitude, latitude)
            self.last_waypoint_x = x
            self.last_waypoint_y = y
        else:
            # if not MAV_CMD_NAV_WAYPOINT, use previous waypoint
            x = self.last_waypoint_x
            y = self.last_waypoint_y

        # if seq is 0, reset variables and receive the new mission
        if seq == 0:
            self.waypoint_x = []
            self.waypoint_y = []
            self.waypoint_seq = []
            with self.mission_seq_lock:
                self.requested_mission_seq = None

        self.waypoint_seq.append(seq)
        self.waypoint_total_seq = total_seq
        self.waypoint_x.append(x)
        self.waypoint_y.append(y)

        self.get_logger().info(
            f"WP {seq}/{total_seq} cmd={command} "
            f"lat={latitude:.7f} lon={longitude:.7f} "
            f"UTM=({x:.2f}, {y:.2f})")

    def mission_set_current_callback(self, msg):
        """Store QGC current mission item requests for the control loop."""
        requested_seq = int(msg.data)
        with self.mission_seq_lock:
            self.requested_mission_seq = requested_seq
        self.get_logger().info(
            f'MISSION_SET_CURRENT requested: seq={requested_seq}')

    def consume_requested_mission_seq(self, current_seq):
        """Apply a pending mission item switch and return the new loop seq."""
        with self.mission_seq_lock:
            requested_seq = self.requested_mission_seq
            self.requested_mission_seq = None

        if requested_seq is None:
            return current_seq

        if len(self.waypoint_x) < 2:
            self.get_logger().warn(
                f'MISSION_SET_CURRENT ignored before mission ready: '
                f'seq={requested_seq}')
            return current_seq

        target_seq = requested_seq
        if target_seq == 1 and len(self.waypoint_x) > 2:
            target_seq = 2

        if target_seq < 1 or target_seq >= len(self.waypoint_x):
            self.get_logger().warn(
                f'MISSION_SET_CURRENT ignored: seq={requested_seq} '
                f'target={target_seq} valid=1..{len(self.waypoint_x) - 1}')
            return current_seq

        if target_seq == current_seq:
            return current_seq

        self.cte_integral = 0.0
        self.prev_relative_bearing = 0.0
        self.get_logger().info(
            f'MISSION_SET_CURRENT applied: requested={requested_seq} '
            f'seq={target_seq}')
        return target_seq

    def _load_bridge_params(self):
        """Load saved QGC parameters from mavlink_bridge's persistence file."""
        from rclpy.parameter import Parameter
        path = os.path.expanduser('~/.ros/mavlink_bridge_params.yaml')
        if not os.path.exists(path):
            return
        try:
            with open(path) as f:
                for line in f:
                    line = line.strip()
                    if not line or ':' not in line:
                        continue
                    key, val_str = line.split(':', 1)
                    key = key.strip()
                    val_str = val_str.strip()
                    if self.has_parameter(key):
                        self.set_parameters([Parameter(
                            key, Parameter.Type.DOUBLE, float(val_str))])
                        self.get_logger().info(
                            f"param load: {key}={float(val_str)}")
        except Exception as e:
            self.get_logger().warn(f"Failed to load bridge params: {e}")

    def param_event_callback(self, msg):
        """Sync parameter changes from mavlink_bridge_node."""
        if msg.node != '/mavlink_bridge_node':
            return
        from rclpy.parameter import Parameter
        synced = False
        for param in msg.changed_parameters:
            if self.has_parameter(param.name):
                try:
                    self.set_parameters([Parameter(
                        param.name, Parameter.Type.DOUBLE,
                        param.value.double_value)])
                    synced = True
                    self.get_logger().info(
                        f"param sync: {param.name}={param.value.double_value}")
                except Exception:
                    pass
        if synced:
            self.publish_control_params()

    def _get_double_param(self, name):
        return self.get_parameter(name).get_parameter_value().double_value

    def publish_control_params(self):
        """Publish the current QGC-tunable control parameter snapshot."""
        msg = ControlParams()
        msg.stamp = self.get_clock().now().to_msg()

        msg.kp = self._get_double_param('Kp')
        msg.kcte = self._get_double_param('Kcte')
        msg.ki_cte = self._get_double_param('Ki_cte')
        msg.kd = self._get_double_param('Kd')
        msg.look_ahead = self._get_double_param('look_ahead')
        msg.pivot_threshold = self._get_double_param('pivot_threshold')
        msg.cte_threshold = self._get_double_param('cte_threshold')
        msg.cte_i_limit = self._get_double_param('cte_i_limit')
        msg.cte_i_active = self._get_double_param('cte_i_active')
        msg.cte_i_decay = self._get_double_param('cte_i_decay')
        msg.wp_arrival_dist = self._get_double_param('wp_arrival_dist')
        msg.wp_skip_dist = self._get_double_param('wp_skip_dist')

        msg.throttle_range = self._get_double_param('throttle_range')
        msg.pivot_range = self._get_double_param('pivot_range')
        msg.driver_mix = self._get_double_param('driver_mix')
        msg.pwm_center = self._get_double_param('pwm_center')
        msg.pwm_min = self._get_double_param('pwm_min')
        msg.pwm_max = self._get_double_param('pwm_max')
        msg.steering_reverse = self._get_double_param('steering_reverse')
        msg.throttle_reverse = self._get_double_param('throttle_reverse')
        msg.left_motor_reverse = self._get_double_param('left_motor_reverse')
        msg.right_motor_reverse = self._get_double_param('right_motor_reverse')

        msg.k_rudder = self._get_double_param('K_rudder')
        msg.rudder_center = self._get_double_param('rudder_center')
        msg.rudder_min = self._get_double_param('rudder_min')
        msg.rudder_max = self._get_double_param('rudder_max')
        msg.rudder_reverse = self._get_double_param('rudder_reverse')

        msg.cmd_vel_speed = self._get_double_param('cmd_vel_speed')
        msg.cmd_vel_steer_scale = self._get_double_param('cmd_vel_steer_scale')
        msg.cmd_vel_pivot_rate = self._get_double_param('cmd_vel_pivot_rate')

        msg.gnss_ofs_fwd = self._get_double_param('gnss_ofs_fwd')
        msg.gnss_ofs_left = self._get_double_param('gnss_ofs_left')
        msg.gnss_ofs_up = self._get_double_param('gnss_ofs_up')
        msg.gnss_ofs_yaw = self._get_double_param('gnss_ofs_yaw')

        self.control_params_pub.publish(msg)

    def mav_modes_callback(self, msg):
        self.mission_start = msg.mission_start
        self.base_mode = msg.base_mode
        self.custom_mode = msg.custom_mode
        self.get_logger().info(
            f"mav_modes: base={msg.base_mode} custom={msg.custom_mode} "
            f"start={msg.mission_start}",
            throttle_duration_sec=2.0)

    def control_publish(self, relative_bearing, translation, pid):
        """Compute cmd_vel and RC PWM independently from control values."""
        throttle_range = self.get_parameter(
            'throttle_range').get_parameter_value().double_value
        pivot_range = self.get_parameter(
            'pivot_range').get_parameter_value().double_value
        pivot_threshold = self.get_parameter(
            'pivot_threshold').get_parameter_value().double_value
        driver_mix = self.get_parameter(
            'driver_mix').get_parameter_value().double_value

        # Compute throttle and steering PWM deviation (us)
        if abs(relative_bearing) > pivot_threshold:
            # Pivot turn
            throttle = 0.0
            steering_us = pivot_range if relative_bearing >= 0 else -pivot_range
        else:
            # Normal drive: pid is directly in us
            throttle = float(translation)
            steering_us = pid

        # cmd_vel: independent computation for simulation
        cmd_vel_speed = self.get_parameter(
            'cmd_vel_speed').get_parameter_value().double_value
        cmd_vel_steer_scale = self.get_parameter(
            'cmd_vel_steer_scale').get_parameter_value().double_value
        cmd_vel_pivot_rate = self.get_parameter(
            'cmd_vel_pivot_rate').get_parameter_value().double_value
        if abs(relative_bearing) > pivot_threshold:
            self.cmdvel.linear.x = 0.0
            self.cmdvel.angular.z = cmd_vel_pivot_rate \
                if relative_bearing >= 0 else -cmd_vel_pivot_rate
        else:
            self.cmdvel.linear.x = cmd_vel_speed * float(translation)
            self.cmdvel.angular.z = float(steering_us * cmd_vel_steer_scale)
        self.cmdvel_pub.publish(self.cmdvel)

        # rc_pwm: hardware-specific channel assignment
        steering_reverse = self.get_parameter(
            'steering_reverse').get_parameter_value().double_value
        steer_sign = -1.0 if steering_reverse >= 0.5 else 1.0
        throttle_reverse = self.get_parameter(
            'throttle_reverse').get_parameter_value().double_value
        throttle_sign = -1.0 if throttle_reverse >= 0.5 else 1.0
        left_motor_reverse = self.get_parameter(
            'left_motor_reverse').get_parameter_value().double_value
        left_motor_sign = -1.0 if left_motor_reverse >= 0.5 else 1.0
        right_motor_reverse = self.get_parameter(
            'right_motor_reverse').get_parameter_value().double_value
        right_motor_sign = -1.0 if right_motor_reverse >= 0.5 else 1.0

        pwm_center = self.get_parameter(
            'pwm_center').get_parameter_value().double_value
        pwm_min = self.get_parameter(
            'pwm_min').get_parameter_value().double_value
        pwm_max = self.get_parameter(
            'pwm_max').get_parameter_value().double_value

        if driver_mix >= 0.5:
            # Passthrough: ch1=throttle, ch2=steering
            ch1_pwm = int(pwm_center
                          + throttle_sign * throttle * throttle_range)
            ch2_pwm = int(pwm_center
                          + steer_sign * steering_us)
        else:
            # Differential: ch1=left, ch2=right
            left_us = left_motor_sign * (
                throttle_sign * throttle * throttle_range
                - steer_sign * steering_us)
            right_us = right_motor_sign * (
                throttle_sign * throttle * throttle_range
                + steer_sign * steering_us)
            ch1_pwm = int(pwm_center
                          + left_us)
            ch2_pwm = int(pwm_center
                          + right_us)

        # Safety clamp
        ch1_pwm = max(int(pwm_min), min(int(pwm_max), ch1_pwm))
        ch2_pwm = max(int(pwm_min), min(int(pwm_max), ch2_pwm))

        # Rudder channel (ch3): pid * K_rudder
        k_rudder = self.get_parameter(
            'K_rudder').get_parameter_value().double_value
        rudder_center = self.get_parameter(
            'rudder_center').get_parameter_value().double_value
        rudder_min = self.get_parameter(
            'rudder_min').get_parameter_value().double_value
        rudder_max = self.get_parameter(
            'rudder_max').get_parameter_value().double_value
        rudder_reverse = self.get_parameter(
            'rudder_reverse').get_parameter_value().double_value
        rudder_sign = -1.0 if rudder_reverse >= 0.5 else 1.0

        rudder_us = steering_us * k_rudder
        ch3_pwm = int(rudder_center + rudder_sign * rudder_us)
        ch3_pwm = max(int(rudder_min), min(int(rudder_max), ch3_pwm))

        # Publish RC PWM (primary output)
        rc_msg = UInt16MultiArray()
        rc_msg.data = [ch1_pwm, ch2_pwm, ch3_pwm]
        self.rc_pwm_pub.publish(rc_msg)

        # Store for AutoLog
        self.ch1_pwm = ch1_pwm
        self.ch2_pwm = ch2_pwm
        self.ch3_pwm = ch3_pwm

    def request_stop(self):
        """Ask the control loop to exit; safe to call from a signal handler."""
        self._stop_requested.set()
        rate = self._rate
        if rate is not None:
            # Wakes a pending sleep even when the clock no longer advances
            # (e.g. /clock stopped in simulation).
            rate.destroy()

    def _running(self):
        return rclpy.ok() and not self._stop_requested.is_set()

    def _sleep(self, rate):
        """Sleep one control period unless a stop has been requested."""
        if self._stop_requested.is_set():
            return
        try:
            rate.sleep()
        except RuntimeError:
            # request_stop() destroyed the Rate while we were about to sleep.
            if not self._stop_requested.is_set():
                raise

    def loop(self):
        rate = self.create_rate(FREQUENCY)
        self._rate = rate
        seq = 1

        while self._running():
            # mission checker
            if self.waypoint_total_seq != len(self.waypoint_seq) \
                    or self.waypoint_total_seq == 0:
                seq = 1
                self.cte_integral = 0.0
                self.get_logger().info(
                    "mission_checker", throttle_duration_sec=1.0)
                self._sleep(rate)
                continue

            seq = self.consume_requested_mission_seq(seq)

            # mission_start checker (AUTO mode + ARM)
            if self.base_mode != ARDUPILOT_AUTO_BASE \
                    or self.custom_mode != ARDUPILOT_AUTO_CUSTOM:
                self.cte_integral = 0.0
                self.get_logger().info(
                    "mission_start_checker", throttle_duration_sec=1.0)
                self._sleep(rate)
                continue

            # if a specific variable exists, proceed
            try:
                pose_x = self.x
                pose_y = self.y
                front_q = np.array(self.q, dtype=float)
            except AttributeError as e:
                self.get_logger().warn(
                    f"AttributeError: {e}", throttle_duration_sec=1.0)
                self._sleep(rate)
                continue

            # get the parameters of look-ahead control
            kp = self.get_parameter('Kp').get_parameter_value().double_value
            kcte = self.get_parameter('Kcte').get_parameter_value().double_value
            look_ahead_dist = self.get_parameter(
                'look_ahead').get_parameter_value().double_value
            cte_threshold = self.get_parameter(
                'cte_threshold').get_parameter_value().double_value
            ki_cte = self.get_parameter(
                'Ki_cte').get_parameter_value().double_value
            cte_i_limit = max(0.0, self.get_parameter(
                'cte_i_limit').get_parameter_value().double_value)
            cte_i_active = max(0.0, self.get_parameter(
                'cte_i_active').get_parameter_value().double_value)
            cte_i_decay = self.get_parameter(
                'cte_i_decay').get_parameter_value().double_value
            cte_i_decay = min(1.0, max(0.0, cte_i_decay))
            pivot_threshold = self.get_parameter(
                'pivot_threshold').get_parameter_value().double_value
            wp_arrival_dist = self.get_parameter(
                'wp_arrival_dist').get_parameter_value().double_value
            wp_skip_dist = self.get_parameter(
                'wp_skip_dist').get_parameter_value().double_value

            # waypoint with xy coordinate origin adjust
            if seq == 0:
                wp_x_adj = self.waypoint_x[seq] - pose_x
                wp_y_adj = self.waypoint_y[seq] - pose_y
                pose_x_adj = 0.0
                pose_y_adj = 0.0
            else:
                wp_x_adj = self.waypoint_x[seq] - self.waypoint_x[seq - 1]
                wp_y_adj = self.waypoint_y[seq] - self.waypoint_y[seq - 1]
                pose_x_adj = pose_x - self.waypoint_x[seq - 1]
                pose_y_adj = pose_y - self.waypoint_y[seq - 1]

            # coordinate transformation of waypoint
            tf_angle = np.arctan2(wp_y_adj, wp_x_adj)
            wp_x_tf = (wp_x_adj * np.cos(-tf_angle)
                       - wp_y_adj * np.sin(-tf_angle))
            wp_y_tf = (wp_x_adj * np.sin(-tf_angle)
                       + wp_y_adj * np.cos(-tf_angle))

            # coordinate transformation of own position
            pose_x_tf = (pose_x_adj * np.cos(-tf_angle)
                         - pose_y_adj * np.sin(-tf_angle))
            pose_y_tf = (pose_x_adj * np.sin(-tf_angle)
                         + pose_y_adj * np.cos(-tf_angle))

            # coordinate transformation of own orientation
            tf_q = quaternion_from_euler(0, 0, tf_angle)
            front_q_tf = quaternion_multiply(
                (front_q[0], front_q[1], front_q[2], front_q[3]),
                (tf_q[0], tf_q[1], tf_q[2], -tf_q[3]))

            # inverted
            rear_q_tf = np.empty(4)
            rear_q_tf[0] = front_q_tf[0]
            rear_q_tf[1] = front_q_tf[1]
            rear_q_tf[2] = front_q_tf[3]
            rear_q_tf[3] = -front_q_tf[2]

            # calculate the target-angle (bearing) using look-ahead distance
            bearing = np.arctan2(-pose_y_tf, look_ahead_dist)
            bearing_q = quaternion_from_euler(0, 0, bearing)

            # calculate the minimal yaw error, and decide forward or backward
            front_steering_q = quaternion_multiply(
                (bearing_q[0], bearing_q[1], bearing_q[2], bearing_q[3]),
                (front_q_tf[0], front_q_tf[1], front_q_tf[2],
                 -front_q_tf[3]))
            rear_steering_q = quaternion_multiply(
                (bearing_q[0], bearing_q[1], bearing_q[2], bearing_q[3]),
                (rear_q_tf[0], rear_q_tf[1], rear_q_tf[2],
                 -rear_q_tf[3]))

            front_relative_bearing = (
                euler_from_quaternion(front_steering_q)[2] / np.pi * 180)
            rear_relative_bearing = (
                euler_from_quaternion(rear_steering_q)[2] / np.pi * 180)

            self.get_logger().info(
                f"front={front_relative_bearing:.1f} rear={rear_relative_bearing:.1f}"
                f" yaw={euler_from_quaternion(front_q)[2]/np.pi*180:.1f}"
                f" tf_ang={tf_angle/np.pi*180:.1f}",
                throttle_duration_sec=0.5)
            if abs(front_relative_bearing) >= abs(rear_relative_bearing):
                relative_bearing = rear_relative_bearing
                translation = BACKWARD_CONST
            elif abs(front_relative_bearing) < abs(rear_relative_bearing):
                relative_bearing = front_relative_bearing
                translation = FORWARD_CONST

            relative_bearing = front_relative_bearing
            translation = FORWARD_CONST

            # calculate the steering value
            cross_track_error = -pose_y_tf
            p_output = kp * relative_bearing
            cte_output = kcte * cross_track_error
            kd = self.get_parameter('Kd').get_parameter_value().double_value
            d_output = kd * (relative_bearing - self.prev_relative_bearing)
            self.prev_relative_bearing = relative_bearing

            is_pivot = abs(relative_bearing) > pivot_threshold
            if is_pivot:
                self.cte_integral *= cte_i_decay
            elif cte_i_active > 0.0 and abs(cross_track_error) <= cte_i_active:
                self.cte_integral += cross_track_error / FREQUENCY
            else:
                self.cte_integral *= cte_i_decay
            self.cte_integral = max(
                -cte_i_limit, min(cte_i_limit, self.cte_integral))
            i_output = ki_cte * self.cte_integral

            pid_value = p_output + d_output + i_output
            if abs(cross_track_error) < cte_threshold:
                pid_value += cte_output

            # publish rc_pwm (primary) and cmd_vel (derived)
            self.control_publish(relative_bearing, translation, pid_value)

            # publish auto_log
            auto_log_msg = AutoLog()
            auto_log_msg.stamp = self.get_clock().now().to_msg()
            auto_log_msg.itow = self.itow
            auto_log_msg.rtk_status = self.rtk_status
            auto_log_msg.movingbase_status = self.movingbase_status
            auto_log_msg.waypoint_seq = seq
            auto_log_msg.waypoint_start_x = \
                self.waypoint_x[seq - 1] if seq > 0 else 0.0
            auto_log_msg.waypoint_start_y = \
                self.waypoint_y[seq - 1] if seq > 0 else 0.0
            auto_log_msg.waypoint_end_x = self.waypoint_x[seq]
            auto_log_msg.waypoint_end_y = self.waypoint_y[seq]
            auto_log_msg.pose_x = pose_x
            auto_log_msg.pose_y = pose_y
            auto_log_msg.pose_yaw = float(
                euler_from_quaternion(front_q)[2] / np.pi * 180)
            auto_log_msg.tf_waypoint_x = float(wp_x_tf)
            auto_log_msg.tf_waypoint_y = float(wp_y_tf)
            auto_log_msg.tf_pose_x = float(pose_x_tf)
            auto_log_msg.tf_pose_y = float(pose_y_tf)
            auto_log_msg.cross_track_error = float(cross_track_error)
            auto_log_msg.kp = kp
            auto_log_msg.kcte = kcte
            auto_log_msg.ki_cte = ki_cte
            auto_log_msg.look_ahead_dist = look_ahead_dist
            auto_log_msg.cte_i_limit = cte_i_limit
            auto_log_msg.cte_i_active = cte_i_active
            auto_log_msg.cte_i_decay = cte_i_decay
            auto_log_msg.p_output = float(p_output)
            auto_log_msg.cte_output = float(cte_output)
            auto_log_msg.kd = kd
            auto_log_msg.d_output = float(d_output)
            auto_log_msg.i_output = float(i_output)
            auto_log_msg.relative_bearing = float(relative_bearing)
            auto_log_msg.linear_x = self.cmdvel.linear.x
            auto_log_msg.angular_z = self.cmdvel.angular.z
            auto_log_msg.ch1_pwm = self.ch1_pwm
            auto_log_msg.ch2_pwm = self.ch2_pwm
            auto_log_msg.ch3_pwm = self.ch3_pwm
            self.auto_log_pub.publish(auto_log_msg)

            # when reaching the look-ahead distance, read the next waypoint
            if (wp_x_tf - pose_x_tf) < wp_arrival_dist:
                pre_wp_x = self.waypoint_x[seq]
                pre_wp_y = self.waypoint_y[seq]
                seq = seq + 1
                self.cte_integral = 0.0
                try:
                    a = np.array([pre_wp_x, pre_wp_y])
                    b = np.array([self.waypoint_x[seq],
                                  self.waypoint_y[seq]])

                    if np.linalg.norm(a - b) < wp_skip_dist:
                        seq = seq + 1
                        self.cte_integral = 0.0
                except IndexError:
                    pass

            if seq >= len(self.waypoint_x):
                self.get_logger().info("mission_end — waiting for disarm")
                # Send stop + disarm trigger until bridge confirms disarm
                while self._running():
                    # Neutral PWM
                    pwm_center = int(self.get_parameter(
                        'pwm_center').get_parameter_value().double_value)
                    rudder_center = int(self.get_parameter(
                        'rudder_center').get_parameter_value().double_value)
                    rc_stop = UInt16MultiArray()
                    rc_stop.data = [pwm_center, pwm_center, rudder_center]
                    self.rc_pwm_pub.publish(rc_stop)
                    self.cmdvel.linear.x = 0.0
                    self.cmdvel.angular.z = 0.0
                    self.cmdvel_pub.publish(self.cmdvel)

                    # Trigger bridge auto-disarm
                    auto_log_msg = AutoLog()
                    auto_log_msg.stamp = self.get_clock().now().to_msg()
                    auto_log_msg.waypoint_seq = self.waypoint_total_seq + 1
                    self.auto_log_pub.publish(auto_log_msg)

                    # Wait until bridge publishes disarmed state
                    if self.base_mode != ARDUPILOT_AUTO_BASE:
                        break
                    self._sleep(rate)

                # Reset bridge current_seq to avoid immediate re-disarm
                auto_log_msg = AutoLog()
                auto_log_msg.stamp = self.get_clock().now().to_msg()
                auto_log_msg.waypoint_seq = 0
                self.auto_log_pub.publish(auto_log_msg)

                self.cte_integral = 0.0
                self.get_logger().info("disarmed — ready for re-arm")
                seq = 1
                continue

            self._sleep(rate)


def main(args=None):
    # Handle SIGINT/SIGTERM here instead of in rclpy: rclpy's handler shuts
    # the context down without waking the control loop's Rate, so the
    # process hung on SIGTERM (systemd stop) until it was killed.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = LookAheadFollowing()

    def handle_signal(signum, frame):
        node.request_stop()

    signal.signal(signal.SIGINT, handle_signal)
    signal.signal(signal.SIGTERM, handle_signal)

    # Spin in a separate thread to process subscription callbacks
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    try:
        node.loop()
    except KeyboardInterrupt:
        pass
    finally:
        node.get_logger().info("shutdown")
        executor.shutdown(timeout_sec=1.0)
        spin_thread.join(timeout=1.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
