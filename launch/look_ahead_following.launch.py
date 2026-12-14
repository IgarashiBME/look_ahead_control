"""Launch file for look_ahead_following node."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Topic remapping arguments
    gnss_odom_topic = LaunchConfiguration('gnss_odom_topic')
    gnss_topic = LaunchConfiguration('gnss_topic')
    mission_topic = LaunchConfiguration('mission_topic')
    modes_topic = LaunchConfiguration('modes_topic')
    rc_pwm_topic = LaunchConfiguration('rc_pwm_topic')
    cmd_vel_topic = LaunchConfiguration('cmd_vel_topic')
    auto_log_topic = LaunchConfiguration('auto_log_topic')

    return LaunchDescription([
        # Topic arguments
        DeclareLaunchArgument(
            'gnss_odom_topic', default_value='/gnss_odom',
            description='Odometry topic (used when odom_source=odom)'),
        DeclareLaunchArgument(
            'gnss_topic', default_value='/gnss/solution',
            description='GNSS topic (used when odom_source=gnss)'),
        DeclareLaunchArgument(
            'mission_topic', default_value='/mav/mission',
            description='MAVLink mission waypoint topic'),
        DeclareLaunchArgument(
            'modes_topic', default_value='/mav/modes',
            description='MAVLink modes topic'),
        DeclareLaunchArgument(
            'rc_pwm_topic', default_value='/rc_pwm',
            description='RC PWM output topic'),
        DeclareLaunchArgument(
            'cmd_vel_topic', default_value='/cmd_vel',
            description='Velocity command output topic'),
        DeclareLaunchArgument(
            'auto_log_topic', default_value='/auto_log',
            description='Telemetry log output topic'),

        # Rosbag recorder arguments
        DeclareLaunchArgument(
            'enable_bag_record', default_value='true',
            description='Enable automatic rosbag recording'),
        DeclareLaunchArgument(
            'bag_output_dir', default_value='~/rosbag2',
            description='Directory to save rosbag files'),
        DeclareLaunchArgument(
            'exclude_topics', default_value='',
            description='Regex pattern for topics to exclude from recording'),

        # Control parameters
        DeclareLaunchArgument('Kp', default_value='0.0'),
        DeclareLaunchArgument('Kcte', default_value='0.0'),
        DeclareLaunchArgument('Ki_cte', default_value='2.0'),
        DeclareLaunchArgument('Kd', default_value='0.0'),
        DeclareLaunchArgument('look_ahead', default_value='0.0'),
        DeclareLaunchArgument('pivot_threshold', default_value='40.0'),
        DeclareLaunchArgument('cte_threshold', default_value='0.1'),
        DeclareLaunchArgument('cte_i_limit', default_value='1.5'),
        DeclareLaunchArgument('cte_i_active', default_value='0.8'),
        DeclareLaunchArgument('cte_i_decay', default_value='0.98'),
        DeclareLaunchArgument('wp_arrival_dist', default_value='0.1'),
        DeclareLaunchArgument('wp_skip_dist', default_value='0.8'),

        # Output parameters
        DeclareLaunchArgument('throttle_range', default_value='250.0'),
        DeclareLaunchArgument('pivot_range', default_value='250.0'),
        DeclareLaunchArgument('driver_mix', default_value='0.0'),
        DeclareLaunchArgument('pwm_center', default_value='1500.0'),
        DeclareLaunchArgument('pwm_min', default_value='1000.0'),
        DeclareLaunchArgument('pwm_max', default_value='2000.0'),
        DeclareLaunchArgument('steering_reverse', default_value='0.0'),
        DeclareLaunchArgument('throttle_reverse', default_value='0.0'),
        DeclareLaunchArgument('left_motor_reverse', default_value='0.0'),
        DeclareLaunchArgument('right_motor_reverse', default_value='0.0'),
        DeclareLaunchArgument('K_rudder', default_value='0.0'),
        DeclareLaunchArgument('rudder_center', default_value='1500.0'),
        DeclareLaunchArgument('rudder_min', default_value='1000.0'),
        DeclareLaunchArgument('rudder_max', default_value='2000.0'),
        DeclareLaunchArgument('rudder_reverse', default_value='0.0'),
        DeclareLaunchArgument('cmd_vel_speed', default_value='0.5'),
        DeclareLaunchArgument('cmd_vel_steer_scale', default_value='0.002'),
        DeclareLaunchArgument('cmd_vel_pivot_rate', default_value='0.5'),
        # Backward driving (differential output only; 0.0 keeps forward only)
        DeclareLaunchArgument('allow_backward', default_value='0.0'),
        DeclareLaunchArgument('direction_hysteresis', default_value='15.0'),
        DeclareLaunchArgument('backward_scale', default_value='1.0'),

        # Other parameters
        DeclareLaunchArgument('odom_source', default_value='gnss'),

        Node(
            package='look_ahead_control',
            executable='look_ahead_following',
            name='look_ahead_following',
            remappings=[
                ('/gnss_odom', gnss_odom_topic),
                ('/gnss/solution', gnss_topic),
                ('/mav/mission', mission_topic),
                ('/mav/modes', modes_topic),
                ('/rc_pwm', rc_pwm_topic),
                ('/cmd_vel', cmd_vel_topic),
                ('/auto_log', auto_log_topic),
            ],
            parameters=[{
                'Kp': LaunchConfiguration('Kp'),
                'Kcte': LaunchConfiguration('Kcte'),
                'Ki_cte': LaunchConfiguration('Ki_cte'),
                'Kd': LaunchConfiguration('Kd'),
                'look_ahead': LaunchConfiguration('look_ahead'),
                'pivot_threshold': LaunchConfiguration('pivot_threshold'),
                'cte_threshold': LaunchConfiguration('cte_threshold'),
                'cte_i_limit': LaunchConfiguration('cte_i_limit'),
                'cte_i_active': LaunchConfiguration('cte_i_active'),
                'cte_i_decay': LaunchConfiguration('cte_i_decay'),
                'wp_arrival_dist': LaunchConfiguration('wp_arrival_dist'),
                'wp_skip_dist': LaunchConfiguration('wp_skip_dist'),
                'throttle_range': LaunchConfiguration('throttle_range'),
                'pivot_range': LaunchConfiguration('pivot_range'),
                'driver_mix': LaunchConfiguration('driver_mix'),
                'pwm_center': LaunchConfiguration('pwm_center'),
                'pwm_min': LaunchConfiguration('pwm_min'),
                'pwm_max': LaunchConfiguration('pwm_max'),
                'steering_reverse': LaunchConfiguration('steering_reverse'),
                'throttle_reverse': LaunchConfiguration('throttle_reverse'),
                'left_motor_reverse': LaunchConfiguration('left_motor_reverse'),
                'right_motor_reverse': LaunchConfiguration('right_motor_reverse'),
                'K_rudder': LaunchConfiguration('K_rudder'),
                'rudder_center': LaunchConfiguration('rudder_center'),
                'rudder_min': LaunchConfiguration('rudder_min'),
                'rudder_max': LaunchConfiguration('rudder_max'),
                'rudder_reverse': LaunchConfiguration('rudder_reverse'),
                'cmd_vel_speed': LaunchConfiguration('cmd_vel_speed'),
                'cmd_vel_steer_scale': LaunchConfiguration('cmd_vel_steer_scale'),
                'cmd_vel_pivot_rate': LaunchConfiguration('cmd_vel_pivot_rate'),
                'allow_backward': LaunchConfiguration('allow_backward'),
                'direction_hysteresis':
                    LaunchConfiguration('direction_hysteresis'),
                'backward_scale': LaunchConfiguration('backward_scale'),
                'odom_source': LaunchConfiguration('odom_source'),
            }],
            output='screen',
        ),

        Node(
            condition=IfCondition(
                LaunchConfiguration('enable_bag_record')),
            package='look_ahead_control',
            executable='rosbag_recorder',
            name='rosbag_recorder',
            remappings=[
                ('/mav/modes', modes_topic),
            ],
            parameters=[{
                'bag_output_dir':
                    LaunchConfiguration('bag_output_dir'),
                'exclude_topics':
                    LaunchConfiguration('exclude_topics'),
            }],
            output='screen',
        ),
    ])
