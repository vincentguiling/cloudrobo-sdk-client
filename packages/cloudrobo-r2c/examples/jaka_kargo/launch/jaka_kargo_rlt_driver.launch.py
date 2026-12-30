"""k10_R robot host only: the rlt-mode robohub Driver with keyframe extrapolation on.

Same parameters as ``ros2 launch robohub hil_robot.launch.py mode:=rlt``, plus the
policy-buffer interpolation parameters.  The R2C adapter publishes one keyframe per
cloud step (15 Hz) stamped "now"; the Driver keeps interpolating towards the newest
keyframe and, for the time after it, extrapolates linearly from the last two keyframes
for at most ``interpolation_max_extrapolation_time`` seconds, so its servo tick
sees a continuous ramp instead of a 15 Hz staircase.

The policy tick defaults to 500 Hz (2 ms) instead of the Driver default of 125 Hz
(8 ms).  Each tick sends one ``edg_servo_j(..., step_num=1)`` sample, i.e. one 1 ms
servo step on the k10_R ECAT controller; at 8 ms per sample the measured joint
feedback showed a periodic ~112 ms speed ripple at constant commanded speed, which
disappears at 2 ms.

Usage (after sourcing ROS 2 and the k10_R workspace)::

    ros2 launch packages/cloudrobo-r2c/examples/jaka_kargo/launch/jaka_kargo_rlt_driver.launch.py \\
        robot_ip:=<controller IPv4> edg_local_ip:=<this host EDG IPv4>
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def create_nodes(context):
    for name in ('robot_ip', 'edg_local_ip'):
        if not LaunchConfiguration(name).perform(context).strip():
            raise ValueError(f'{name} must be set for this robot host')
    extrapolation = float(LaunchConfiguration('interpolation_max_extrapolation_time').perform(context))
    if extrapolation <= 0.0:
        raise ValueError('interpolation_max_extrapolation_time must be > 0: the R2C adapter '
                         'publishes 15 Hz keyframes stamped "now" and relies on the Driver '
                         'to extrapolate between them')
    driver_params = {
        name: ParameterValue(LaunchConfiguration(name), value_type=kind)
        for name, kind in [('robot_ip', str), ('edg_local_ip', str), ('edg_port', int)]}
    driver_params.update(
        robot_running_mode='teleop',
        allow_hil_dagger_direct=False,
        allow_hil_rl_cartesian=True,
        human_pose_command_timeout_ms=0,
        policy_compliance_calibration_path=LaunchConfiguration(
            'policy_compliance_calibration_path').perform(context),
        joint_move_timeout_sec=ParameterValue(
            LaunchConfiguration('joint_move_timeout_sec'), value_type=float),
        interpolation_frequency=ParameterValue(
            LaunchConfiguration('interpolation_frequency'), value_type=float),
        interpolation_buffer_size=ParameterValue(
            LaunchConfiguration('interpolation_buffer_size'), value_type=int),
        interpolation_max_extrapolation_time=extrapolation,
    )
    rmw = LaunchConfiguration('rmw_implementation').perform(context)
    env = {'RMW_IMPLEMENTATION': rmw,
           'ROS_DOMAIN_ID': LaunchConfiguration('ros_domain_id'),
           'ROS_LOCALHOST_ONLY': os.environ.get('ROS_LOCALHOST_ONLY', '0')}
    profile = LaunchConfiguration('dds_profile').perform(context)
    if profile:
        if profile.startswith('file://'):
            from urllib.parse import unquote, urlparse
            profile = unquote(urlparse(profile).path)
        if not os.path.isfile(profile):
            raise ValueError(f'DDS profile does not exist: {profile}')
        if rmw == 'rmw_cyclonedds_cpp':
            from pathlib import Path
            env['CYCLONEDDS_URI'] = Path(profile).resolve().as_uri()
        else:
            env.update(FASTRTPS_DEFAULT_PROFILES_FILE=profile, FASTDDS_DEFAULT_PROFILES_FILE=profile)
    driver = Node(package='robohub', executable='jaka_rlt_driver_node',
                  name='jaka_robot_driver', parameters=[driver_params],
                  additional_env=env, output='screen')
    handler = RegisterEventHandler(OnProcessExit(
        target_action=driver, on_exit=[EmitEvent(event=Shutdown(reason='HIL hardware node exited'))]))
    return [handler, driver]


def generate_launch_description():
    cyclone_default = os.environ.get('RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp') == 'rmw_cyclonedds_cpp'
    defaults = {
        'edg_port': '10010',
        'joint_move_timeout_sec': '120.0',
        'policy_compliance_calibration_path': os.path.join(
            get_package_share_directory('robohub'), 'config', 'test_servo_p_line.gravity.json'),
        # Policy keyframe buffer: 500 Hz servo tick (2 ms; 125 Hz/8 ms ripples on this
        # controller), keep the last 10 keyframes, and keep extrapolating for 100 ms
        # after the newest one (>= 1.5 cloud steps at 15 Hz).
        'interpolation_frequency': '500.0',
        'interpolation_buffer_size': '10',
        'interpolation_max_extrapolation_time': '0.1',
        'ros_domain_id': os.environ.get('ROS_DOMAIN_ID', '17'),
        'rmw_implementation': os.environ.get('RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp'),
        'dds_profile': (os.environ.get('CYCLONEDDS_URI', '') if cyclone_default
                        else os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE', '')),
    }
    return LaunchDescription([
        DeclareLaunchArgument('robot_ip', description='Robot controller wired IPv4'),
        DeclareLaunchArgument('edg_local_ip', description='This host wired EDG feedback IPv4'),
        *(DeclareLaunchArgument(name, default_value=value) for name, value in defaults.items()),
        OpaqueFunction(function=create_nodes),
    ])
