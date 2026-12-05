"""Live acquisition/detection/task nodes. Start standard robot bringup separately."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    names = dict(depth_topic='/camera/depth/image_raw', color_topic='/camera/color/image_raw',
                 info_topic='/camera/color/camera_info', simulated='false',
                 registration_verified='false', depth_error_bound_m='-1.0', registration_error_bound_m='-1.0', enable_tsdf='false',
                 allow_hardware='false')
    arguments = [DeclareLaunchArgument(k, default_value=v) for k, v in names.items()]
    capture = {k: LaunchConfiguration(k) for k in ('depth_topic', 'color_topic', 'info_topic')}
    for key in ('simulated', 'registration_verified', 'enable_tsdf'):
        capture[key] = ParameterValue(LaunchConfiguration(key), value_type=bool)
    capture['depth_error_bound_m'] = ParameterValue(LaunchConfiguration('depth_error_bound_m'), value_type=float)
    capture['registration_error_bound_m'] = ParameterValue(LaunchConfiguration('registration_error_bound_m'), value_type=float)
    ready = {'allow_hardware': ParameterValue(LaunchConfiguration('allow_hardware'), value_type=bool)}
    return LaunchDescription(arguments+[
        Node(package='tuwrc_stem_targets', executable='plant_capture', parameters=[capture], output='screen'),
        Node(package='tuwrc_stem_targets', executable='live_stem_detector', output='screen'),
        Node(package='tuwrc_stem_grasp', executable='stem_grasp_server', parameters=[ready], output='screen'),
        Node(package='tuwrc_stem_grasp', executable='harvest_coordinator', parameters=[ready], output='screen')])
