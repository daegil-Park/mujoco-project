from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    surface_type = LaunchConfiguration('surface_type')
    mesh_path = LaunchConfiguration('mesh_path')
    standoff = LaunchConfiguration('standoff')
    tool_axis = LaunchConfiguration('tool_axis')
    publish_rate_hz = LaunchConfiguration('publish_rate_hz')
    save_txt_path = LaunchConfiguration('save_txt_path')
    waypoints_topic = LaunchConfiguration('waypoints_topic')
    path_topic = LaunchConfiguration('path_topic')
    frame_id = LaunchConfiguration('frame_id')
    w_dist = LaunchConfiguration('w_dist')
    w_rot = LaunchConfiguration('w_rot')
    max_2opt_iter = LaunchConfiguration('max_2opt_iter')
    smooth_window = LaunchConfiguration('smooth_window')
    publish_marker = LaunchConfiguration('publish_marker')

    return LaunchDescription([
        DeclareLaunchArgument(
            'surface_type',
            default_value='flat',
            description="Surface type: 'flat' or 'mesh'"
        ),
        DeclareLaunchArgument(
            'mesh_path',
            default_value='',
            description='Path to surface mesh when surface_type=mesh'
        ),
        DeclareLaunchArgument(
            'standoff',
            default_value='0.0',
            description='Offset along surface normal [m]'
        ),
        DeclareLaunchArgument(
            'tool_axis',
            default_value='+Z',
            description="Tool axis (+Z/-Z/+X/-X/+Y/-Y)"
        ),
        DeclareLaunchArgument(
            'publish_rate_hz',
            default_value='5.0',
            description='Waypoint republish rate [Hz]'
        ),
        DeclareLaunchArgument(
            'save_txt_path',
            default_value='~/waypoints.txt',
            description='Where to save generated waypoints (txt)'
        ),
        DeclareLaunchArgument(
            'waypoints_topic',
            default_value='/cvt_sampler_node/waypoints',
            description='Topic for generated waypoints'
        ),
        DeclareLaunchArgument(
            'path_topic',
            default_value='/path_planner_node/planned_path',
            description='Topic for planned path output'
        ),
        DeclareLaunchArgument(
            'frame_id',
            default_value='map',
            description='Frame id used by planner outputs'
        ),
        DeclareLaunchArgument(
            'w_dist',
            default_value='1.0',
            description='Path planner distance weight [cost/m]'
        ),
        DeclareLaunchArgument(
            'w_rot',
            default_value='0.1',
            description='Path planner rotation weight [cost/rad]'
        ),
        DeclareLaunchArgument(
            'max_2opt_iter',
            default_value='50',
            description='2-opt iteration cap'
        ),
        DeclareLaunchArgument(
            'smooth_window',
            default_value='0',
            description='Odd window size for moving-average smoothing (0=off)'
        ),
        DeclareLaunchArgument(
            'publish_marker',
            default_value='true',
            description='Publish visualization marker for RViz'
        ),

        Node(
            package='urp_cvt_sampling',
            executable='cvt_sampler_node',
            name='cvt_sampler_node',
            output='screen',
            parameters=[{
                'surface_type': surface_type,
                'mesh_path': mesh_path,
                'standoff': standoff,
                'tool_axis': tool_axis,
                'publish_rate_hz': publish_rate_hz,
                'save_txt_path': save_txt_path,
            }]
        ),
        Node(
            package='urp_cvt_sampling',
            executable='path_planner_node',
            name='path_planner_node',
            output='screen',
            parameters=[{
                'waypoints_topic': waypoints_topic,
                'path_topic': path_topic,
                'frame_id': frame_id,
                'w_dist': w_dist,
                'w_rot': w_rot,
                'max_2opt_iter': max_2opt_iter,
                'smooth_window': smooth_window,
                'publish_marker': publish_marker,
            }]
        )
    ])
