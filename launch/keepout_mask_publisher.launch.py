"""Publish a Nav2 keepout mask from a configured keep-in polygon.

Build and source the workspace, then run alongside the robot's map and
localization stack:

    ros2 launch keepout_mask_publisher keepout_mask_publisher.launch.py \
        polygon_file:=/absolute/path/to/polygon.yaml

Pass map_frame:=<frame> if the map uses a frame other than map. Set use_sim_time
to match the localization stack. The adapter needs the map topic. GPS mode
also needs /fromLL and the frame reported on odometry/gps.

The launch activates Nav2's Vector Object Server and Costmap Filter Info
Server. Once the adapter submits the polygon, expect a full OccupancyGrid
on /keepout_filter_mask with lethal cells outside the polygon. The info
server advertises the mask on /keepout_costmap_filter_info for Nav2 costmaps
configured with KeepoutFilter.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    vector_server = 'keepout_vector_object_server'
    info_server = 'keepout_filter_info_server'
    mask_topic = 'keepout_filter_mask'
    map_frame = LaunchConfiguration('map_frame')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('polygon_file', description='Path to a keep-in polygon YAML file'),
        DeclareLaunchArgument('map_frame', default_value='map'),
        Node(
            package='nav2_map_server', executable='vector_object_server',
            name=vector_server, output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'map_topic': mask_topic,
                'global_frame_id': map_frame,
                'enforce_global_frame_id': True,
                'resolution': 0.05,
                'default_value': 100,
                'overlay_type': 0,
            }],
        ),
        Node(
            package='nav2_map_server', executable='costmap_filter_info_server',
            name=info_server, output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'type': 0,
                'filter_info_topic': 'keepout_costmap_filter_info',
                'mask_topic': mask_topic,
                'base': 0.0,
                'multiplier': 1.0,
            }],
        ),
        Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='keepout_lifecycle_manager', output='screen',
            parameters=[{'use_sim_time': use_sim_time, 'autostart': True,
                         'node_names': [vector_server, info_server]}],
        ),
        Node(
            package='keepout_mask_publisher', executable='run_keepout_mask_publisher.py',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time, 'map_frame': map_frame,
                         'polygon_file': LaunchConfiguration('polygon_file')}],
        ),
    ])
