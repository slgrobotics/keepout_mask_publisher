"""Publish a Nav2 keepout mask from configured keep-in and keep-out zones.

Build and source the workspace, then run alongside the robot's map and
localization stack:

    ros2 launch keepout_mask_publisher keepout_mask_publisher.launch.py \
        polygon_file:=/absolute/path/to/polygon.yaml

Pass map_frame:=<frame> if the map uses a frame other than map. Set use_sim_time
to match the localization stack. The adapter needs the map topic. GPS mode
also needs /fromLL and the frame reported on odometry/gps.

The launch activates two Nav2 Vector Object Servers and the Costmap Filter
Info Server. Expect a full OccupancyGrid on /keepout_filter_mask with costs
outside the keep-in zone and inside each keep-out zone. The info
server advertises the mask on /keepout_costmap_filter_info for Nav2 costmaps
configured with KeepoutFilter.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    vector_layers = ('keep_in', 'keep_out')
    vector_servers = [f'{layer}_vector_object_server' for layer in vector_layers]
    info_server = 'keepout_filter_info_server'
    mask_topic = 'keepout_filter_mask'
    map_frame = LaunchConfiguration('map_frame')

    def launch_mask_publisher(context):
        params_file = LaunchConfiguration('params_file').perform(context)
        parameters = [params_file] if params_file else []
        parameters.append({'use_sim_time': use_sim_time, 'map_frame': map_frame,
                           'polygon_file': LaunchConfiguration('polygon_file')})
        return [Node(
            package='keepout_mask_publisher', executable='run_keepout_mask_publisher.py',
            output='screen', parameters=parameters,
        )]

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('polygon_file', description='Path to a keepout zone YAML file'),
        DeclareLaunchArgument('map_frame', default_value='map'),
        DeclareLaunchArgument('params_file', default_value='',
                              description='Optional ROS parameter file for the mask publisher'),
        *(Node(
            package='nav2_map_server', executable='vector_object_server',
            name=server, output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'map_topic': f'{layer}_zone_raster',
                'global_frame_id': map_frame,
                'enforce_global_frame_id': True,
                'resolution': 0.05,
                'default_value': -1,
                'overlay_type': 1,
            }],
        ) for layer, server in zip(vector_layers, vector_servers)),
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
                         'node_names': [*vector_servers, info_server]}],
        ),
        OpaqueFunction(function=launch_mask_publisher),
    ])
