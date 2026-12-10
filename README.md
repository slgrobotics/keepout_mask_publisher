Back to [Main Project Home](https://github.com/slgrobotics/articubot_one/wiki)

-----------------------

# Keepout Mask Publisher

**Contents:**

- [What is this package for?](#what-is-this-package-for)
- [Build and run](#build-and-run)
- [Polygon configuration](#polygon-configuration)
- [Nav2 integration](#nav2-integration)

-------------

## What is this package for?

A robot exploring a yard needs to know where it may drive. 
Give this package the corners of the allowed area and it draws a boundary on a grid that Nav2
can use to plan paths. For example, you can describe a test yard **using GPS coordinates** and keep the robot's planned paths inside it.

## Build and run

Use ROS 2 Lyrical with Nav2's Vector Object Server. From the workspace root:

```bash
source /opt/ros/lyrical/setup.bash
cd ~/robot_ws
colcon build --packages-select keepout_mask_publisher
source install/setup.bash
ros2 launch keepout_mask_publisher keepout_mask_publisher.launch.py \
  polygon_file:=/absolute/path/to/polygon.yaml

# For example, for Dragger robot in *test_patrol_world*:

ros2 launch keepout_mask_publisher keepout_mask_publisher.launch.py use_sim_time:=true \
  polygon_file:=$HOME/robot_ws/src/articubot_one/robots/dragger/config/keepout_test_patrol_world.yaml

```

Start a map publisher and the robot's localization stack. Pass
`use_sim_time:=true` with a simulated clock. The input map topic is `map` and
the expected frame defaults to `map`. Set `map_frame` when the map uses a
different frame. The launch starts Vector Object Server, Costmap Filter Info
Server, and their lifecycle manager.

## Polygon configuration

List the vertices in perimeter order. The final edge closes back to the first
vertex.

```yaml
keepout_mask_publisher:
  coordinate_mode: xy
  update_rate_hz: 2.0

keep_in_polygon:
  vertices:
    - {x: -2.0, y: -2.0}
    - {x: 10.0, y: -2.0}
    - {x: 10.0, y: 8.0}
    - {x: -2.0, y: 8.0}
```

> **Tip:** see example configuration **using GPS coordinates** [here](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/dragger/config/keepout_test_patrol_world.yaml)

XY coordinates are meters in the map frame. For GPS, set
`coordinate_mode: gps`, supply WGS84 `latitude` and `longitude` in degrees,
and optionally set `world_origin.elevation_m`. GPS mode calls `/fromLL` at
each refresh and uses the frame reported by `odometry/gps` to transform the
results into the map frame. The defaults are `xy` and 2 Hz.

## Nav2 integration

Enable `nav2_costmap_2d::KeepoutFilter` in the global and local costmaps and use
`keepout_costmap_filter_info` as its `filter_info_topic`. The info server
points both filters at `keepout_filter_mask`, where Vector Object Server
publishes full occupancy grids with lethal cells outside the polygon and
transparent cells inside.

-----------------------

Back to [Main Project Home](https://github.com/slgrobotics/articubot_one/wiki)
