Back to [Main Project Home](https://github.com/slgrobotics/articubot_one/wiki)

-----------------------

# Keepout Mask Publisher

**Contents:**

- [What is this package for?](#what-is-this-package-for)
- [Build and run](#build-and-run)
- [Polygon configuration](#polygon-configuration)
- [Nav2 integration](#nav2-integration)
- [Boundary distance publisher](#boundary-distance-publisher)
  - [Published topics](#published-topics)
- [Desktop tools](#desktop-tools)
  - [Desktop zone editor](#desktop-zone-editor)
  - [Image anchor viewer](#image-anchor-viewer)

-------------

## What is this package for?

A robot exploring a yard needs to know where it may drive.
Give this package the shape of the allowed area and it draws a boundary on a grid that Nav2
can use to plan paths. For example, you can describe a test yard **using GPS coordinates** and keep the robot's planned paths inside it.

You can also add keep-out zones inside the keep-in zone. Nav2's
`keepout_filter` applies each zone's cost when [planning routes](https://docs.nav2.org/rolling/tutorials/general_tutorials/navigation2_with_keepout_filter/navigation2_with_keepout_filter/).

Two ROS 2 nodes support this functionality.

- `keepout_mask_publisher` loads a YAML file and publishes a keepout mask for Nav2.
- `boundary_distance_publisher` loads the same YAML file and publishes the signed distance to the nearest boundary point and geometric return guidance.

Desktop tools help in editing the YAML file.

## Build and run

On Ubuntu, install the Python dependencies for both ROS nodes and desktop tools
with one command. ROS-specific Python modules and message packages come from
the ROS 2 Lyrical environment and the dependencies in `package.xml`.

```bash
sudo apt update
sudo apt install python3-tk python3-pil python3-pil.imagetk \
      python3-yaml python3-numpy python3-ruamel.yaml python3-shapely
```

Build the package with ROS 2 Lyrical and run the mask publisher with Nav2's
Vector Object Server. Pass `params_file:=/absolute/path/to/params.yaml` to
load ROS overrides for the mask publisher.

```bash
source /opt/ros/lyrical/setup.bash
cd ~/robot_ws
colcon build --packages-select keepout_mask_publisher
source install/setup.bash
ros2 launch keepout_mask_publisher keepout_mask_publisher.launch.py \
  polygon_file:=/absolute/path/to/polygon.yaml

# For Dragger in test_patrol_world, use the Articubot One wrapper.

ros2 launch articubot_one keepout_mask_publisher.launch.py use_sim_time:=true
```

The Articubot One wrapper uses Dragger's installed `keepout_test_patrol_world.yaml`
and `nav2_params.yaml` by default. Build and source `articubot_one` to use it.

Start a map publisher and the robot's localization stack. Pass
`use_sim_time:=true` with a simulated clock. The input map topic is `map` and
the expected frame defaults to `map`. Set `map_frame` when the map uses a
different frame. The launch starts two Vector Object Servers, the Costmap Filter Info
Server, and their lifecycle manager.

## Polygon configuration

List the vertices in perimeter order. The final edge closes back to the first
vertex.

```yaml
coordinate_mode: xy

keep_in_zone:
  name: Yard
  description: Outer yard boundary.
  shape: polygon
  opacity: 100
  vertices:
    - {x: -2.0, y: -2.0}
    - {x: 10.0, y: -2.0}
    - {x: 10.0, y: 8.0}
    - {x: -2.0, y: 8.0}

keep_out_zones:
  - name: Garden bed
    description: Leave room around the garden bed.
    shape: circle
    opacity: 60
    center: {x: 5.0, y: 3.0}
    radius_m: 1.5
```

> **Tip**
>
> - [Example configuration using GPS coordinates](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/dragger/config/keepout_test_patrol_world.yaml)
> - [Nav2 configuration example](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/dragger/config/nav2_params.yaml)

Provide one keep-in zone and zero or more keep-out zones. Every zone has a
unique name and a description. Either kind can be a polygon with
`vertices` or a circle with a `center` and `radius_m`.

XY coordinates are meters in the map frame. For GPS, set
`coordinate_mode: gps`, supply WGS84 `latitude` and `longitude` in degrees,
and optionally set `world_origin.elevation_m`. GPS mode calls `/fromLL` at
each refresh. Its response gives a point in meters without a frame ID. Both
nodes use `header.frame_id` from `odometry/gps` by default. Set the ROS
parameter `from_ll_frame` to the actual output frame of `/fromLL` when you
need to supply it explicitly. TF connects that frame to the configured map
frame when they differ. Each point can carry both coordinate pairs.
The selected mode applies to all zones, and radii are always in meters.
Set `coordinate_mode` at the top level of the site YAML. It defaults to `xy`.
The mask publisher's ROS parameter `update_rate_hz` defaults to 2 Hz.
`mask_padding_m` adds space around the raster bounds. It defaults to 5 m.
Dragger's ROS parameters set it to 3 m.

Opacity is an integer from 0 through 100. The keep-in opacity applies
outside its shape. A keep-out opacity applies inside its shape. Zero leaves
the underlying costmap alone, 100 is lethal, and overlaps use the highest
opacity.

## Nav2 integration

Enable `nav2_costmap_2d::KeepoutFilter` in the global and local costmaps and use
`keepout_costmap_filter_info` as its `filter_info_topic`. The info server
points both filters at `keepout_filter_mask`, where the publisher combines rasterized
zones into a full occupancy grid.

## Boundary distance publisher

Run `boundary_distance_publisher` alongside the robot's localization stack.
It measures the shortest horizontal distance from the robot's base-frame
origin to the perimeter of `keep_in_zone`. It supports polygons and circles
and uses the same XY or GPS coordinate mode as the mask publisher. The
node can run independently of the mask publisher.

After building and sourcing the workspace, run this example for Dragger
in simulation. Set `use_sim_time` to match the robot's clock.

```bash
ros2 run keepout_mask_publisher run_boundary_distance_publisher.py --ros-args \
  --params-file "$HOME/robot_ws/src/articubot_one/robots/dragger/config/nav2_params.yaml" \
  -p use_sim_time:=true \
  -p polygon_file:="$HOME/robot_ws/src/articubot_one/robots/dragger/config/keepout_test_patrol_world.yaml"
```

The node needs TF for the robot pose. The default `base_frame` is
`base_link` and the default `map_frame` is `map`. GPS mode also needs
`/fromLL` and uses the frame from `odometry/gps` unless you set
`from_ll_frame` explicitly. Set `publish_rate_hz` to change the default
10 Hz output rate. In GPS mode, the ROS parameter `gps_refresh_rate_hz`
defaults to 2 Hz.

### Published topics

| Topic | ROS message type | Meaning |
| --- | --- | --- |
| `/geofence/distance_to_boundary` | `std_msgs/msg/Float32` | Signed distance in meters. Positive inside, zero on the perimeter, negative outside. |
| `/geofence/vector_to_boundary` | `geometry_msgs/msg/Vector3Stamped` | Displacement in meters from the robot to the nearest point on the perimeter, expressed in `map_frame`. |
| `/geofence/return_goal` | `geometry_msgs/msg/PoseStamped` | Pose at the closest point in the 1 m inward inset, expressed in `map_frame`. Its yaw points from the robot toward the return point. |
| `/geofence/return_bearing` | `std_msgs/msg/Float32` | Direction from the robot to the return goal in degrees clockwise from north. 0° is north and 90° is east. |

The vector, goal, and bearing are published only while the signed distance
is negative. The goal and bearing also require enough room for a 1 m inset,
and the bearing requires a resolved north direction.
GPS mode derives true north by projecting a short line of constant longitude
through `/fromLL`. In XY mode, `world_origin.heading_deg` sets the compass
heading of the map's +Y axis, which points north by default. The return goal
is geometric guidance based solely on the keep-in perimeter.

## Desktop tools

Both scripts run directly with Python 3 on a desktop and work without ROS.
They use the Python dependencies installed above.

### Desktop zone editor

The desktop zone editor displays and edits the keep-in and keep-out zones
in a keepout YAML file.

<img width="1780" height="1177" alt="Desktop zone editor" src="https://github.com/user-attachments/assets/0d490ea0-9965-4d57-834f-51ddc397a4d4" />

```bash
python3 ~/robot_ws/src/keepout_mask_publisher/scripts/keepout_mask_viewer.py \
  ~/robot_ws/src/articubot_one/robots/dragger/config/keepout_test_patrol_world.yaml

# Or open another site.

python3 ~/robot_ws/src/keepout_mask_publisher/scripts/keepout_mask_viewer.py /absolute/path/to/keepout.yaml
```

Omit the path to reopen the most recently opened YAML or choose a file.
The editor remembers the window size, 1 m or 10 m grid spacing, and the last
file's zoom and map center in `~/.ros/keepout_mask_viewer.json`.

Select a zone in the sidebar. The editing toolbar provides these controls.

- **Edit** lets you drag a polygon corner, the radius handle on a circle,
  or the body of the selected zone to move it.
- **Split Edge** inserts a new vertex where you click near a selected polygon
  edge. Switch to **Edit** to move the new corner.
- **Add Square** and **Add Circle** create a keep-out zone. Drag from the center
  to set the square's half-width or the circle's radius.
- **Opacity** sets the selected zone's danger level after you click **Apply**.
- **Delete Zone** removes a selected keep-out zone. **Remove Corner** removes
  a vertex from a polygon when the resulting polygon is still valid.
- **Undo** or **Ctrl+Z** reverses edits made since the last open or save.

Use **Save As** to try edits on a copy. **Save** writes back to the open YAML.
Both retain comments and write edits in the configured coordinate mode. In GPS
mode, dragging works in local meters and saves WGS84 latitude and longitude.
When both coordinate pairs are present and the YAML supplies a geographic
origin, the editor updates both pairs. It removes alternate coordinates on
edited points when their reference is unavailable.

An optional `background_map` overlays a georeferenced image beneath the zones.
Set `map_image` to a path and specify two distinct `reference_points`, each
with zero-based image `x` and `y` and WGS84 `latitude` and `longitude`. The
viewer fits translation, rotation, and a uniform scale to the two points
and marks them with magenta crosses.
Relative image paths are resolved from the YAML directory. An XY view needs
a geographic `world_origin` to align the image.

### Image anchor viewer

For outdoor use, you can anchor a map image, such as a Google Maps screenshot,
to geographic coordinates with the image anchor viewer.

<img width="1434" height="844" alt="Image anchor viewer" src="https://github.com/user-attachments/assets/c31978db-8e11-45a6-9cb4-f50f2cfb852c" />

Use `scripts/image_viewer.py` to assign latitude and longitude to specific
pixels in the YAML's `background_map.map_image`.

```bash
python3 ~/robot_ws/src/keepout_mask_publisher/scripts/image_viewer.py

# Or open another site.

python3 ~/robot_ws/src/keepout_mask_publisher/scripts/image_viewer.py /absolute/path/to/keepout.yaml
```

The first command opens Dragger's `keepout_test_patrol_world.yaml` in
`~/robot_ws/src/articubot_one/robots/dragger/config/`. The viewer starts with
the image fitted to the window. Hover to read the zero-based pixel
coordinates in the bottom bar. Click a pixel, enter latitude and longitude
in decimal degrees, and click **Add anchor**. Select an existing anchor from
the list to update or remove it.

Click **Copy YAML** and replace the `reference_points` block under
`background_map` in the YAML. The image viewer leaves the source file
untouched. It can collect multiple anchors. The zone editor's image alignment
currently requires exactly two points, so choose the pair you want to use
when pasting for that editor.

-----------------------

Back to [Main Project Home](https://github.com/slgrobotics/articubot_one/wiki)
