Back to [Main Project Home](https://github.com/slgrobotics/articubot_one/wiki)

-----------------------

# Keepout Mask Publisher

**Contents:**

- [What is this package for?](#what-is-this-package-for)
- [Build and run](#build-and-run)
- [Polygon configuration](#polygon-configuration)
- [Nav2 integration](#nav2-integration)
- [Desktop tools](#desktop-tools)
  - [Desktop zone editor](#desktop-zone-editor)
  - [Image anchor viewer](#image-anchor-viewer)

-------------

## What is this package for?

A robot exploring a yard needs to know where it may drive. 
Give this package the shape of the allowed area and it draws a boundary on a grid that Nav2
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
different frame. The launch starts two Vector Object Servers, the Costmap Filter Info
Server, and their lifecycle manager.

## Polygon configuration

List the vertices in perimeter order. The final edge closes back to the first
vertex.

```yaml
keepout_mask_publisher:
  coordinate_mode: xy
  update_rate_hz: 2.0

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

> **Tip:** see example configuration **using GPS coordinates** [here](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/dragger/config/keepout_test_patrol_world.yaml)

Provide one keep-in zone and zero or more keep-out zones. Every zone has a
unique name and a description. Either kind can be a polygon with
`vertices` or a circle with a `center` and `radius_m`.

XY coordinates are meters in the map frame. For GPS, set
`coordinate_mode: gps`, supply WGS84 `latitude` and `longitude` in degrees,
and optionally set `world_origin.elevation_m`. GPS mode calls `/fromLL` at
each refresh and uses the frame reported by `odometry/gps` to transform the
results into the map frame. Each point can carry both coordinate pairs.
The selected mode applies to all zones, and radii are always in meters.
The defaults are `xy` and 2 Hz.

Opacity is an integer from 0 through 100. The keep-in opacity applies
outside its shape. A keep-out opacity applies inside its shape. Zero leaves
the underlying costmap alone, 100 is lethal, and overlaps use the highest
opacity.

## Nav2 integration

Enable `nav2_costmap_2d::KeepoutFilter` in the global and local costmaps and use
`keepout_costmap_filter_info` as its `filter_info_topic`. The info server
points both filters at `keepout_filter_mask`, where the publisher combines rasterized
zones into a full occupancy grid.

## Desktop tools

Both scripts run directly with Python 3 on a desktop and work without ROS.
On Ubuntu, install Tkinter, Pillow with its Tk adapter, and PyYAML:

```bash
sudo apt update
sudo apt install python3-tk python3-pil python3-pil.imagetk python3-yaml
```

The zone editor also uses NumPy for drawing and ruamel.yaml for
comment-preserving saves:

```bash
sudo apt install python3-numpy python3-ruamel.yaml
```

Run the examples below from the `keepout_mask_publisher` package directory.

### Desktop zone editor

```bash
python3 scripts/keepout_mask_viewer.py /absolute/path/to/keepout.yaml
```

Omit the path to reopen the most recently opened YAML or choose a file.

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
viewer fits translation, rotation, and a uniform scale to the two points.
Relative image paths are resolved from the YAML directory. An XY view needs
a geographic `world_origin` to align the image.

### Image anchor viewer

Use `scripts/image_viewer.py` to assign latitude and longitude to specific
pixels in the YAML's `background_map.map_image`.

```bash
python3 scripts/image_viewer.py
python3 scripts/image_viewer.py /absolute/path/to/keepout.yaml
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
