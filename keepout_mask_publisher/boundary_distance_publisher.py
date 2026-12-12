"""Publish the robot's nearest distance to the configured keep-in boundary.

Build and source the ROS 2 workspace, then run alongside the robot's TF and,
in GPS mode, robot_localization's /fromLL service.

    ros2 run keepout_mask_publisher run_boundary_distance_publisher.py \
        --ros-args -p polygon_file:=/absolute/path/to/keepout.yaml

Expect an unsigned distance in meters on /geofence/distance_to_boundary.
The distance is measured from the base frame origin to the perimeter. GPS mode
uses /fromLL coordinates and the matching robot pose from TF. XY mode uses
the map frame directly. Set use_sim_time to match the robot's clock.
"""

from contextlib import suppress
from math import hypot, isfinite
from pathlib import Path
from time import monotonic

from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from robot_localization.srv import FromLL
from std_msgs.msg import Float32
from tf2_ros import Buffer, TransformException, TransformListener
import yaml

from keepout_mask_publisher.keepout_mask_publisher import read_zone


def segment_distance(x, y, start, end):
    ax, ay = start
    dx, dy = end[0] - ax, end[1] - ay
    length_squared = dx * dx + dy * dy
    if length_squared == 0:
        return hypot(x - ax, y - ay)
    position = ((x - ax) * dx + (y - ay) * dy) / length_squared
    position = max(0.0, min(1.0, position))
    return hypot(x - (ax + position * dx), y - (ay + position * dy))


def boundary_distance(zone, points, x, y):
    if zone.shape == 'circle':
        cx, cy = points[0]
        return abs(hypot(x - cx, y - cy) - zone.radius_m)
    return min(segment_distance(x, y, start, end)
               for start, end in zip(points, points[1:] + points[:1]))


class BoundaryDistancePublisher(Node):
    def __init__(self):
        super().__init__('boundary_distance_publisher')
        filename = self.declare_parameter('polygon_file', '').value
        if not filename:
            raise ValueError('polygon_file must name a keepout zone YAML file')
        path = Path(filename).expanduser()
        config = yaml.safe_load(path.read_text(encoding='utf-8'))
        settings = config.get('keepout_mask_publisher', {})
        self.mode = self.declare_parameter(
            'coordinate_mode', settings.get('coordinate_mode', 'xy')).value
        if self.mode not in ('xy', 'gps'):
            raise ValueError('coordinate_mode must be xy or gps')
        self.zone = read_zone(config['keep_in_zone'], self.mode)
        self.map_frame = self.declare_parameter('map_frame', 'map').value
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        self.from_ll_frame = self.declare_parameter('from_ll_frame', '').value
        rate = self.declare_parameter('publish_rate_hz', 10.0).value
        refresh = self.declare_parameter(
            'gps_refresh_rate_hz', float(settings.get('update_rate_hz', 2.0))).value
        if not all(isfinite(value) and value > 0 for value in (rate, refresh)):
            raise ValueError('Publish and GPS refresh rates must be finite and positive')
        self.elevation = float(config.get('world_origin', {}).get('elevation_m', 0.0))
        if not isfinite(self.elevation):
            raise ValueError('elevation_m must be finite')

        self.get_logger().info(
            f'polygon_file={path}, coordinate_mode={self.mode}, keep_in_zone={self.zone}, '
            f'base_frame={self.base_frame}, map_frame={self.map_frame}, '
            f'from_ll_frame={self.from_ll_frame or "from odometry/gps"}, '
            f'elevation_m={self.elevation}, publish_rate_hz={rate}, gps_refresh_rate_hz={refresh}, '
            f'use_sim_time={self.get_parameter("use_sim_time").value}'
        )

        self.tf = Buffer(node=self)
        self.tf_listener = TransformListener(self.tf, self)
        self.publisher = self.create_publisher(Float32, '/geofence/distance_to_boundary', 10)
        self.boundary = None
        if self.mode == 'xy':
            self.boundary = self.map_frame, self.zone.points
        else:
            self.gps_frame = self.from_ll_frame
            self.pending = None
            self.gps_client = self.create_client(FromLL, '/fromLL')
            if not self.from_ll_frame:
                self.create_subscription(Odometry, 'odometry/gps', self.on_gps_odometry,
                                         qos_profile_sensor_data)
            self.create_timer(1.0 / refresh, self.refresh_gps)
        self.create_timer(1.0 / rate, self.publish_distance)

    def on_gps_odometry(self, msg):
        if msg.header.frame_id != self.gps_frame:
            self.gps_frame = msg.header.frame_id
            self.boundary = None
            self.cancel_gps_request()

    def cancel_gps_request(self):
        if self.pending is not None:
            future, self.pending = self.pending, None
            self.gps_client.remove_pending_request(future)
            future.cancel()

    def refresh_gps(self):
        if self.pending is not None:
            if monotonic() < self.gps_deadline:
                return
            self.cancel_gps_request()
            self.boundary = None
            self.get_logger().warning('/fromLL request timed out', throttle_duration_sec=5)
        if not self.gps_frame or not self.gps_client.service_is_ready():
            self.boundary = None
            self.get_logger().info('Waiting for /fromLL and its output frame', throttle_duration_sec=5)
            return
        self.request_point(self.gps_frame, [])

    def request_point(self, frame, points):
        latitude, longitude = self.zone.points[len(points)]
        request = FromLL.Request()
        request.ll_point.latitude = latitude
        request.ll_point.longitude = longitude
        request.ll_point.altitude = self.elevation
        self.gps_deadline = monotonic() + 3.0
        self.pending = self.gps_client.call_async(request)
        self.pending.add_done_callback(lambda future: self.on_projected(future, frame, points))

    def on_projected(self, future, frame, points):
        if future is not self.pending:
            return
        self.pending = None
        try:
            point = future.result().map_point
            if not (isfinite(point.x) and isfinite(point.y)):
                raise ValueError('/fromLL returned nonfinite coordinates')
            points.append((point.x, point.y))
            if len(points) < len(self.zone.points):
                self.request_point(frame, points)
                return
            if self.zone.shape == 'polygon' and len(set(points)) < 3:
                raise ValueError('/fromLL returned a collapsed polygon')
        except (RuntimeError, ValueError) as exc:
            self.boundary = None
            self.get_logger().warning(f'Boundary projection failed: {exc}', throttle_duration_sec=5)
            return
        self.boundary = frame, points

    def publish_distance(self):
        if self.boundary is None:
            return
        frame, points = self.boundary
        try:
            transform = self.tf.lookup_transform(frame, self.base_frame, Time())
        except TransformException as exc:
            self.get_logger().warning(f'Waiting for the robot pose: {exc}', throttle_duration_sec=5)
            return
        position = transform.transform.translation
        distance = boundary_distance(self.zone, points, position.x, position.y)
        if isfinite(distance):
            self.publisher.publish(Float32(data=distance))


def main():
    rclpy.init()
    node = None
    try:
        node = BoundaryDistancePublisher()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        with suppress(KeyboardInterrupt):
            if node is not None:
                node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
