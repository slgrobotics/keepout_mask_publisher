"""Publish signed boundary distance and geometric return guidance.

Build and source the ROS 2 workspace, then run alongside the robot's TF and,
in GPS mode, robot_localization's /fromLL service.

    ros2 run keepout_mask_publisher run_boundary_distance_publisher.py \
        --ros-args -p polygon_file:=/absolute/path/to/keepout.yaml

Expect positive distances inside and negative distances outside in meters on
/geofence/distance_to_boundary. Outside, vector_to_boundary gives the nearest
point displacement in the map frame. return_goal is a map pose at least one
meter inside when the zone has enough room. return_bearing gives the direction
to that pose in degrees clockwise from north. GPS mode derives north using
/fromLL. XY mode uses world_origin.heading_deg, with +Y north at zero heading.
Set use_sim_time to match the robot's clock.
"""

from contextlib import suppress
from math import atan2, cos, degrees, hypot, isfinite, radians, sin
from pathlib import Path
from time import monotonic

from geometry_msgs.msg import Point, PoseStamped, Vector3Stamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from robot_localization.srv import FromLL
from shapely.geometry import Point as GeometryPoint, Polygon
from shapely.ops import nearest_points
from std_msgs.msg import Float32
from tf2_ros import Buffer, TransformException, TransformListener
import yaml

from keepout_mask_publisher.keepout_mask_publisher import read_zone, transform_point


RETURN_CLEARANCE_M = 1.0


class BoundaryGeometry:
    def __init__(self, zone, points):
        self.circle = zone.shape == 'circle'
        if self.circle:
            self.center = points[0]
            self.radius = zone.radius_m
        else:
            self.polygon = Polygon(points)
            if not self.polygon.is_valid:
                raise ValueError('The keep-in polygon is invalid')
            self.perimeter = self.polygon.boundary
            # An inward buffer handles concave vertices and multiple usable
            # pockets without assuming that an edge normal points into free area.
            self.inset = self.polygon.buffer(-RETURN_CLEARANCE_M, quad_segs=64)

    def evaluate(self, x, y):
        if self.circle:
            cx, cy = self.center
            length = hypot(x - cx, y - cy)
            signed = self.radius - length
            if signed >= 0:
                return signed, None, None
            ux, uy = (x - cx) / length, (y - cy) / length
            nearest = cx + ux * self.radius, cy + uy * self.radius
            inset_radius = self.radius - RETURN_CLEARANCE_M
            goal = (cx + ux * inset_radius, cy + uy * inset_radius) if inset_radius >= 0 else None
            return signed, nearest, goal

        pose = GeometryPoint(x, y)
        distance = self.perimeter.distance(pose)
        if distance == 0 or self.polygon.covers(pose):
            return distance, None, None
        nearest = nearest_points(pose, self.perimeter)[1]
        goal = None if self.inset.is_empty else nearest_points(pose, self.inset)[1]
        return -distance, (nearest.x, nearest.y), None if goal is None else (goal.x, goal.y)


def compass_bearing(dx, dy, north):
    nx, ny = north
    angle = atan2(dx * ny - dy * nx, dx * nx + dy * ny)
    bearing = degrees(angle) % 360.0
    # Float32 rounds values this close to 360 to the equivalent zero degrees.
    return 0.0 if bearing >= 359.999985 else bearing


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
        world_origin = config.get('world_origin') or {}
        self.elevation = float(world_origin.get('elevation_m', 0.0))
        xy_heading = float(world_origin.get('heading_deg', 0.0)) if self.mode == 'xy' else 0.0
        if not isfinite(xy_heading):
            raise ValueError('heading_deg must be finite')
        if not isfinite(self.elevation):
            raise ValueError('elevation_m must be finite')

        self.get_logger().info(
            f'polygon_file={path}, coordinate_mode={self.mode}, keep_in_zone={self.zone}, '
            f'base_frame={self.base_frame}, map_frame={self.map_frame}, '
            f'from_ll_frame={self.from_ll_frame or "from odometry/gps"}, '
            f'elevation_m={self.elevation}, publish_rate_hz={rate}, gps_refresh_rate_hz={refresh}, '
            f'xy_heading_deg={xy_heading}, return_clearance_m={RETURN_CLEARANCE_M}, '
            f'use_sim_time={self.get_parameter("use_sim_time").value}'
        )

        self.tf = Buffer(node=self)
        self.tf_listener = TransformListener(self.tf, self)
        self.publisher = self.create_publisher(Float32, '/geofence/distance_to_boundary', 10)
        self.vector_publisher = self.create_publisher(Vector3Stamped, '/geofence/vector_to_boundary', 10)
        self.goal_publisher = self.create_publisher(PoseStamped, '/geofence/return_goal', 10)
        self.bearing_publisher = self.create_publisher(Float32, '/geofence/return_bearing', 10)
        self.boundary = None
        if self.mode == 'xy':
            heading = radians(xy_heading)
            self.boundary = (
                self.map_frame, BoundaryGeometry(self.zone, self.zone.points),
                (sin(heading), cos(heading)),
            )
        else:
            latitude, longitude = self.zone.points[0]
            # Project a short meridian segment with the boundary to obtain
            # true north even when the GPS output frame is rotated.
            self.north_step = -0.0001 if latitude > 89.9999 else 0.0001
            self.gps_points = (*self.zone.points, (latitude + self.north_step, longitude))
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
        latitude, longitude = self.gps_points[len(points)]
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
            if len(points) < len(self.gps_points):
                self.request_point(frame, points)
                return
            geometry = BoundaryGeometry(self.zone, points[:-1])
            north_sign = 1 if self.north_step > 0 else -1
            north = tuple(north_sign * (b - a) for a, b in zip(points[0], points[-1]))
            if hypot(*north) < 1e-6:
                self.get_logger().warning('Could not resolve true north from /fromLL',
                                          throttle_duration_sec=5)
                north = None
        except (RuntimeError, ValueError) as exc:
            self.boundary = None
            self.get_logger().warning(f'Boundary projection failed: {exc}', throttle_duration_sec=5)
            return
        self.boundary = frame, geometry, north

    def publish_distance(self):
        if self.boundary is None:
            return
        frame, geometry, north = self.boundary
        try:
            transform = self.tf.lookup_transform(frame, self.base_frame, Time())
        except TransformException as exc:
            self.get_logger().warning(f'Waiting for the robot pose: {exc}', throttle_duration_sec=5)
            return
        position = transform.transform.translation
        if not (isfinite(position.x) and isfinite(position.y)):
            return
        distance, nearest, target = geometry.evaluate(position.x, position.y)
        if not isfinite(distance):
            return
        self.publisher.publish(Float32(data=distance))
        if nearest is None:
            return

        stamp = transform.header.stamp
        if frame == self.map_frame:
            map_position = Point(x=position.x, y=position.y)
            map_nearest = Point(x=nearest[0], y=nearest[1])
            map_target = Point(x=target[0], y=target[1]) if target is not None else None
        else:
            try:
                to_map = self.tf.lookup_transform(self.map_frame, frame, Time.from_msg(stamp))
            except TransformException as exc:
                self.get_logger().warning(f'Waiting for the return guidance transform: {exc}',
                                          throttle_duration_sec=5)
                return
            map_position = transform_point(Point(x=position.x, y=position.y), to_map)
            map_nearest = transform_point(Point(x=nearest[0], y=nearest[1]), to_map)
            map_target = (transform_point(Point(x=target[0], y=target[1]), to_map)
                          if target is not None else None)

        vector = Vector3Stamped()
        vector.header.stamp = stamp
        vector.header.frame_id = self.map_frame
        vector.vector.x = map_nearest.x - map_position.x
        vector.vector.y = map_nearest.y - map_position.y
        self.vector_publisher.publish(vector)

        if map_target is None:
            self.get_logger().warning('The keep-in zone has no one-meter inset for a return goal',
                                      throttle_duration_sec=5)
            return

        yaw = atan2(map_target.y - map_position.y, map_target.x - map_position.x)
        goal = PoseStamped()
        goal.header = vector.header
        goal.pose.position = Point(x=map_target.x, y=map_target.y)
        goal.pose.orientation.z = sin(yaw / 2)
        goal.pose.orientation.w = cos(yaw / 2)
        self.goal_publisher.publish(goal)

        if north is not None:
            bearing = compass_bearing(target[0] - position.x, target[1] - position.y, north)
            self.bearing_publisher.publish(Float32(data=bearing))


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
