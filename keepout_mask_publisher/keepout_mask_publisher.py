"""Update a Nav2 keepout mask from YAML zones rasterized by Vector Object Server.

Run with the robot's SLAM and localization stack sourced and running, then start publisher - for example, with:

    ros2 launch keepout_mask_publisher keepout_mask_publisher.launch.py use_sim_time:=true \
          polygon_file:=$HOME/robot_ws/src/articubot_one/robots/dragger/config/keepout_test_patrol_world.yaml


The node publishes keepout_filter_mask when the map and coordinates are ready.
"""

from array import array
from contextlib import suppress
from dataclasses import dataclass
from math import floor, isfinite
from pathlib import Path
from time import monotonic
from uuid import NAMESPACE_URL, uuid5

from geometry_msgs.msg import Point, Point32, PointStamped, TransformStamped
from nav2_msgs.msg import CircleObject, PolygonObject
from nav2_msgs.srv import AddShapes
from nav_msgs.msg import OccupancyGrid, Odometry
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from robot_localization.srv import FromLL
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformException, TransformListener
from unique_identifier_msgs.msg import UUID
import yaml


def shape_id(name):
    return UUID(uuid=list(uuid5(NAMESPACE_URL, f'keepout_mask_publisher/{name}').bytes))


def transform_point(point, transform):
    return do_transform_point(PointStamped(point=point), transform).point


@dataclass(frozen=True)
class Zone:
    name: str
    description: str
    shape: str
    opacity: int
    points: tuple[tuple[float, float], ...]
    radius_m: float = 0.0


def read_zone(raw, mode):
    name = raw['name']
    description = raw['description']
    if any(not isinstance(value, str) or not value.strip() for value in (name, description)):
        raise ValueError('Every zone needs a nonempty name and description')
    shape = raw['shape']
    opacity = raw['opacity']
    if type(opacity) is not int or not 0 <= opacity <= 100:
        raise ValueError(f'{name}: opacity must be an integer from 0 to 100')
    if shape == 'circle':
        radius = float(raw['radius_m'])
        if not isfinite(radius) or radius <= 0:
            raise ValueError(f'{name}: radius_m must be finite and positive')
        points = [raw['center']]
    elif shape == 'polygon':
        radius = 0.0
        points = raw['vertices']
    else:
        raise ValueError(f'{name}: shape must be polygon or circle')
    keys = ('latitude', 'longitude') if mode == 'gps' else ('x', 'y')
    coordinates = tuple(tuple(float(point[key]) for key in keys) for point in points)
    if not all(isfinite(value) for point in coordinates for value in point):
        raise ValueError(f'{name}: coordinates must be finite')
    if mode == 'gps' and any(abs(lat) > 90 or abs(lon) > 180 for lat, lon in coordinates):
        raise ValueError(f'{name}: invalid latitude or longitude')
    if shape == 'polygon' and len(set(coordinates)) < 3:
        raise ValueError(f'{name}: a polygon needs three distinct vertices')
    return Zone(name, description, shape, opacity, coordinates, radius)


class KeepoutMaskPublisher(Node):
    def __init__(self):
        super().__init__('keepout_mask_publisher')
        filename = self.declare_parameter('polygon_file', '').value
        if not filename:
            raise ValueError('polygon_file must name a keepout zone YAML file')
        path = Path(filename).expanduser()
        config = yaml.safe_load(path.read_text())
        settings = config.get('keepout_mask_publisher', {})
        self.mode = self.declare_parameter(
            'coordinate_mode', settings.get('coordinate_mode', 'xy')).value
        if self.mode not in ('xy', 'gps'):
            raise ValueError('coordinate_mode must be xy or gps')

        rate = self.declare_parameter(
            'update_rate_hz', float(settings.get('update_rate_hz', 2.0))).value
        if not isfinite(rate) or rate <= 0:
            raise ValueError('update_rate_hz must be finite and positive')

        self.from_ll_frame = self.declare_parameter('from_ll_frame', '').value
        self.map_frame = self.declare_parameter('map_frame', 'map').value
        self.padding = self.declare_parameter('mask_padding_m', 5.0).value
        if not isfinite(self.padding) or self.padding < 1.0:
            raise ValueError('mask_padding_m must be finite and at least 1 m')

        self.keep_in = read_zone(config['keep_in_zone'], self.mode)
        keep_out_zones = config.get('keep_out_zones', [])
        if not isinstance(keep_out_zones, list):
            raise ValueError('keep_out_zones must be a list')
        self.keep_out = [read_zone(zone, self.mode) for zone in keep_out_zones]
        self.zones = [self.keep_in, *self.keep_out]
        if len({zone.name for zone in self.zones}) != len(self.zones):
            raise ValueError('Zone names must be unique')
        self.points = [point for zone in self.zones for point in zone.points]

        self.elevation = float(config.get('world_origin', {}).get('elevation_m', 0.0))
        if not isfinite(self.elevation):
            raise ValueError('elevation_m must be finite')

        self.map_bounds = None
        self.gps_frame = None
        self.pending = []
        self.pending_clients = []
        self.rasters = None
        self.rasters_accepted = False
        self.raster_token = 0
        self.deadline = 0.0
        self.reported_success = False

        self.get_logger().info(
            f'polygon_file={path}, world={config.get("world")}, coordinate_mode={self.mode}, '
            f'zones={self.zones}, update_rate_hz={rate}, '
            f'map_frame={self.map_frame}, mask_padding_m={self.padding}, '
            f'from_ll_frame={self.from_ll_frame or "from odometry/gps"}, '
            f'elevation_m={self.elevation}, use_sim_time={self.get_parameter("use_sim_time").value}'
        )

        self.create_subscription(
            OccupancyGrid, 'map', self.on_map,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        mask_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.mask_publisher = self.create_publisher(OccupancyGrid, 'keepout_filter_mask', mask_qos)
        self.vector_clients = []
        for layer in ('keep_in', 'keep_out'):
            self.vector_clients.append(
                self.create_client(AddShapes, f'{layer}_vector_object_server/add_shapes'))
            self.create_subscription(
                OccupancyGrid, f'{layer}_zone_raster',
                lambda msg, layer=layer: self.on_raster(layer, msg), mask_qos)

        if self.mode == 'gps':
            self.geo_client = self.create_client(FromLL, '/fromLL')
            self.tf = Buffer(node=self)
            self.tf_listener = TransformListener(self.tf, self)
            if not self.from_ll_frame:
                self.create_subscription(Odometry, 'odometry/gps', self.on_gps_odometry,
                                         qos_profile_sensor_data)
        self.create_timer(1.0 / rate, self.update)

    def on_map(self, msg):
        if msg.header.frame_id != self.map_frame or not msg.info.width or not msg.info.height:
            self.map_bounds = None
            return
        origin = TransformStamped()
        pose = msg.info.origin
        origin.transform.translation.x = pose.position.x
        origin.transform.translation.y = pose.position.y
        origin.transform.translation.z = pose.position.z
        origin.transform.rotation = pose.orientation
        width = msg.info.width * msg.info.resolution
        height = msg.info.height * msg.info.resolution
        self.map_bounds = [
            transform_point(Point(x=x, y=y), origin)
            for x, y in ((0.0, 0.0), (width, 0.0), (width, height), (0.0, height))
        ]

    def on_gps_odometry(self, msg):
        self.gps_frame = msg.header.frame_id

    def update(self):
        if self.pending or self.rasters is not None:
            if monotonic() >= self.deadline:
                pending, self.pending = self.pending, []
                self.rasters = None
                for client, future in zip(self.pending_clients, pending):
                    client.remove_pending_request(future)
                    future.cancel()
                self.get_logger().warning('Keepout service or raster response timed out', throttle_duration_sec=5)
            return
        if self.map_bounds is None or not all(client.service_is_ready() for client in self.vector_clients):
            self.get_logger().info(
                'Waiting for map and Vector Object Servers', throttle_duration_sec=5)
            return
        if self.mode == 'xy':
            self.send_shapes([Point32(x=x, y=y) for x, y in self.points])
            return

        source_frame = self.from_ll_frame or self.gps_frame
        if not source_frame or not self.geo_client.service_is_ready():
            self.get_logger().info('Waiting for /fromLL and its output frame', throttle_duration_sec=5)
            return
        requests = []
        for lat, lon in self.points:
            request = FromLL.Request()
            request.ll_point.latitude = lat
            request.ll_point.longitude = lon
            request.ll_point.altitude = self.elevation
            requests.append(request)
        self.convert_points(requests, source_frame, [])

    def convert_points(self, requests, source_frame, results):
        # Limit requests in flight so large polygons fit the /fromLL service queue.
        batch, remaining = requests[:4], requests[4:]

        def on_batch(batch_results):
            results.extend(batch_results)
            if remaining:
                self.convert_points(remaining, source_frame, results)
            else:
                self.on_converted(results, source_frame)

        self.start_requests([(self.geo_client, request) for request in batch], on_batch)

    def start_requests(self, requests, complete):
        self.pending_clients = [client for client, _ in requests]
        self.deadline = monotonic() + 3.0
        batch = [client.call_async(request) for client, request in requests]
        self.pending = batch

        def on_result(_future):
            if self.pending is not batch or not all(future.done() for future in batch):
                return
            self.pending = []
            try:
                complete([future.result() for future in batch])
            except (RuntimeError, TransformException, ValueError) as exc:
                self.get_logger().warning(f'Keepout update failed: {exc}', throttle_duration_sec=5)

        for future in batch:
            future.add_done_callback(on_result)

    def on_converted(self, results, source_frame):
        if not self.from_ll_frame and self.gps_frame != source_frame:
            return
        points = [result.map_point for result in results]
        if source_frame != self.map_frame:
            transform = self.tf.lookup_transform(self.map_frame, source_frame, Time())
            points = [transform_point(point, transform) for point in points]
        if any(not isfinite(point.x) or not isfinite(point.y) for point in points):
            raise ValueError('/fromLL returned nonfinite coordinates')
        self.send_shapes([Point32(x=point.x, y=point.y) for point in points])

    def send_shapes(self, points):
        if self.map_bounds is None:
            return
        layers = [AddShapes.Request(), AddShapes.Request()]
        bounds = [(point.x, point.y) for point in self.map_bounds]
        offset = 0
        for index, zone in enumerate(self.zones):
            zone_points = points[offset:offset + len(zone.points)]
            offset += len(zone_points)
            if zone.shape == 'polygon' and len({(p.x, p.y) for p in zone_points}) < 3:
                raise ValueError(f'{zone.name}: projected polygon collapsed')
            layer = layers[0 if index == 0 else 1]
            value = 100 if index == 0 else zone.opacity
            if value == 0:
                continue
            uid = shape_id(f'zone/{zone.name}')
            if zone.shape == 'circle':
                center = zone_points[0]
                radius = zone.radius_m
                shape = CircleObject(uuid=uid, center=center, radius=radius, fill=True, value=value)
                layer.circles.append(shape)
                bounds.extend([
                    (center.x - radius, center.y - radius),
                    (center.x + radius, center.y + radius),
                ])
            else:
                shape = PolygonObject(uuid=uid, points=zone_points, closed=True, value=value)
                layer.polygons.append(shape)
                bounds.extend((point.x, point.y) for point in zone_points)
            shape.header.frame_id = self.map_frame

        # Identical corner markers give both rasters the same grid. Mark the
        # current batch in the lower corner so a late raster cannot be paired
        # with a newer one. The marker is outside every configured shape.
        self.raster_token = self.raster_token % 99 + 1
        extent = [
            (min(x for x, _ in bounds) - self.padding, min(y for _, y in bounds) - self.padding),
            (max(x for x, _ in bounds) + self.padding, max(y for _, y in bounds) + self.padding),
        ]
        self.raster_marker = Point32(x=extent[0][0], y=extent[0][1])
        for layer in layers:
            for index, (x, y) in enumerate(extent):
                corner = CircleObject(uuid=shape_id(f'extent/{index}'), center=Point32(x=x, y=y),
                                      radius=0.1, fill=True,
                                      value=self.raster_token if index == 0 else -1)
                corner.header.frame_id = self.map_frame
                layer.circles.append(corner)

        # Wait for both fresh rasters and both acknowledgements before publishing.
        self.rasters = {}
        self.rasters_accepted = False
        self.start_requests(list(zip(self.vector_clients, layers)), self.on_rasterized)

    def on_raster(self, layer, msg):
        info = msg.info
        if self.rasters is None or not info.width or not info.height:
            return
        x = floor((self.raster_marker.x - info.origin.position.x) / info.resolution)
        y = floor((self.raster_marker.y - info.origin.position.y) / info.resolution)
        if not (0 <= x < info.width and 0 <= y < info.height):
            return
        if msg.data[y * info.width + x] != self.raster_token:
            return
        self.rasters[layer] = msg
        self.publish_mask()

    def on_rasterized(self, results):
        if not all(result.success for result in results):
            self.rasters = None
            raise RuntimeError('Vector Object Server rejected a zone')
        self.rasters_accepted = True
        self.publish_mask()

    def publish_mask(self):
        if not self.rasters_accepted or self.rasters is None or len(self.rasters) != 2:
            return
        inside = self.rasters['keep_in']
        hazards = self.rasters['keep_out']
        self.rasters = None
        info = inside.info
        other = hazards.info
        if (inside.header.frame_id, info.resolution, info.width, info.height, info.origin) != (
            hazards.header.frame_id, other.resolution, other.width, other.height, other.origin
        ):
            self.get_logger().warning('Keepout zone raster grids do not match', throttle_duration_sec=5)
            return

        interior = np.frombuffer(inside.data, dtype=np.int8)
        keepouts = np.frombuffer(hazards.data, dtype=np.int8)
        keepouts = np.where(interior == self.raster_token, -1, keepouts)
        exterior_cost = self.keep_in.opacity or -1
        boundary = np.where(interior == 100, -1, exterior_cost).astype(np.int8)
        inside.data = array('b', np.maximum(boundary, keepouts).tobytes())
        inside.header.stamp = self.get_clock().now().to_msg()
        self.mask_publisher.publish(inside)
        if not self.reported_success:
            self.get_logger().info('Published keepout mask from configured zones')
            self.reported_success = True


def main():
    rclpy.init()
    node = None
    try:
        node = KeepoutMaskPublisher()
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
