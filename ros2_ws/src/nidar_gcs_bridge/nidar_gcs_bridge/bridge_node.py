import json
import math
import socket

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from std_msgs.msg import String, Bool
from tf2_ros import Buffer, TransformListener, TransformException


def quaternion_yaw(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


class NidarGCSBridge(Node):
    """Forward ROS map, pose and navigation overlays to the local GCS UDP bridge."""

    def __init__(self):
        super().__init__('nidar_gcs_bridge')
        self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp_target = ('127.0.0.1', 8766)

        self.display_resolution = 0.25
        self.map_origin_x = 0.0
        self.map_origin_y = 0.0
        self.map_origin_yaw = 0.0
        self.display_rows = 0
        self.map_ready = False
        self.latest_odom = None
        self.latest_obstacles = []

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        map_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        odom_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE
        )

        self.create_subscription(OccupancyGrid, '/map', self.map_callback, map_qos)
        self.create_subscription(
            OccupancyGrid, '/nidar/local_costmap', self.local_costmap_callback, 10
        )
        self.create_subscription(Odometry, '/odom', self.odom_callback, odom_qos)
        self.create_subscription(String, '/nidar/obstacles', self.obstacle_callback, 10)
        self.create_subscription(Path, '/nidar/planned_path', self.path_callback, 10)
        self.create_subscription(Bool, '/nidar/path_valid', self.safety_callback, 10)
        self.create_subscription(
            String, '/nidar/planner/status', self.planner_callback, 10
        )

        self.get_logger().info('NIDAR GCS ROS 2 bridge started.')
        self.get_logger().info('Forwarding map, pose, obstacles, route and safety telemetry.')

    def send_packet(self, packet):
        try:
            payload = json.dumps(packet, separators=(',', ':')).encode('utf-8')
            self.udp.sendto(payload, self.udp_target)
        except (OSError, ValueError) as error:
            self.get_logger().error(f'UDP send failed: {error}')

    def world_to_display(self, x, y):
        dx, dy = x - self.map_origin_x, y - self.map_origin_y
        c, s = math.cos(self.map_origin_yaw), math.sin(self.map_origin_yaw)
        local_x = c * dx + s * dy
        local_y = -s * dx + c * dy
        grid_x = local_x / self.display_resolution
        # ROS OccupancyGrid row 0 is the bottom row; canvas row 0 is the top.
        grid_y = self.display_rows - local_y / self.display_resolution
        return grid_x, grid_y

    def transform_odom_to_map(self, x, y, yaw, source_frame='odom'):
        if source_frame == 'map':
            return x, y, yaw
        transform = self.tf_buffer.lookup_transform(
            'map', source_frame or 'odom', rclpy.time.Time()
        )
        t = transform.transform.translation
        tf_yaw = quaternion_yaw(transform.transform.rotation)
        mx = t.x + math.cos(tf_yaw) * x - math.sin(tf_yaw) * y
        my = t.y + math.sin(tf_yaw) * x + math.cos(tf_yaw) * y
        return mx, my, tf_yaw + yaw

    def map_callback(self, msg):
        if msg.info.resolution <= 0:
            self.get_logger().warning('Ignoring map with invalid resolution.')
            return
        factor = max(1, round(self.display_resolution / msg.info.resolution))
        rows = []
        for y in range(0, msg.info.height, factor):
            row = []
            for x in range(0, msg.info.width, factor):
                block = []
                for by in range(y, min(y + factor, msg.info.height)):
                    start = by * msg.info.width + x
                    end = min(x + factor, msg.info.width)
                    block.extend(msg.data[start:end])
                if any(value >= 65 for value in block):
                    cell = 3
                elif block and all(0 <= value <= 20 for value in block):
                    cell = 1
                else:
                    cell = 2
                row.append(cell)
            rows.append(row)

        self.map_origin_x = msg.info.origin.position.x
        self.map_origin_y = msg.info.origin.position.y
        self.map_origin_yaw = quaternion_yaw(msg.info.origin.orientation)
        self.display_resolution = msg.info.resolution * factor
        rows.reverse()
        self.display_rows = len(rows)
        self.map_ready = True
        self.send_packet({
            'source': 'NIDAR_ROS2',
            'phase': 'mapping',
            'mode': 'software_simulation',
            'grid': rows,
            'mapResolution': self.display_resolution,
        })

    def odom_callback(self, msg):
        self.latest_odom = msg
        if not self.map_ready:
            return
        try:
            pose = msg.pose.pose
            px, py, heading = self.transform_odom_to_map(
                pose.position.x, pose.position.y,
                quaternion_yaw(pose.orientation), msg.header.frame_id or 'odom'
            )
        except TransformException:
            return
        grid_x, grid_y = self.world_to_display(px, py)
        self.send_packet({
            'source': 'NIDAR_ROS2',
            'phase': 'mapping',
            'mode': 'software_simulation',
            'x': grid_x,
            'y': grid_y,
            'headingRad': heading,
            'speed': math.hypot(
                msg.twist.twist.linear.x,
                msg.twist.twist.linear.y
            ),
            'mapResolution': self.display_resolution,
        })


    def local_costmap_callback(self, msg):
        if not self.map_ready:
            return
        candidates = []
        for gy in range(msg.info.height):
            row_start = gy * msg.info.width
            for gx in range(msg.info.width):
                cost = int(msg.data[row_start + gx])
                if cost >= 50:
                    candidates.append((gx, gy, cost))
        if len(candidates) > 1000:
            stride = math.ceil(len(candidates) / 1000)
            candidates = candidates[::stride]

        try:
            source_frame = msg.header.frame_id or 'odom'
            if source_frame == 'map':
                tx = ty = tf_yaw = 0.0
            else:
                transform = self.tf_buffer.lookup_transform(
                    'map', source_frame, rclpy.time.Time()
                )
                t = transform.transform.translation
                tx, ty = t.x, t.y
                tf_yaw = quaternion_yaw(transform.transform.rotation)

            origin = msg.info.origin.position
            origin_yaw = quaternion_yaw(msg.info.origin.orientation)
            oc, os = math.cos(origin_yaw), math.sin(origin_yaw)
            tc, ts = math.cos(tf_yaw), math.sin(tf_yaw)
            points = []
            for gx, gy, cost in candidates:
                lx = (gx + 0.5) * msg.info.resolution
                ly = (gy + 0.5) * msg.info.resolution
                wx = origin.x + oc * lx - os * ly
                wy = origin.y + os * lx + oc * ly
                mx = tx + tc * wx - ts * wy
                my = ty + ts * wx + tc * wy
                dx, dy = self.world_to_display(mx, my)
                points.append({'x': round(dx, 2), 'y': round(dy, 2), 'cost': cost})
            self.send_packet({
                'source': 'NIDAR_ROS2',
                'localCostmap': points,
                'mapResolution': self.display_resolution,
            })
        except TransformException:
            return

    def obstacle_callback(self, msg):
        if not self.map_ready or self.latest_odom is None:
            return
        try:
            packet = json.loads(msg.data)
            odom = self.latest_odom
            pose = odom.pose.pose
            yaw = quaternion_yaw(pose.orientation)
            source_frame = odom.header.frame_id or 'odom'
            if source_frame == 'map':
                tx = ty = tf_yaw = 0.0
            else:
                transform = self.tf_buffer.lookup_transform(
                    'map', source_frame, rclpy.time.Time()
                )
                t = transform.transform.translation
                tx, ty = t.x, t.y
                tf_yaw = quaternion_yaw(transform.transform.rotation)
            oc, os = math.cos(yaw), math.sin(yaw)
            tc, ts = math.cos(tf_yaw), math.sin(tf_yaw)
            map_points = []
            for point in packet.get('points', []):
                lx, ly = float(point['x']), float(point['y'])
                ox = pose.position.x + oc * lx - os * ly
                oy = pose.position.y + os * lx + oc * ly
                mx = tx + tc * ox - ts * oy
                my = ty + ts * ox + tc * oy
                gx, gy = self.world_to_display(mx, my)
                map_points.append({'x': round(gx, 2), 'y': round(gy, 2)})
            self.latest_obstacles = map_points
            self.send_packet({
                'source': 'NIDAR_ROS2',
                'obstacles': map_points,
                'mapResolution': self.display_resolution,
            })
        except (ValueError, TypeError, KeyError, json.JSONDecodeError, TransformException):
            return

    def path_callback(self, msg):
        if not self.map_ready:
            return
        try:
            source_frame = msg.header.frame_id or (
                msg.poses[0].header.frame_id if msg.poses else 'odom'
            )
            if source_frame == 'map':
                tx = ty = tf_yaw = 0.0
            else:
                transform = self.tf_buffer.lookup_transform(
                    'map', source_frame, rclpy.time.Time()
                )
                t = transform.transform.translation
                tx, ty = t.x, t.y
                tf_yaw = quaternion_yaw(transform.transform.rotation)
            tc, ts = math.cos(tf_yaw), math.sin(tf_yaw)
            points = []
            for pose_stamped in msg.poses:
                p = pose_stamped.pose
                mx = tx + tc * p.position.x - ts * p.position.y
                my = ty + ts * p.position.x + tc * p.position.y
                gx, gy = self.world_to_display(mx, my)
                points.append({'x': round(gx, 2), 'y': round(gy, 2)})
            self.send_packet({
                'source': 'NIDAR_ROS2',
                'plannedPath': points,
                'mapResolution': self.display_resolution,
            })
        except TransformException:
            return

    def safety_callback(self, msg):
        self.send_packet({
            'source': 'NIDAR_ROS2',
            'safetyStatus': {
                'valid': bool(msg.data),
                'status': 'SAFE' if msg.data else 'HOLD',
            },
        })

    def planner_callback(self, msg):
        try:
            status = json.loads(msg.data)
        except (ValueError, TypeError):
            status = {'message': msg.data}
        self.send_packet({'source': 'NIDAR_ROS2', 'plannerStatus': status})


def main(args=None):
    rclpy.init(args=args)
    node = NidarGCSBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.udp.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
