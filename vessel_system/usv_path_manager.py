"""Waypoint selection and continuous route tracking for surface vessels."""

from bisect import bisect_right
import math

from geometry_msgs.msg import Point, Wrench
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool
from sensor_msgs.msg import NavSatFix

from .gps_waypoints import gps_to_enu, load_waypoints, waypoint_config
from .surface_models import declare_model, model_namespace


class USVPathManager(Node):
    def __init__(self, default_mode='waypoint', node_name='usv_path_manager'):
        super().__init__(node_name)
        model, self.profile = declare_model(self)
        namespace = model_namespace(model)
        self.completion_pub = self.create_publisher(
            Bool, f'/{namespace}/mission_complete',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.completion_pub.publish(Bool(data=False))
        mode = self.declare_parameter('path_mode', default_mode).value
        if mode not in ('waypoint', 'continuous_path'):
            raise ValueError(f'Unsupported path_mode: {mode!r}')

        path = self.declare_parameter('waypoint_file', '').value
        points_parameter = 'waypoints_xy' if mode == 'waypoint' else 'path_xy'
        coordinates = self.declare_parameter(points_parameter, Parameter.Type.DOUBLE_ARRAY).value
        self.origin = (36.509513, -6.263074)
        if path or coordinates is None:
            default_world = 'viana_port' if namespace == 'nautilus' else 'cadiz_bay'
            if mode == 'continuous_path':
                default_world = 'ocean_world'
            self.origin, self.points = load_waypoints(
                path or waypoint_config(default_world), namespace,
            )
        else:
            if not coordinates or len(coordinates) % 2 or not all(map(math.isfinite, coordinates)):
                raise ValueError(f'{points_parameter} must contain finite ENU x/y pairs')
            self.points = list(zip(coordinates[::2], coordinates[1::2]))

        if mode == 'waypoint':
            self.configure_waypoints(namespace)
        else:
            self.configure_continuous_path(namespace)

    def configure_waypoints(self, namespace):
        self.use_gps = self.declare_parameter('use_gps', self.profile['use_gps']).value
        self.current_wp_index = 0
        self.r_acceptance = self.declare_parameter(
            'acceptance_radius', 15.0 if self.use_gps else 0.35,
        ).value
        self.max_arrival_speed = self.declare_parameter('max_arrival_speed', 0.08).value
        self.speed = 0.0
        self.current_x = 0.0
        self.current_y = 0.0
        self.position_received = False
        if self.use_gps:
            topic = self.declare_parameter('gps_topic', f'/{namespace}/gps/fix').value
            self.create_subscription(NavSatFix, topic, self.gps_callback, 10)
        else:
            topic = self.declare_parameter('odom_topic', f'/{namespace}/odometry').value
            self.create_subscription(Odometry, topic, self.waypoint_odom_callback, 10)
        self.target_pub = self.create_publisher(Point, f'/{namespace}/target_waypoint', 10)
        self.create_timer(0.1, self.check_waypoint_loop)

    def configure_continuous_path(self, namespace):
        if len(self.points) < 2:
            raise ValueError('A continuous surface route needs at least two points')
        self.stations = [0.0]
        for start, end in zip(self.points, self.points[1:]):
            length = math.dist(start, end)
            if length == 0.0:
                raise ValueError('Adjacent path points must be distinct')
            self.stations.append(self.stations[-1] + length)
        self.speed = self.declare_parameter('speed', 1.6).value
        self.entry_speed = self.declare_parameter('entry_speed', self.speed).value
        self.entry_length = self.declare_parameter('entry_length', 0.0).value
        self.lookahead = self.declare_parameter('lookahead', 4.0).value
        self.position = None
        self.progress = 0.0
        self.segment = 0
        self.finished = False
        self.wrench_pub = self.create_publisher(Wrench, f'/{namespace}/commanded_wrench', 10)
        topic = self.declare_parameter('odom_topic', f'/{namespace}/odometry').value
        self.create_subscription(Odometry, topic, self.receive_pose, 10)
        self.create_timer(0.1, self.update)

    def gps_callback(self, msg):
        if not all(map(math.isfinite, (msg.latitude, msg.longitude))):
            return
        self.current_x, self.current_y = gps_to_enu(msg.latitude, msg.longitude, self.origin)
        self.position_received = True

    def waypoint_odom_callback(self, msg):
        position = msg.pose.pose.position
        velocity = msg.twist.twist.linear
        self.current_x, self.current_y = position.x, position.y
        self.speed = math.hypot(velocity.x, velocity.y)
        self.position_received = True

    def check_waypoint_loop(self):
        if not self.position_received or self.current_wp_index >= len(self.points):
            return

        wp_x, wp_y = self.points[self.current_wp_index]

        distance = math.sqrt((wp_x - self.current_x)**2 + (wp_y - self.current_y)**2)

        if distance <= self.r_acceptance and (self.use_gps or self.speed <= self.max_arrival_speed):
            self.get_logger().info(f'Waypoint {self.current_wp_index} raggiunto!')
            self.current_wp_index += 1
            if self.current_wp_index == len(self.points):
                self.completion_pub.publish(Bool(data=True))
                self.get_logger().info('Missione waypoint completata.')
                return
            wp_x, wp_y = self.points[self.current_wp_index]

        target_msg = Point()
        target_msg.x = float(wp_x)
        target_msg.y = float(wp_y)
        self.target_pub.publish(target_msg)

    def receive_pose(self, message):
        pose = message.pose.pose
        q = pose.orientation
        self.position = (pose.position.x, pose.position.y)
        self.yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        self.surge = message.twist.twist.linear.x
        self.yaw_rate = message.twist.twist.angular.z

    def update_progress(self):
        x, y = self.position
        closest = math.inf
        # Keep the projection local so nearby parts of the closed orbit
        # cannot skip the vessel straight to the finish.
        for index in range(self.segment, min(self.segment + 12, len(self.points) - 1)):
            ax, ay = self.points[index]
            bx, by = self.points[index + 1]
            dx, dy = bx - ax, by - ay
            length = self.stations[index + 1] - self.stations[index]
            fraction = min(1.0, max(0.0, ((x-ax)*dx + (y-ay)*dy) / length**2))
            distance = math.hypot(x - ax - fraction*dx, y - ay - fraction*dy)
            if distance < closest:
                closest = distance
                station = self.stations[index] + fraction * length
        self.progress = max(self.progress, station)
        self.segment = min(
            bisect_right(self.stations, self.progress) - 1, len(self.points) - 2,
        )

    def point_at(self, station):
        index = min(bisect_right(self.stations, station) - 1, len(self.points) - 2)
        start = self.stations[index]
        fraction = (station - start) / (self.stations[index + 1] - start)
        return tuple(
            a + fraction * (b - a) for a, b in zip(self.points[index], self.points[index + 1])
        )

    def update(self):
        if self.position is None:
            return

        self.update_progress()
        remaining = self.stations[-1] - self.progress
        endpoint_distance = math.dist(self.position, self.points[-1])
        command = Wrench()
        if self.finished or (remaining < 1.5 and endpoint_distance < 1.5):
            command.force.x = -20000.0 * self.surge
            command.torque.z = -35000.0 * self.yaw_rate
            if not self.finished:
                self.finished = True
                self.completion_pub.publish(Bool(data=True))
                self.get_logger().info('Vessel completed one platform circuit.')
        else:
            x, y = self.position
            tx, ty = self.point_at(min(self.progress + self.lookahead, self.stations[-1]))
            bearing = math.atan2(ty-y, tx-x)
            angle = bearing - self.yaw
            heading_error = math.atan2(math.sin(angle), math.cos(angle))
            desired_yaw_rate = max(-0.25, min(0.25, 0.65 * heading_error))
            speed_limit = min(
                self.speed, self.entry_speed + 0.25 * max(0.0, self.progress - self.entry_length),
            )
            target_speed = min(speed_limit, math.sqrt(0.6 * max(remaining, endpoint_distance)))
            target_speed *= max(0.0, math.cos(heading_error))**2
            command.force.x = (
                self.profile['mass'] * 0.55 * (target_speed - self.surge)
                - self.profile['xU'] * target_speed
                - self.profile['xUabsU'] * target_speed**2
            )
            command.torque.z = (
                95000.0 * (desired_yaw_rate - self.yaw_rate)
                - self.profile['nR'] * desired_yaw_rate
                - self.profile['nRabsR'] * abs(desired_yaw_rate) * desired_yaw_rate
            )
        self.wrench_pub.publish(command)

def main(args=None, *, default_mode='waypoint', node_name='usv_path_manager'):
    rclpy.init(args=args)
    node = USVPathManager(default_mode, node_name)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main_waypoints(args=None):
    main(args, node_name='waypoint_manager_node')


def main_continuous(args=None):
    main(args, default_mode='continuous_path', node_name='surface_path_follower')


if __name__ == '__main__':
    main()
