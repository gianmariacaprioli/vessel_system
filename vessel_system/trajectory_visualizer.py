#!/usr/bin/env python3
"""Publish planned and travelled fleet trajectories as RViz markers."""

import math

from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray

from .gps_waypoints import load_waypoints


VEHICLES = (
    # name, route, odometry topic, RGB colour, nominal route height
    ('nautilus', 'nautilus', '/nautilus/odometry', (0.10, 0.35, 1.00), 0.30),
    ('tug_boat', 'tug_boat', '/tug_boat/odometry', (1.00, 0.78, 0.05), 0.24),
    ('uuv', 'uuv_bluerov2_heavy', '/uuv_bluerov2_heavy/odometry', (0.10, 0.90, 0.25), None),
    ('x500_1', 'x500_1', '/x500_1/odometry', (0.95, 0.15, 0.75), None),
    ('x500_2', 'x500_2', '/x500_2/odometry', (0.05, 0.90, 0.95), None),
)


class TrajectoryVisualizer(Node):
    """Draw each configured route and accumulate the corresponding odometry."""

    def __init__(self):
        super().__init__('fleet_trajectory_visualizer')
        self.frame_id = self.declare_parameter('frame_id', 'viana_port').value
        waypoint_file = self.declare_parameter('waypoint_file', '').value
        if not waypoint_file:
            raise ValueError('waypoint_file is required')

        self.desired_width = float(self.declare_parameter('desired_width', 0.30).value)
        self.actual_width = float(self.declare_parameter('actual_width', 0.10).value)
        self.minimum_spacing = float(self.declare_parameter('minimum_spacing', 0.15).value)
        self.max_actual_points = int(self.declare_parameter('max_actual_points', 12000).value)
        uav_altitudes = self.declare_parameter('uav_altitudes', [14.0, 19.0]).value
        enabled_vehicles = set(self.declare_parameter(
            'vehicles', [name for name, *_ in VEHICLES]).value)
        if len(uav_altitudes) != 2:
            raise ValueError('uav_altitudes must contain the X500 1 and X500 2 altitudes')

        qos = QoSProfile(depth=1)
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        qos.reliability = ReliabilityPolicy.RELIABLE
        self.publisher = self.create_publisher(MarkerArray, '/fleet/trajectories', qos)
        self.markers = {}
        self.actual_points = {name: [] for name, *_ in VEHICLES if name in enabled_vehicles}

        for marker_id, (name, route, topic, colour, height) in enumerate(
                vehicle for vehicle in VEHICLES if vehicle[0] in enabled_vehicles):
            desired_height = height
            with_depth = name == 'uuv'
            if name == 'x500_1':
                desired_height = float(uav_altitudes[0])
            elif name == 'x500_2':
                desired_height = float(uav_altitudes[1])

            _, waypoints = load_waypoints(
                waypoint_file, route, with_depth=with_depth,
                with_altitude=name.startswith('x500_'),
            )
            desired = self.line_marker(
                marker_id * 2, name, 'planned', colour, self.desired_width, 0.78,
            )
            for waypoint in waypoints:
                z = waypoint[2] if name.startswith('x500_') else (
                    -waypoint[2] if with_depth else desired_height)
                desired.points.append(Point(x=waypoint[0], y=waypoint[1], z=z))
            self.markers[(name, 'planned')] = desired
            self.markers[(name, 'label')] = self.label_marker(
                100 + marker_id, name, colour, desired.points[0],
            )
            self.markers[(name, 'travelled')] = self.line_marker(
                marker_id * 2 + 1, name, 'travelled', colour, self.actual_width, 1.0,
            )
            self.create_subscription(
                Odometry, topic,
                lambda message, vehicle=name: self.odometry_callback(vehicle, message), 10,
            )

        self.create_timer(0.5, self.publish_markers)
        self.publish_markers()

    def line_marker(self, marker_id, vehicle, kind, colour, width, alpha):
        marker = Marker()
        marker.header.frame_id = self.frame_id
        marker.ns = f'{vehicle}/{kind}'
        marker.id = marker_id
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = width
        marker.color.r, marker.color.g, marker.color.b = colour
        marker.color.a = alpha
        return marker

    def label_marker(self, marker_id, vehicle, colour, start):
        marker = Marker()
        marker.header.frame_id = self.frame_id
        marker.ns = f'{vehicle}/label'
        marker.id = marker_id
        marker.type = Marker.TEXT_VIEW_FACING
        marker.action = Marker.ADD
        marker.pose.position.x = start.x
        marker.pose.position.y = start.y
        marker.pose.position.z = start.z + 1.0
        marker.pose.orientation.w = 1.0
        marker.scale.z = 1.4
        marker.color.r, marker.color.g, marker.color.b = colour
        marker.color.a = 1.0
        marker.text = f'{vehicle.replace("_", " ").upper()} - PLANNED'
        return marker

    def odometry_callback(self, vehicle, message):
        position = message.pose.pose.position
        if not all(map(math.isfinite, (position.x, position.y, position.z))):
            return
        points = self.actual_points[vehicle]
        if points and math.dist(
                (points[-1].x, points[-1].y, points[-1].z),
                (position.x, position.y, position.z)) < self.minimum_spacing:
            return
        points.append(Point(x=position.x, y=position.y, z=position.z))
        if len(points) > self.max_actual_points:
            del points[:len(points) - self.max_actual_points]
        self.markers[(vehicle, 'travelled')].points = points

    def publish_markers(self):
        stamp = self.get_clock().now().to_msg()
        markers = list(self.markers.values())
        for marker in markers:
            marker.header.stamp = stamp
        self.publisher.publish(MarkerArray(markers=markers))


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryVisualizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
