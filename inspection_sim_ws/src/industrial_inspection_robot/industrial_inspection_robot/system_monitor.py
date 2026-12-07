#!/usr/bin/env python3
"""Environment telemetry, rolling trajectory and explicitly simulated battery."""
import json
import math

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from sensor_msgs.msg import BatteryState, Image, Imu, LaserScan
from std_msgs.msg import String

from .geometry import sector_minimum


class InspectionSystemMonitor(Node):
    def __init__(self):
        super().__init__('inspection_system_monitor')
        self.declare_parameter('simulated_battery_percent_per_meter', 0.35)
        self.declare_parameter('simulated_idle_drain_percent_per_second', 0.015)
        self.declare_parameter('sensor_timeout_sec', 2.0)
        self.declare_parameter('max_path_poses', 1500)
        self.pose = (0.0, 0.0, 0.0)
        self.scan = None
        self.map_msg = None
        self.last_odom_time = None
        self.last_scan_time = None
        self.last_rgb_time = None
        self.last_depth_time = None
        self.last_imu_time = None
        self.last_xy = None
        self.distance_m = 0.0
        self.last_distance_m = 0.0
        self.battery_percent = 100.0
        self.last_tick = self.get_clock().now()
        self.path = Path()
        self.path.header.frame_id = 'odom'

        self.create_subscription(Odometry, '/odometry/filtered', self._on_odom, 10)
        self.create_subscription(LaserScan, '/scan', self._on_scan, 10)
        self.create_subscription(OccupancyGrid, '/map', self._on_map, 1)
        self.create_subscription(Image, '/camera/image', self._on_rgb, 5)
        self.create_subscription(Image, '/camera/depth_image', self._on_depth, 5)
        self.create_subscription(Imu, '/imu/data', self._on_imu, 10)
        self.telemetry_pub = self.create_publisher(String, '/inspection/telemetry', 10)
        self.battery_pub = self.create_publisher(BatteryState, '/inspection/battery', 10)
        self.path_pub = self.create_publisher(Path, '/inspection/path', 1)
        self.diag_pub = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self.timer = self.create_timer(1.0, self._publish)

    def _on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = (p.x, p.y, yaw)
        if self.last_xy is not None:
            self.distance_m += math.hypot(p.x - self.last_xy[0], p.y - self.last_xy[1])
        self.last_xy = (p.x, p.y)
        self.last_odom_time = self.get_clock().now()

        trail_pose = PoseStamped()
        trail_pose.header = msg.header
        if not trail_pose.header.frame_id:
            trail_pose.header.frame_id = 'odom'
        trail_pose.pose = msg.pose.pose
        self.path.header.frame_id = trail_pose.header.frame_id
        self.path.header.stamp = trail_pose.header.stamp
        self.path.poses.append(trail_pose)
        max_poses = int(self.get_parameter('max_path_poses').value)
        if len(self.path.poses) > max_poses:
            self.path.poses = self.path.poses[-max_poses:]

    def _on_scan(self, msg):
        self.scan = msg
        self.last_scan_time = self.get_clock().now()

    def _on_map(self, msg):
        self.map_msg = msg

    def _on_rgb(self, _msg):
        self.last_rgb_time = self.get_clock().now()

    def _on_depth(self, _msg):
        self.last_depth_time = self.get_clock().now()

    def _on_imu(self, _msg):
        self.last_imu_time = self.get_clock().now()

    def _fresh(self, stamp, timeout):
        if stamp is None:
            return False
        return (self.get_clock().now() - stamp).nanoseconds / 1e9 <= timeout

    def _map_statistics(self):
        if self.map_msg is None:
            return None
        data = self.map_msg.data
        total = len(data)
        known = sum(1 for value in data if value >= 0)
        occupied = sum(1 for value in data if value >= 65)
        free = sum(1 for value in data if 0 <= value < 65)
        return {
            'width_cells': int(self.map_msg.info.width),
            'height_cells': int(self.map_msg.info.height),
            'resolution_m': float(self.map_msg.info.resolution),
            'known_cells': known,
            'free_cells': free,
            'occupied_cells': occupied,
            'unknown_cells': total - known,
            'explored_area_pct': round(100.0 * known / total, 2) if total else 0.0,
        }

    def _publish(self):
        now = self.get_clock().now()
        dt = max(0.0, (now - self.last_tick).nanoseconds / 1e9)
        self.last_tick = now
        delta_distance = max(0.0, self.distance_m - self.last_distance_m)
        self.last_distance_m = self.distance_m
        self.battery_percent = max(0.0, self.battery_percent
            - delta_distance * float(self.get_parameter('simulated_battery_percent_per_meter').value)
            - dt * float(self.get_parameter('simulated_idle_drain_percent_per_second').value))

        battery = BatteryState()
        battery.header.stamp = now.to_msg()
        battery.percentage = self.battery_percent / 100.0
        battery.present = True
        battery.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        battery.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LION
        self.battery_pub.publish(battery)

        timeout = float(self.get_parameter('sensor_timeout_sec').value)
        health = {
            'fused_odometry_fresh': self._fresh(self.last_odom_time, timeout),
            'imu_fresh': self._fresh(self.last_imu_time, timeout),
            'lidar_fresh': self._fresh(self.last_scan_time, timeout),
            'rgb_fresh': self._fresh(self.last_rgb_time, timeout),
            'depth_fresh': self._fresh(self.last_depth_time, timeout),
            'map_available': self.map_msg is not None,
        }
        obstacles = {'front_m': None, 'left_m': None, 'right_m': None}
        if self.scan is not None:
            scan = self.scan
            for key, angle, half_width in (
                ('front_m', 0.0, math.radians(20)),
                ('left_m', math.pi / 2.0, math.radians(35)),
                ('right_m', -math.pi / 2.0, math.radians(35)),
            ):
                obstacles[key] = sector_minimum(
                    scan.ranges, scan.angle_min, scan.angle_increment, angle, half_width,
                    scan.range_min, scan.range_max)

        map_stats = self._map_statistics()
        payload = {
            'coordinate_frame': 'odom',
            'pose': {'x': round(self.pose[0], 3), 'y': round(self.pose[1], 3),
                     'yaw_rad': round(self.pose[2], 3)},
            'distance_travelled_m': round(self.distance_m, 2),
            'trajectory_pose_count': len(self.path.poses),
            'obstacle_sectors_m': obstacles,
            'map': map_stats,
            'sensor_health': health,
            'battery_percent_simulated': round(self.battery_percent, 1),
            'note': 'Battery percentage is simulated, not hardware feedback.'
        }
        message = String()
        message.data = json.dumps(payload)
        self.telemetry_pub.publish(message)

        self.path.header.stamp = now.to_msg()
        self.path_pub.publish(self.path)

        status = DiagnosticStatus()
        status.name = 'inspection_sim/environment_and_sensors'
        status.hardware_id = 'gazebo_simulation'
        status.level = DiagnosticStatus.OK if all(health.values()) and self.battery_percent > 15.0 else DiagnosticStatus.WARN
        status.message = 'Simulation environment telemetry nominal' if status.level == DiagnosticStatus.OK else 'Sensor/map unavailable or simulated battery low'
        for key, value in health.items():
            item = KeyValue()
            item.key, item.value = key, str(value)
            status.values.append(item)
        item = KeyValue()
        item.key, item.value = 'battery_percent_simulated', str(round(self.battery_percent, 1))
        status.values.append(item)
        if map_stats is not None:
            item = KeyValue()
            item.key, item.value = 'explored_area_pct', str(map_stats['explored_area_pct'])
            status.values.append(item)
        array = DiagnosticArray()
        array.header.stamp = now.to_msg()
        array.status.append(status)
        self.diag_pub.publish(array)


def main(args=None):
    rclpy.init(args=args)
    node = InspectionSystemMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
