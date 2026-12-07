#!/usr/bin/env python3
"""Inspection mission executive. Nav2 owns all path following."""
import math
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from pathlib import Path
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import String


class InspectionMissionManager(Node):
    def __init__(self):
        super().__init__('inspection_mission_manager')
        default_points = str(Path(get_package_share_directory('industrial_inspection_robot')) /
                             'config' / 'inspection_points.yaml')
        self.declare_parameter('waypoints_file', default_points)
        self.declare_parameter('goal_timeout_sec', 240.0)
        self.declare_parameter('dwell_sec', 3.0)
        self.declare_parameter('repeat_mission', False)

        self.status_pub = self.create_publisher(String, '/inspection/status', 10)
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.points = self._load_points(self.get_parameter('waypoints_file').value)
        self.index = 0
        self.state = 'WAITING_FOR_NAV2'
        self.goal_started_at = None
        self.dwell_until = None
        self.active_goal = None
        self.timer = self.create_timer(1.0, self._tick)
        self.get_logger().info('Mission manager ready; it will use Nav2 NavigateToPose.')

    @staticmethod
    def _load_points(path):
        with open(path, 'r', encoding='utf-8') as stream:
            data = yaml.safe_load(stream) or {}
        points = data.get('waypoints', [])
        if not points:
            raise ValueError('No waypoints defined in ' + path)
        for point in points:
            if not all(key in point for key in ('name', 'x', 'y')):
                raise ValueError('Each waypoint requires name, x and y')
        return points

    def _publish_status(self, text):
        msg = String()
        msg.data = text
        self.status_pub.publish(msg)

    def _tick(self):
        if self.state == 'WAITING_FOR_NAV2':
            if self.client.wait_for_server(timeout_sec=0.0):
                self.state = 'READY'
                self._publish_status('READY: Nav2 NavigateToPose available')
                self.get_logger().info('Nav2 action server available; starting route.')
            return
        if self.state == 'SENDING':
            return
        if self.state == 'NAVIGATING':
            if time.monotonic() - self.goal_started_at > float(self.get_parameter('goal_timeout_sec').value):
                if self.active_goal is not None:
                    self.active_goal.cancel_goal_async()
                self.state = 'FAILED'
                self._publish_status('MISSION_FAILED: goal timed out at ' + self.points[self.index]['name'])
            return
        if self.state == 'DWELL':
            if time.monotonic() >= self.dwell_until:
                self.index += 1
                self.state = 'READY'
            return
        if self.state in ('FAILED', 'COMPLETE'):
            return

        if self.index >= len(self.points):
            if bool(self.get_parameter('repeat_mission').value):
                self.index = 0
            else:
                self.state = 'COMPLETE'
                self._publish_status('MISSION_COMPLETE')
                self.get_logger().info('Inspection mission complete.')
                return
        self._send_goal(self.points[self.index])

    def _send_goal(self, point):
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(point['x'])
        goal.pose.pose.position.y = float(point['y'])
        yaw = float(point.get('yaw', 0.0))
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        self._publish_status('NAVIGATING: ' + point['name'])
        self.get_logger().info('Sending Nav2 goal: ' + point['name'])
        self.state = 'SENDING'
        self.client.send_goal_async(goal).add_done_callback(self._goal_response)

    def _goal_response(self, future):
        try:
            handle = future.result()
        except Exception as exc:
            self.state = 'FAILED'
            self._publish_status('MISSION_FAILED: goal request error: ' + str(exc))
            return
        if not handle.accepted:
            self.state = 'FAILED'
            self._publish_status('MISSION_FAILED: Nav2 rejected ' + self.points[self.index]['name'])
            return
        self.active_goal = handle
        self.goal_started_at = time.monotonic()
        self.state = 'NAVIGATING'
        handle.get_result_async().add_done_callback(self._goal_result)

    def _goal_result(self, future):
        try:
            result = future.result()
        except Exception as exc:
            self.state = 'FAILED'
            self._publish_status('MISSION_FAILED: result error: ' + str(exc))
            return
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            self.state = 'FAILED'
            self._publish_status('MISSION_FAILED: Nav2 status ' + str(result.status))
            return
        point = self.points[self.index]
        self.get_logger().info('Reached checkpoint: ' + point['name'])
        self._publish_status('CHECKPOINT_REACHED: ' + point['name'])
        self.state = 'DWELL'
        self.dwell_until = time.monotonic() + float(self.get_parameter('dwell_sec').value)
        self.active_goal = None


def main(args=None):
    rclpy.init(args=args)
    node = InspectionMissionManager()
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
