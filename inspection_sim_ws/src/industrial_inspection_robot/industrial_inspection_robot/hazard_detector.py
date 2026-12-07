#!/usr/bin/env python3
"""RGB-D color-candidate detector with metric localization through depth + TF.

This is a deterministic simulation perception baseline, not a trained hazard classifier.
No map coordinate is emitted unless depth, camera calibration and a map transform exist.
"""
import json

import cv2
import message_filters
import numpy as np
import rclpy
import tf2_geometry_msgs
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from .geometry import deproject_pixel


class RGBDHazardCandidateDetector(Node):
    def __init__(self):
        super().__init__('rgbd_hazard_candidate_detector')
        self.declare_parameter('min_contour_area_px', 220)
        self.declare_parameter('depth_min_m', 0.15)
        self.declare_parameter('depth_max_m', 8.0)
        self.bridge = CvBridge()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.image_pub = self.create_publisher(Image, '/inspection/hazard_image', 5)
        self.hazard_pub = self.create_publisher(String, '/inspection/detected_hazards', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/inspection/hazard_markers', 10)

        self.rgb_sub = message_filters.Subscriber(self, Image, '/camera/image')
        self.depth_sub = message_filters.Subscriber(self, Image, '/camera/depth_image')
        self.info_sub = message_filters.Subscriber(self, CameraInfo, '/camera/camera_info')
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [self.rgb_sub, self.depth_sub, self.info_sub], queue_size=8, slop=0.15)
        self.sync.registerCallback(self._on_synced)
        self.get_logger().info('RGB-D candidate detector active; this is not a certified hazard classifier.')

    def _on_synced(self, rgb_msg, depth_msg, info_msg):
        try:
            image = self.bridge.imgmsg_to_cv2(rgb_msg, desired_encoding='bgr8')
            depth = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding='passthrough')
        except Exception as exc:
            self.get_logger().error('Image conversion failed: ' + str(exc))
            return

        if depth.ndim == 3:
            depth = depth[:, :, 0]
        depth = np.asarray(depth)
        if depth.dtype == np.uint16:
            depth = depth.astype(np.float32) / 1000.0
        else:
            depth = depth.astype(np.float32)
        if depth.shape[:2] != image.shape[:2]:
            self.get_logger().warning('RGB/depth dimensions differ; skipping metric detections.')
            return
        if len(info_msg.k) < 9 or info_msg.k[0] <= 0.0 or info_msg.k[4] <= 0.0:
            self.get_logger().warning('Invalid CameraInfo intrinsics; skipping metric detections.')
            return

        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        profiles = [
            ('red_object_candidate', self._red_mask(hsv), (0, 0, 255)),
            ('yellow_object_candidate',
             cv2.inRange(hsv, np.array([18, 100, 90]), np.array([38, 255, 255])), (0, 255, 255)),
            ('orange_object_candidate',
             cv2.inRange(hsv, np.array([5, 120, 90]), np.array([17, 255, 255])), (0, 140, 255)),
        ]
        detections = []
        markers = MarkerArray()
        delete = Marker()
        delete.action = Marker.DELETEALL
        markers.markers.append(delete)
        min_area = int(self.get_parameter('min_contour_area_px').value)
        depth_min = float(self.get_parameter('depth_min_m').value)
        depth_max = float(self.get_parameter('depth_max_m').value)
        marker_id = 0

        for label, mask, color in profiles:
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for contour in contours:
                area = float(cv2.contourArea(contour))
                if area < min_area:
                    continue
                x, y, width, height = cv2.boundingRect(contour)
                u, v = x + width // 2, y + height // 2
                patch = depth[max(0, v - 2):min(depth.shape[0], v + 3),
                              max(0, u - 2):min(depth.shape[1], u + 3)]
                valid = patch[np.isfinite(patch) & (patch >= depth_min) & (patch <= depth_max)]
                cv2.rectangle(image, (x, y), (x + width, y + height), color, 2)

                if valid.size == 0:
                    cv2.putText(image, label + ' (no depth)', (x, max(18, y - 5)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1)
                    continue

                try:
                    z = float(np.median(valid))
                    px, py, pz = deproject_pixel(
                        u, v, z, info_msg.k[0], info_msg.k[4], info_msg.k[2], info_msg.k[5])
                    point = PointStamped()
                    point.header = rgb_msg.header
                    # Pixel deprojection is in optical coordinates. Use the URDF optical frame.
                    point.header.frame_id = 'camera_optical_frame'
                    point.point.x, point.point.y, point.point.z = px, py, pz
                    mapped = self.tf_buffer.transform(point, 'map', timeout=Duration(seconds=0.15))
                except Exception as exc:
                    self.get_logger().debug('No valid map transform; coordinates withheld: ' + str(exc))
                    continue

                detections.append({
                    'label': label,
                    'source': 'rgb_hsv_candidate_plus_depth_projection',
                    'coordinate_frame': 'map',
                    'map_x': round(mapped.point.x, 3),
                    'map_y': round(mapped.point.y, 3),
                    'map_z': round(mapped.point.z, 3),
                    'depth_m': round(z, 3),
                    'bbox_xywh': [int(x), int(y), int(width), int(height)],
                    'pixel_area': round(area, 1),
                    'stamp_sec': int(rgb_msg.header.stamp.sec),
                    'stamp_nanosec': int(rgb_msg.header.stamp.nanosec),
                    'diagnostic_note': 'Color candidate only; not a validated hazard classification.'
                })
                cv2.putText(image, label + ' ' + str(round(z, 2)) + 'm',
                            (x, max(18, y - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1)

                marker = Marker()
                marker.header.frame_id = 'map'
                marker.header.stamp = rgb_msg.header.stamp
                marker.ns = 'inspection_candidates'
                marker.id = marker_id
                marker_id += 1
                marker.type = Marker.SPHERE
                marker.action = Marker.ADD
                marker.pose.position = mapped.point
                marker.pose.orientation.w = 1.0
                marker.scale.x = marker.scale.y = marker.scale.z = 0.22
                marker.color.r = color[2] / 255.0
                marker.color.g = color[1] / 255.0
                marker.color.b = color[0] / 255.0
                marker.color.a = 0.9
                markers.markers.append(marker)

        annotated = self.bridge.cv2_to_imgmsg(image, encoding='bgr8')
        annotated.header = rgb_msg.header
        self.image_pub.publish(annotated)
        output = String()
        output.data = json.dumps(detections)
        self.hazard_pub.publish(output)
        self.marker_pub.publish(markers)

    @staticmethod
    def _red_mask(hsv):
        low = cv2.inRange(hsv, np.array([0, 120, 80]), np.array([10, 255, 255]))
        high = cv2.inRange(hsv, np.array([170, 120, 80]), np.array([180, 255, 255]))
        return cv2.bitwise_or(low, high)


def main(args=None):
    rclpy.init(args=args)
    node = RGBDHazardCandidateDetector()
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
