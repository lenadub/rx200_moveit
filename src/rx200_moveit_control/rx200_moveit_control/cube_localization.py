import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
import math
import struct
from collections import deque
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import Buffer, TransformListener
from tf2_ros import TransformException
from tf2_geometry_msgs import do_transform_point
from geometry_msgs.msg import PointStamped
from rclpy.time import Time
from std_msgs.msg import Header
from geometry_msgs.msg import Pose, PoseArray

class CubeLocalization:
    def __init__(self, node):
        self.node = node

        self.tf_buffer = Buffer()

        self.tf_listener = TransformListener(self.tf_buffer, self.node)

        self.target_frame = 'rx200/base_link'

        self.cloud_subscriber = self.node.create_subscription(
            PointCloud2,
            self.node.declare_parameter('pointcloud_topic', '/pc_filter/pointcloud/objects').value,
            self.cloud_callback,
            qos_profile_sensor_data
        )

        self.center_history = {
            "red": deque(maxlen=5),
            "yellow": deque(maxlen=5),
            "blue": deque(maxlen=5)
        }

        self.marker_publisher = self.node.create_publisher(MarkerArray, '/cube_localization/markers', 10)

        self.node.get_logger().info("Initializing cube localization")

        #Publishes coordinates in the following order: red, yellow, blue. If a cube is not detected, the coordinates will be NaN.
        self.position_publisher = self.node.create_publisher(PoseArray, '/cube_localization/positions', 10)

        self.detection_publishers = {
            color: self.node.create_publisher(PointStamped, f'cube_detection/{color}', 10)
            for color in self.center_history
        }

    def color_classification(self, r, g, b):

        if r>1.5 * g and r > 1.5 * b and r > 60:
            return "red"
        elif r > 70 and g > 60 and r > 1.4 * b and g > 1.4 * b:
            return "yellow"
        elif b > 1.3 * r and b > 1.2 * g and b > 20:
            return "blue"
        return None

    def calculate_cube_center(self, points):

        if len(points) < 30:
            return None

        x = sum(point[0] for point in points) / len(points)
        y = sum(point[1] for point in points) / len(points)
        z = sum(point[2] for point in points) / len(points)

        return (x, y, z)

    def smooth_center(self, color, center):
        history = self.center_history[color]
        if center is None:
            history.clear()
            return None

        history.append(center)

        x = sum (point[0] for point in history) / len(history)
        y = sum (point[1] for point in history) / len(history)
        z = sum (point[2] for point in history) / len(history)

        return (x, y, z)

    def publish_markers(self, header, centers):

        marker_array = MarkerArray()

        colors = {
            "red": (1.0, 0.0, 0.0),
            "yellow": (1.0, 1.0, 0.0),
            "blue": (0.0, 0.0, 1.0)
        }

        for index, (color, center) in enumerate(centers.items()):

            marker = Marker()
            marker.header = header
            marker.ns = "cube_centers"
            marker.id = index
            marker.type = Marker.SPHERE

            if center is None:
                marker.action = Marker.DELETE
            else:
                marker.action = Marker.ADD
                marker.pose.position.x = float(center[0])
                marker.pose.position.y = float(center[1])
                marker.pose.position.z = float(center[2])

                marker.pose.orientation.w = 1.0

                marker.scale.x = 0.01
                marker.scale.y = 0.01
                marker.scale.z = 0.01

                r,g,b = colors[color]
                marker.color.r = r
                marker.color.g = g
                marker.color.b = b
                marker.color.a = 1.0

                marker.lifetime.sec = 1

            marker_array.markers.append(marker)

        self.marker_publisher.publish(marker_array)

    def publish_positions(self, header, robot_centers):
        msg = PoseArray()
        msg.header = header

        for color in ["red", "yellow", "blue"]:
            center = robot_centers[color]
            pose = Pose()
            if center is not None:
                pose.position.x = float(center[0])
                pose.position.y = float(center[1])
                pose.position.z = float(center[2])
            else:
                pose.position.x = float('nan')
                pose.position.y = float('nan')
                pose.position.z = float('nan')

            pose.orientation.w = 1.0

            msg.poses.append(pose)

        self.position_publisher.publish(msg)

    def get_transformed_point(self, header):

        try:
            timestamp = Time.from_msg(header.stamp)

            if timestamp.nanoseconds == 0:
                self.node.get_logger().warning("No valid tranformation found", throttle_duration_sec=2.0)
                return None

            transform = self.tf_buffer.lookup_transform(
                self.target_frame,
                header.frame_id,
                timestamp,
            )

            return transform

        except TransformException as e:
            self.node.get_logger().warning(f"Transform error: {e}", throttle_duration_sec=2.0)
            return None

    def transform_center(self, center, header, transform):
        if center is None or transform is None:
            return None

        point = PointStamped()
        point.header = header
        point.point.x = float(center[0])
        point.point.y = float(center[1])
        point.point.z = float(center[2])

        transformed_point = do_transform_point(point, transform)

        return (transformed_point.point.x, transformed_point.point.y, transformed_point.point.z)

    def top_center(self, points, header, transform):
        if len(points) < 30:
            return None

        # Project onto the robot's vertical axis before choosing the top surface.
        rotation = transform.transform.rotation
        zx = 2 * (rotation.x * rotation.z - rotation.w * rotation.y)
        zy = 2 * (rotation.y * rotation.z + rotation.w * rotation.x)
        zz = 1 - 2 * (rotation.x ** 2 + rotation.y ** 2)
        heights = [zx * x + zy * y + zz * z for x, y, z in points]
        top = sorted(heights)[int(0.95 * (len(heights) - 1))]
        surface = [point for point, height in zip(points, heights) if abs(height - top) <= 0.003]
        if len(surface) < 5:
            return None

        center = tuple(math.fsum(axis) / len(surface) for axis in zip(*surface))
        return self.transform_center(center, header, transform)

    def publish_detections(self, robot_header, cloud_header, points_by_color, transform):
        if transform is None:
            return
        for color, points in points_by_color.items():
            center = self.top_center(points, cloud_header, transform)
            if center is None:
                continue
            detection = PointStamped()
            detection.header = robot_header
            detection.point.x, detection.point.y, detection.point.z = center
            self.detection_publishers[color].publish(detection)

    def cloud_callback(self, msg):
        points = point_cloud2.read_points(msg, field_names=("x", "y", "z", "rgb"), skip_nans=True)
        red_points = []
        yellow_points = []
        blue_points = []
        for point in points:
            x, y, z, rgb = point

            if not all(map(math.isfinite, (x, y, z))):
                continue
            rgb_int = int(rgb) if hasattr(rgb, '__index__') else struct.unpack('I', struct.pack('f', rgb))[0]

            r = (rgb_int >> 16) & 255
            g = (rgb_int >> 8) & 255
            b = rgb_int & 255

            color = self.color_classification(r, g, b)
            if color == "red":
                red_points.append((x, y, z))
            elif color == "yellow":
                yellow_points.append((x, y, z))
            elif color == "blue":
                blue_points.append((x, y, z))

        camera_centers = {
            "red": self.calculate_cube_center(red_points),
            "yellow": self.calculate_cube_center(yellow_points),
            "blue": self.calculate_cube_center(blue_points)
        }

        transform = self.get_transformed_point(msg.header)
        robot_centers = {}

        for color, center in camera_centers.items():
            robot_center = self.transform_center(center, msg.header, transform)
            robot_centers[color] = self.smooth_center(color, robot_center)

        robot_header = Header()
        robot_header.frame_id = self.target_frame
        robot_header.stamp = msg.header.stamp

        self.publish_markers(robot_header, robot_centers)
        self.publish_positions(robot_header, robot_centers)
        self.publish_detections(
            robot_header, msg.header,
            {'red': red_points, 'yellow': yellow_points, 'blue': blue_points},
            transform,
        )

        output = ""

        output += f"Total points: {len(red_points) + len(yellow_points) + len(blue_points)}\n"

        for color in camera_centers:
            output += f"\n{color.upper()}\n"
            camera_position = camera_centers[color]
            robot_position = robot_centers[color]

            if camera_position is not None:
                x, y, z = camera_position
                output += f"Camera Position: x={x:.4f}, y={y:.4f}, z={z:.4f}\n"

            else:
                output += "Cube not detected\n"

            if robot_position is not None:
                x, y, z = robot_position
                output += f"Robot Position: x={x:.4f}, y={y:.4f}, z={z:.4f}\n"
            else:
                output += "Robot position not available\n"

        self.node.get_logger().info(output, throttle_duration_sec=2.0)

def main(args=None):
    rclpy.init(args=args)
    node = Node('cube_localization')
    CubeLocalization(node)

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
