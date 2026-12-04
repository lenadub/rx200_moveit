import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
import struct
from collections import deque
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import Buffer, TransformListener, TransformException
from tf2_geometry_msgs import do_transform_point
from geometry_msgs.msg import PointStamped, Pose, PoseArray
from rclpy.time import Time
from std_msgs.msg import Header

class CubeLocalization:
    def __init__(self, node):
        self.node = node

        self.tf_buffer = Buffer()

        self.tf_listener = TransformListener(self.tf_buffer, self.node)

        self.target_frame = 'rx200/base_link'

        self.cloud_subscriber = self.node.create_subscription(
            PointCloud2,
            '/pc_filter/pointcloud/objects',
            self.cloud_callback,
            10
        )

        #Store the last 5 detected centers for each color to smooth the position
        self.center_history = {
            "red": deque(maxlen=5),
            "yellow": deque(maxlen=5),
            "blue": deque(maxlen=5)
        }

        self.marker_publisher = self.node.create_publisher(MarkerArray, '/cube_localization/markers', 10)

        self.node.get_logger().info("Initializing cube localization")

        #Publishes coordinates in the following order: red, yellow, blue. If a cube is not detected, the coordinates will be NaN.
        self.position_publisher = self.node.create_publisher(PoseArray, '/cube_localization/positions', 10)

    def color_classification(self, r, g, b):

        if r>1.5 * g and r > 1.5 * b and r > 60:
            return "red"
        elif r > 70 and g > 60 and r > 1.4 * b and g > 1.4 * b:
            return "yellow"
        elif b > 1.3 * r and b > 1.2 * g and b > 20:
            return "blue"
        return None

    def calculate_cube_center(self, points):

        #under 30 points, we cannot conclude this is a cube
        if len(points) < 30:
            return None

        x = sum(point[0] for point in points) / len(points)
        y = sum(point[1] for point in points) / len(points)
        z = sum(point[2] for point in points) / len(points)

        return (x, y, z)

    def smooth_center(self, color, center):
        """Takes the last five detected positions and calculates their average
        to reduce large variations between consecutive detections."""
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
        """Display the cube centers in Rviz if they are detected.
        Helps debugging cube detection."""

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

            # if the cube is not detected the marker doesn't appear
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
        """Sends the positions to the action client"""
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
        """transform cube center coordinates from camera frame to robot base frame"""
        if center is None or transform is None:
            return None

        point = PointStamped()
        point.header = header
        point.point.x = float(center[0])
        point.point.y = float(center[1])
        point.point.z = float(center[2])

        transformed_point = do_transform_point(point, transform)

        return (transformed_point.point.x, transformed_point.point.y, transformed_point.point.z)

    def cloud_callback(self, msg):
        # Read the point cloud
        points = point_cloud2.read_points(msg, field_names=("x", "y", "z", "rgb"), skip_nans=True)
        red_points = []
        yellow_points = []
        blue_points = []
        for point in points:
            x, y, z, rgb = point

            #Extracting RGB value
            rgb_int = struct.unpack('I', struct.pack('f', rgb))[0]

            r = (rgb_int >> 16) & 255
            g = (rgb_int >> 8) & 255
            b = rgb_int & 255

            #Classify point by color
            color = self.color_classification(r, g, b)
            if color == "red":
                red_points.append((x, y, z))
            elif color == "yellow":
                yellow_points.append((x, y, z))
            elif color == "blue":
                blue_points.append((x, y, z))

        #Calculate cube centers in camera frame
        camera_centers = {
            "red": self.calculate_cube_center(red_points),
            "yellow": self.calculate_cube_center(yellow_points),
            "blue": self.calculate_cube_center(blue_points)
        }

        #Transform cube centers to robot base frame and smoothing the positions
        transform = self.get_transformed_point(msg.header)
        robot_centers = {}

        for color, center in camera_centers.items():
            robot_center = self.transform_center(center, msg.header, transform)
            robot_centers[color] = self.smooth_center(color, robot_center)

        #Publish markers and positions
        robot_header = Header()
        robot_header.frame_id = self.target_frame
        robot_header.stamp = msg.header.stamp

        self.publish_markers(robot_header, robot_centers)
        self.publish_positions(robot_header, robot_centers)

        #Logging for debugging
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
    cube_localization = CubeLocalization(node)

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