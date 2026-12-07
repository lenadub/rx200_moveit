import math

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.time import Time
from std_msgs.msg import String
from moveit_msgs.msg import (
    MotionPlanRequest,
    Constraints,
    PositionConstraint,
    OrientationConstraint,
    JointConstraint,
    MoveItErrorCodes,
)
from moveit_msgs.action import MoveGroup
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose, PoseArray, Quaternion
from tf2_ros import Buffer, TransformListener


CUBE_COLOURS = ('red', 'yellow', 'blue')


class RX200MoveItActionClient(Node):

    def __init__(self):
        super().__init__('action_client')
#connecting to the MoveIt action server 
        self._client = ActionClient(self, MoveGroup, '/move_action')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

#Identifying the rx200 joints
        self.arm_group = 'interbotix_arm'
        self.gripper_group = 'interbotix_gripper'
        self.ee_link = 'rx200/ee_gripper_link'
        self.ref_frame = 'rx200/base_link'
        self.gripper_joint = 'left_finger'
#Defining a safe distance above the pick and place coords to showcase straightline movement and prevent sliding
        self.pick_clearance = 0.15
        self.place_clearance = 0.15
#Flags to prevent overlapping tasks
        self.busy = False
        self.sequence_steps = []
        self.step_index = 0
        self.grasp_pitch_degrees = None
        self.grasp_wrist_z = None

#Creating a timer to allow the rx200 to settle in between movements within a task - preventing position mismatch
        self.settle_timer = None
#Creating a topic which the action client publishes to, detailing the activity status of the rx200
        self.status_pub = self.create_publisher(String, 'robot_status', 10)
        self.stack_order = ()
        self.stack_level = 0
        self.moving_to_observation = False
        self.observed_view = None
        self.observation_timer = None
        self.declare_parameter('stack_xyz', [0.25, 0.18, 0.0])
        self.declare_parameter('cube_height', 0.04)
        self.declare_parameter('grasp_offset', 0.030)
        self.declare_parameter('automatic_pick_pitch', True)
        self.declare_parameter('pick_pitch_degrees', 20.0)
        self.declare_parameter('place_offset', 0.0)
        self.declare_parameter('observation_xyz', [0.147, 0.0, 0.374])
        self.declare_parameter('observation_roll_degrees', 0.0)
        self.declare_parameter('observation_pitch_degrees', 46.143)
        self.declare_parameter('observation_yaw_degrees', -0.176)
        self.declare_parameter('observation_xyz_2', [0.281, -0.001, 0.370])
        self.declare_parameter('observation_roll_degrees_2', 0.0)
        self.declare_parameter('observation_pitch_degrees_2', 35.596)
        self.declare_parameter('observation_yaw_degrees_2', -0.176)
        self.declare_parameter('observation_view', 1)
        self.declare_parameter('observation_fallback_seconds', 2.0)
        self.create_subscription(String, 'stack_order', self.set_stack_order, 10)
        self.create_subscription(
            PoseArray, '/cube_localization/positions', self.on_cube_positions, 10,
        )
#Checking if MoveIt server is available 
        self.get_logger().info('RX200 MoveIt client started; waiting for MoveIt')
        self.server_timer = self.create_timer(1.0, self.check_moveit_server)

#Publishes the rx200 status to the robot_status topic and logs it in the terminal
    def publish_status(self, status):
        msg = String()
        msg.data = status
        self.status_pub.publish(msg)
        self.get_logger().info(f'Robot status: {status}')

#Checks if inputted coords lie within a measured 'safe distance' - this was measured by experimentation to be limits of reliable safe movement
#May be redundant with GUI validation but was written early in project
    def validate_position(self, x, y):
        return math.hypot(x, y) <= 0.55
#Checking for MoveIt server and publishing that rx200 is ready for a task
    def check_moveit_server(self):
        if self._client.server_is_ready():
            self.server_timer.cancel()
            self.publish_status('IDLE')

    def clear_stack(self):
        self.cancel_observation_fallback()
        self.stack_order = ()
        self.moving_to_observation = False

    def set_stack_order(self, msg):
        if self.busy:
            return
        order = tuple(msg.data.lower().split())
        if len(set(order)) != len(order) or not set(order) <= set(CUBE_COLOURS):
            self.get_logger().warning('Use distinct colours from red, yellow and blue')
            return
        if not order:
            self.clear_stack()
            return
        if not self._client.server_is_ready():
            self.get_logger().warning('MoveIt is unavailable')
            return
        try:
            step = self.observation_step()
        except ValueError as exc:
            self.get_logger().warning(str(exc))
            return
        self.stack_order = order
        self.stack_level = 0
        self.moving_to_observation = True
        self.start_sequence([('gripper', True, 'open gripper'), step])

    def ready_for_cube(self):
        self.publish_status('IDLE')
        colour = self.stack_order[self.stack_level]
        self.get_logger().info(f'Waiting for {colour} cube detection at observation view {self.observed_view}')
        delay = self.get_parameter('observation_fallback_seconds').value
        if self.observed_view == 1 and math.isfinite(delay) and delay > 0.0:
            self.observation_timer = self.create_timer(delay, self.try_second_observation_view)

    def cancel_observation_fallback(self):
        if self.observation_timer is not None:
            self.observation_timer.cancel()
            self.destroy_timer(self.observation_timer)
            self.observation_timer = None

    def try_second_observation_view(self):
        if self.observation_timer is None:
            return
        self.cancel_observation_fallback()
        if self.busy or not self.stack_order:
            return
        try:
            step = self.observation_step(view=2)
        except ValueError as exc:
            self.fail_sequence(f'Cannot switch to observation view 2: {exc}')
            return
        colour = self.stack_order[self.stack_level]
        self.get_logger().info(f'No usable {colour} cube detection at view 1. Switching to view 2.')
        self.moving_to_observation = True
        self.start_sequence([step])

    def observation_step(self, view=None):
        if view is None:
            view = self.get_parameter('observation_view').value
        if view not in (1, 2):
            raise ValueError('Set observation_view to 1 or 2')
        suffix = '_2' if view == 2 else ''
        xyz = self.get_parameter(f'observation_xyz{suffix}').value
        rpy = tuple(self.get_parameter(f'observation_{axis}_degrees{suffix}').value
                    for axis in ('roll', 'pitch', 'yaw'))
        if (
            len(xyz) != 3 or not all(map(math.isfinite, (*xyz, *rpy)))
            or not 0 < xyz[2] <= 0.4 or math.hypot(*xyz[:2]) > 0.55
            or any(abs(angle) > 180 for angle in rpy)
        ):
            raise ValueError('Check the observation position and orientation parameters')
        return ('observe', (*xyz, *rpy, view), f'move to observation view {view}')

    def sample_is_fresh(self, stamp):
        now = self.get_clock().now()
        age = now - Time.from_msg(stamp, clock_type=now.clock_type)
        return 0 <= age.nanoseconds <= 500_000_000

    def on_cube_positions(self, msg):
        if self.busy or not self.stack_order or len(msg.poses) != len(CUBE_COLOURS):
            return
        if msg.header.frame_id != self.ref_frame or not self.sample_is_fresh(msg.header.stamp):
            return
        colour = self.stack_order[self.stack_level]
        position = msg.poses[CUBE_COLOURS.index(colour)].position
        x, y, centre_z = position.x, position.y, position.z
        if not all(map(math.isfinite, (x, y, centre_z))) or not self.validate_position(x, y):
            return
        if not self._client.server_is_ready():
            self.get_logger().warning('MoveIt is unavailable')
            return
        site = self.get_parameter('stack_xyz').value
        height = self.get_parameter('cube_height').value
        offset = self.get_parameter('grasp_offset').value
        place_offset_override = self.get_parameter('place_offset').value
        place_offset = place_offset_override or offset
        automatic_pitch = self.get_parameter('automatic_pick_pitch').value
        pick_pitch = self.get_parameter('pick_pitch_degrees').value
        if (
            len(site) != 3 or not all(map(math.isfinite, (*site, height, offset, place_offset)))
            or not self.validate_position(*site[:2])
            or not 0 < height <= 0.10
            or not 0 < offset < self.pick_clearance
            or not 0 < place_offset < self.place_clearance
        ):
            self.get_logger().warning('Check stack_xyz, cube_height, grasp_offset and place_offset')
            return
        if not automatic_pitch and not -90.0 <= pick_pitch <= 90.0:
            self.get_logger().warning('Set manual pickup pitch between -90 and 90 degrees')
            return
        pick_z = site[2]
        place_z = site[2] + self.stack_level * height
        if (
            abs(centre_z - (pick_z + height / 2)) > 0.02 or math.hypot(x - site[0], y - site[1]) < 2 * height
            or max(pick_z + self.pick_clearance, place_z + self.place_clearance) > 0.4
        ):
            self.get_logger().warning('Detected cube must be on the table and clear of the stack site')
            return
        place_x, place_y = site[:2]
        pick_hover = (x, y, pick_z + self.pick_clearance)
        pick_target = (x, y, pick_z + offset)
        place_hover = (place_x, place_y, place_z + self.place_clearance)
        place_target = (place_x, place_y, place_z + place_offset)
        placement_height_change = place_z - pick_z if automatic_pitch and not place_offset_override else None
        if automatic_pitch:
            reach = max(math.hypot(x, y), math.hypot(place_x, place_y))
            pitches = self.pick_pitch_options(reach, place_hover[2])
            pick_step = ('automatic_pick', (*pick_target, pitches), 'move to pick')
            minimum_lift_z = pick_z + min(self.pick_clearance, offset + height + 0.005)
            lift_step = ('lift_from_pick', (*pick_hover, minimum_lift_z), 'lift object')
            place_pitch = None  # Use the measured grasp pitch when these steps run.
        else:
            pick_step = ('pitched_arm', (*pick_target, pick_pitch), 'move to pick')
            lift_step = ('pitched_arm', (*pick_hover, pick_pitch), 'lift object')
            place_pitch = pick_pitch
        steps = [
            pick_step,
            ('gripper', False, 'grasp object'),
            lift_step,
            ('pitched_arm', (*place_hover, place_pitch), 'above place'),
            ('place_cube', (*place_target, place_pitch, placement_height_change), 'lower to place'),
            ('gripper', True, 'release object'),
            ('pitched_arm', (*place_hover, place_pitch), 'lift gripper'),
        ]
        if self.stack_level + 1 < len(self.stack_order):
            try:
                steps.append(self.observation_step())
            except ValueError as exc:
                self.get_logger().warning(str(exc))
                return
        self.start_sequence(steps)

    def start_sequence(self, steps):
        self.cancel_observation_fallback()
        self.sequence_steps = steps
        self.step_index = 0
        self.grasp_pitch_degrees = None
        self.grasp_wrist_z = None
        self.busy = True

#Publishes that the rx200 is performing a task
        self.publish_status('BUSY')
        self.send_next_step()

#Reads the next step and sends the correct command 
    def send_next_step(self):
#if the step index is >= the length of the sequence list, the task is complete and publishes as such
        if self.step_index >= len(self.sequence_steps):
            self.busy = False
            if self.moving_to_observation:
                self.moving_to_observation = False
                self.ready_for_cube()
                return
            self.stack_level += 1
            if self.stack_level < len(self.stack_order):
                self.ready_for_cube()
                return
            self.clear_stack()
            self.publish_status('SUCCESS')
            self.publish_status('IDLE')
            return

#Extracts the movement type, target and label
        kind, value, label = self.sequence_steps[self.step_index]
        self.get_logger().info(f'Step {self.step_index + 1}: {label}')

        try:
            if kind in ('pitched_arm', 'place_cube'):
                x, y, z, pitch = value[:4]
                if pitch is None:
                    pitch = self.grasp_pitch_degrees
                if pitch is None:
                    self.fail_sequence('Grasp pitch is unavailable for placement')
                    return
                if kind == 'place_cube':
                    height_change = value[4]
                    if height_change is not None:
                        z = self.grasp_wrist_z + height_change
                    self.send_ee_pose(x, y, z, pitch_degrees=pitch, position_tolerance=0.003)
                else:
                    self.send_ee_pose(x, y, z, pitch_degrees=pitch)
            elif kind == 'automatic_pick':
                x, y, z, pitches = value
                yaw = math.atan2(y, x)
                orientations = [
                    self.arm_orientation(0.0, math.radians(pitch), yaw)
                    for pitch in pitches
                ]
                self.get_logger().info(f'Pickup pitch options: {pitches} deg')
                self.send_ee_goal(x, y, z, orientations)
            elif kind == 'lift_from_pick':
                x, y, z, minimum_z = value
                grasp = self.tf_buffer.lookup_transform(self.ref_frame, self.ee_link, Time())
                if not self.sample_is_fresh(grasp.header.stamp):
                    self.fail_sequence('Gripper transform is stale at pickup')
                    return
                self.grasp_wrist_z = grasp.transform.translation.z
                rotation = grasp.transform.rotation
                yaw = math.atan2(y, x)
                forward_x = 1.0 - 2.0 * (rotation.y**2 + rotation.z**2)
                forward_y = 2.0 * (rotation.w * rotation.z + rotation.x * rotation.y)
                forward_down = 2.0 * (rotation.w * rotation.y - rotation.z * rotation.x)
                forward_radial = forward_x * math.cos(yaw) + forward_y * math.sin(yaw)
                self.grasp_pitch_degrees = math.degrees(math.atan2(forward_down, forward_radial))
                self.get_logger().info(f'Pickup wrist pitch: {self.grasp_pitch_degrees:.1f} deg')
                self.get_logger().info(f'Lift target height: {minimum_z:.3f} to {z:.3f} m')
                self.send_ee_goal(x, y, z, [rotation], minimum_z=minimum_z)
            elif kind == 'observe':
                self.send_ee_pose(
                    *value[:3], roll_degrees=value[3], pitch_degrees=value[4],
                    yaw_degrees=value[5],
                )
            else:
                self.send_gr_pose(value)
        except Exception as exc:
            self.fail_sequence(f'Could not send {label}: {exc}')

    @staticmethod
    def pick_pitch_options(reach, placement_hover_z):
        # Taller placement goals need more wrist clearance to keep the grasp pitch.
        if reach <= 0.42:
            if placement_hover_z > 0.20:
                return (65.0, 70.0, 72.0)
            return (75.0, 80.0, 83.0)
        if reach <= 0.50:
            return (50.0, 55.0, 60.0, 65.0, 70.0, 75.0)
        return (10.0, 20.0, 30.0)

    def fail_sequence(self, reason):
        self.get_logger().error(reason)
        self.clear_stack()
        self.busy = False
        self.publish_status('FAILED')

#Creating the end-effector pose
    def send_ee_pose(self, x, y, z, *,
                     pitch_degrees=0.0, roll_degrees=0.0, yaw_degrees=None,
                     position_tolerance=0.005):
        yaw = math.atan2(y, x) if yaw_degrees is None else math.radians(yaw_degrees)
        roll = math.radians(roll_degrees)
        pitch = math.radians(pitch_degrees)
        self.get_logger().info(
            f'Pose target: ({x:.3f}, {y:.3f}, {z:.3f}), '
            f'pitch={pitch_degrees:.1f} deg, '
            f'yaw={math.degrees(yaw):.1f} deg, frame={self.ref_frame}'
        )
        self.send_ee_goal(
            x, y, z, [self.arm_orientation(roll, pitch, yaw)],
            position_tolerance=position_tolerance,
        )

    @staticmethod
    def arm_orientation(roll, pitch, yaw):
        cos_roll = math.cos(roll / 2)
        sine_roll = math.sin(roll / 2)
        cos_pitch = math.cos(pitch / 2)
        sine_pitch = math.sin(pitch / 2)
        cos_yaw = math.cos(yaw / 2)
        sine_yaw = math.sin(yaw / 2)
        return Quaternion(
            x=sine_roll * cos_pitch * cos_yaw - cos_roll * sine_pitch * sine_yaw,
            y=cos_roll * sine_pitch * cos_yaw + sine_roll * cos_pitch * sine_yaw,
            z=cos_roll * cos_pitch * sine_yaw - sine_roll * sine_pitch * cos_yaw,
            w=cos_roll * cos_pitch * cos_yaw + sine_roll * sine_pitch * sine_yaw,
        )

    def send_ee_goal(self, x, y, z, orientations, *, minimum_z=None, position_tolerance=0.005):
        req = MotionPlanRequest()
        req.group_name = self.arm_group
        req.allowed_planning_time = 7.0
        req.num_planning_attempts = 3
        req.max_velocity_scaling_factor = 0.10
        req.max_acceleration_scaling_factor = 0.10

        pc = PositionConstraint()
        pc.header.frame_id = self.ref_frame
        pc.link_name = self.ee_link
        sp = SolidPrimitive()
        target = Pose()
        target.position.x = float(x)
        target.position.y = float(y)
        target.orientation.w = 1.0
        if minimum_z is not None and minimum_z < z:
            sp.type = SolidPrimitive.CYLINDER
            sp.dimensions = [z - minimum_z, position_tolerance]
            target.position.z = (minimum_z + z) / 2.0
        else:
            sp.type = SolidPrimitive.SPHERE
            sp.dimensions = [position_tolerance]
            target.position.z = float(z)
        pc.constraint_region.primitives = [sp]
        pc.constraint_region.primitive_poses = [target]
        pc.weight = 1.0

        for orientation in orientations:
            oc = OrientationConstraint()
            oc.header.frame_id = self.ref_frame
            oc.link_name = self.ee_link
            oc.orientation = orientation
            oc.absolute_x_axis_tolerance = 0.05
            oc.absolute_y_axis_tolerance = 0.05
            oc.absolute_z_axis_tolerance = 0.05
            oc.weight = 0.5
            req.goal_constraints.append(Constraints(
                position_constraints=[pc], orientation_constraints=[oc],
            ))

        goal = MoveGroup.Goal()
        goal.request = req
        goal.planning_options.plan_only = False
        goal.planning_options.replan = True
        goal.planning_options.look_around = False

        future = self._client.send_goal_async(goal, feedback_callback=self._feedback_cb)
        future.add_done_callback(self._goal_response_cb)
 
    def send_gr_pose(self, open_gripper):
        req = MotionPlanRequest()
        req.group_name = self.gripper_group
        req.allowed_planning_time = 2.0
        req.num_planning_attempts = 1

        jc = JointConstraint()
        jc.joint_name = self.gripper_joint
#Measured Gripper values to grip the object safely
        open_position = 0.037 if self.stack_order else 0.045
        GRIPPER_CLOSED = 0.030

        

        jc.position = open_position if open_gripper else GRIPPER_CLOSED

        jc.tolerance_above = 0.001
        jc.tolerance_below = 0.001
        jc.weight = 1.0

        self.get_logger().info(
            f'Gripper target position: {jc.position}'
    )

        gc = Constraints()
        gc.joint_constraints = [jc]
        req.goal_constraints = [gc]

        goal = MoveGroup.Goal()
        goal.request = req
        goal.planning_options.plan_only = False
        future = self._client.send_goal_async(goal)
        future.add_done_callback(self._goal_response_cb)

    def _goal_response_cb(self, future):
        try:
            handle_goal = future.result()
            if not handle_goal.accepted:
                self.fail_sequence('Goal rejected by MoveIt')
                return
            self.get_logger().info('Goal accepted')
            result_future = handle_goal.get_result_async()
            result_future.add_done_callback(self._result_cb)
        except Exception as exc:
            self.fail_sequence(f'Goal response error: {exc}')

    def _feedback_cb(self, feedback_msg):
        self.get_logger().info(f'Current State: {feedback_msg.feedback.state}')

#Resuming execution after movement has settled
    def resume_after_settle(self):
        self.settle_timer.cancel()
        self.destroy_timer(self.settle_timer)
        self.settle_timer = None

        if self.busy:
            self.send_next_step()

    def _result_cb(self, future):
        try:
            wrapped_result = future.result()
            code = wrapped_result.result.error_code.val
            self.get_logger().info(f'[RESULTS] Result Code: {code}')
            if code != MoveItErrorCodes.SUCCESS:
                self.fail_sequence(f'MoveIt failed at step {self.step_index + 1}: code {code}')
                return

            completed_kind, completed_value, _ = self.sequence_steps[self.step_index]
            self.step_index += 1
            if completed_kind == 'observe':
                self.observed_view = completed_value[6]
                self.send_next_step()
                return

            self.settle_timer = self.create_timer(0.75, self.resume_after_settle)

        except Exception as exc:
            self.fail_sequence(f'Result callback error: {exc}')


def main(args=None):
    rclpy.init(args=args)
    node = RX200MoveItActionClient()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
