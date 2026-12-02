import math

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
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
from geometry_msgs.msg import PoseArray, PoseStamped, Quaternion


CUBE_COLOURS = ('red', 'yellow', 'blue')
PICK_XY_TOLERANCE = 0.004
MAX_HOVER_XY_CORRECTION = 0.020
MIN_HOVER_IMPROVEMENT = 0.001


class RX200MoveItActionClient(Node):

    def __init__(self):
        super().__init__('action_client')
#connecting to the MoveIt action server 
        self._client = ActionClient(self, MoveGroup, '/move_action')
        # Read the measured tool pose for pickup alignment.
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

#Creating a timer to allow the rx200 to settle in between movements within a task - preventing position mismatch
        self.settle_timer = None
#Creating a topic which the action client publishes to, detailing the activity status of the rx200
        self.status_pub = self.create_publisher(String, 'robot_status', 10)
        self.stack_order = ()
        self.stack_level = 0
        self.moving_to_observation = False
        self.declare_parameter('stack_xyz', [0.0, 0.0, 0.0])
        self.declare_parameter('cube_height', 0.0)
        self.declare_parameter('grasp_offset', 0.045)
        self.declare_parameter('pick_pitch_degrees', 0.0)
        self.declare_parameter('place_pitch_degrees', 0.0)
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
        self.start_sequence([step])

    def ready_for_cube(self):
        self.publish_status('IDLE')
        self.get_logger().info(f'Waiting for {self.stack_order[self.stack_level]} cube detection')

    def observation_step(self):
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
        return ('observe', (*xyz, *rpy), f'move to observation view {view}')

    def check_pick_alignment(self, target, *, allow_correction, at_grasp=False):
        transform = self.tf_buffer.lookup_transform(self.ref_frame, self.ee_link, Time())
        if not self.sample_is_fresh(transform.header.stamp):
            raise ValueError('Cannot verify pickup alignment with stale tool TF')
        actual = transform.transform.translation
        x, y, z = target
        dx, dy = x - actual.x, y - actual.y
        error = math.hypot(dx, dy)
        if not math.isfinite(error):
            raise ValueError('Cannot verify pickup alignment with invalid tool coordinates')
        if at_grasp:
            self.check_grasp_alignment(dx, dy, transform.transform.rotation)
            self.step_index += 1
            self.send_next_step()
            return
        self.get_logger().info(
            f'Pickup XY error: {error * 1000:.1f} mm; '
            f'target minus actual ({dx * 1000:+.1f}, {dy * 1000:+.1f}) mm'
        )
        if error <= PICK_XY_TOLERANCE:
            self.step_index += 1
        elif allow_correction and error <= MAX_HOVER_XY_CORRECTION:
            if not math.isfinite(actual.z) or actual.z < z - 0.050:
                raise ValueError('Tool is too low for an automatic hover correction')
            previous_error = self.hover_correction_error
            if previous_error is not None and error > previous_error - MIN_HOVER_IMPROVEMENT:
                raise ValueError('Hover correction did not improve XY alignment enough')
            previous_kind, previous_pose, _ = self.sequence_steps[self.step_index - 1]
            previous_x, previous_y = previous_pose[:2]
            corrected = (previous_x + dx, previous_y + dy, z)
            if math.hypot(corrected[0] - x, corrected[1] - y) > MAX_HOVER_XY_CORRECTION:
                raise ValueError('Total hover correction would exceed 20 mm')
            if not self.validate_position(*corrected[:2]):
                raise ValueError('Automatic hover correction would exceed the workspace')
            self.hover_correction_error = error
            recheck = 'align_pick' if previous_error is None else 'check_pick_xy'
            self.get_logger().info(
                f'Automatic hover correction X/Y: ({dx * 1000:+.1f}, {dy * 1000:+.1f}) mm'
            )
            self.sequence_steps[self.step_index:self.step_index + 1] = [
                (previous_kind, (*corrected, *previous_pose[3:]), 'correct pickup hover'),
                (recheck, target, 'recheck hover alignment'),
            ]
        else:
            raise ValueError(f'Pickup XY error is {error * 1000:.1f} mm; stopping the sequence')
        self.send_next_step()

    def check_grasp_alignment(self, dx, dy, rotation):
        across_x = 2 * (rotation.x * rotation.y - rotation.w * rotation.z)
        across_y = 1 - 2 * (rotation.x ** 2 + rotation.z ** 2)
        length = math.hypot(across_x, across_y)
        if not math.isfinite(length) or length < 1e-6:
            raise ValueError('Cannot determine the jaw direction from tool TF')
        along = (across_y * dx - across_x * dy) / length
        across = (across_x * dx + across_y * dy) / length
        self.get_logger().info(
            f'Grasp alignment: {along * 1000:+.1f} mm along jaws, '
            f'{across * 1000:+.1f} mm across jaws'
        )
        if abs(across) > PICK_XY_TOLERANCE:
            raise ValueError('Grasp alignment is outside the along-jaw or across-jaw tolerance')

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
        place_offset = self.get_parameter('place_offset').value or offset
        pick_pitch = self.get_parameter('pick_pitch_degrees').value
        place_pitch = self.get_parameter('place_pitch_degrees').value
        if (
            len(site) != 3 or not all(map(math.isfinite, (*site, height, offset, place_offset)))
            or not self.validate_position(*site[:2])
            or not 0 < height <= 0.10
            or not 0 < offset < self.pick_clearance
            or not 0 < place_offset < self.place_clearance
        ):
            self.get_logger().warning('Check stack_xyz, cube_height, grasp_offset and place_offset')
            return
        if not all(-90.0 <= pitch <= 90.0 for pitch in (pick_pitch, place_pitch)):
            self.get_logger().warning('Set pickup and placement pitch between -90 and 90 degrees')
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
        steps = [
            ('pitched_arm', (*pick_hover, pick_pitch), 'above pick'),
            ('align_pick', pick_hover, 'check hover alignment'),
            ('gripper', True, 'open gripper'),
            ('pitched_arm', (*pick_target, pick_pitch), 'lower to pick'),
            ('check_grasp_xy', pick_target, 'check grasp alignment'),
            ('gripper', False, 'grasp object'),
            ('pitched_arm', (*pick_hover, pick_pitch), 'lift object'),
            ('pitched_arm', (*place_hover, place_pitch), 'above place'),
            ('pitched_arm', (*place_target, place_pitch), 'lower to place'),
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
        self.sequence_steps = steps
        self.step_index = 0
        self.hover_correction_error = None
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
            if kind == 'pitched_arm':
                self.send_ee_pose(*value[:3], pitch_degrees=value[3])
            elif kind in ('align_pick', 'check_pick_xy', 'check_grasp_xy'):
                self.check_pick_alignment(
                    value, allow_correction=kind == 'align_pick', at_grasp=kind == 'check_grasp_xy'
                )
            elif kind == 'observe':
                self.send_ee_pose(
                    *value[:3], roll_degrees=value[3], pitch_degrees=value[4],
                    yaw_degrees=value[5],
                )
            else:
                self.send_gr_pose(value)
        except Exception as exc:
            self.fail_sequence(f'Could not send {label}: {exc}')

    def fail_sequence(self, reason):
        self.get_logger().error(reason)
        self.clear_stack()
        self.busy = False
        self.publish_status('FAILED')

#Creating the end-effector pose
    def send_ee_pose(self, x, y, z, *,
                     pitch_degrees=0.0, roll_degrees=0.0, yaw_degrees=None):
    
        p = PoseStamped()
        p.header.frame_id = self.ref_frame
        p.header.stamp = self.get_clock().now().to_msg()
        p.pose.position.x = float(x)
        p.pose.position.y = float(y)
        p.pose.position.z = float(z)
        yaw = math.atan2(y, x) if yaw_degrees is None else math.radians(yaw_degrees)
        roll = math.radians(roll_degrees)
        pitch = math.radians(pitch_degrees)

        cos_roll = math.cos(roll / 2)
        sine_roll =  math.sin(roll / 2)
        cos_pitch = math.cos(pitch / 2)
        sine_pitch = math.sin(pitch / 2)
        cos_yaw = math.cos(yaw / 2)
        sine_yaw = math.sin(yaw / 2)
        p.pose.orientation = Quaternion(
            x=sine_roll * cos_pitch * cos_yaw - cos_roll * sine_pitch * sine_yaw,
            y=cos_roll * sine_pitch * cos_yaw + sine_roll * cos_pitch * sine_yaw,
            z=cos_roll * cos_pitch * sine_yaw - sine_roll * sine_pitch * cos_yaw,
            w=cos_roll * cos_pitch * cos_yaw + sine_roll * sine_pitch * sine_yaw,
        )
        self.get_logger().info(
            f'Pose target: ({x:.3f}, {y:.3f}, {z:.3f}), '
            f'pitch={math.degrees(pitch):.1f} deg, '
            f'yaw={math.degrees(yaw):.1f} deg, frame={self.ref_frame}'
        )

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
        sp.type = SolidPrimitive.SPHERE
        sp.dimensions = [0.005]
        pc.constraint_region.primitives = [sp]
        pc.constraint_region.primitive_poses = [p.pose]
        pc.weight = 1.0

        oc = OrientationConstraint()
        oc.header.frame_id = self.ref_frame
        oc.link_name = self.ee_link
        oc.orientation = p.pose.orientation
        oc.absolute_x_axis_tolerance = 0.05
        oc.absolute_y_axis_tolerance = 0.05
        oc.absolute_z_axis_tolerance = 0.05
        oc.weight = 0.5

        gc = Constraints()
        gc.position_constraints = [pc]
        gc.orientation_constraints = [oc]
        req.goal_constraints = [gc]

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
        GRIPPER_CLOSED = 0.031

        

        if position is not None:
            jc.position = float(position)
        else:
            jc.position = open_position if open else GRIPPER_CLOSED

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
            self.step_index += 1
            self.settle_timer = self.create_timer(
                0.75 , self.resume_after_settle
            )
            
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
