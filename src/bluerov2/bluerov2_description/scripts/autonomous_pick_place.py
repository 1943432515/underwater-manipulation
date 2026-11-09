#!/usr/bin/env python3
"""Run one perception-guided Alpha 5 pick-and-place cycle in simulation."""

import copy
import json
import math
from pathlib import Path
import time

import rclpy
import tf2_geometry_msgs  # noqa: F401; registers PoseStamped transforms
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (
    AllowedCollisionEntry,
    AttachedCollisionObject,
    CollisionObject,
    PlanningScene,
    BoundingVolume,
    Constraints,
    JointConstraint,
    OrientationConstraint,
    PositionConstraint,
)
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene, GetPositionIK, GetPositionFK, GetStateValidity
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from rosidl_runtime_py.convert import message_to_ordereddict
from contact_confirmation import BilateralContactConfirmation
from ros_gz_interfaces.msg import Contacts
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener


class NoCollisionFreeIK(RuntimeError):
    """MoveIt returned no solution before sending any motion action."""


class InvalidWristGoal(RuntimeError):
    """The fixed-roll IK goal failed state validity before motion execution."""


class AutonomousPickPlace(Node):
    def __init__(self):
        super().__init__("autonomous_pick_place")
        self.set_parameters([Parameter("use_sim_time", value=True)])
        self.declare_parameter("transport_mode", "logical_attach")
        self.transport_mode = self.get_parameter("transport_mode").value
        if self.transport_mode not in ("logical_attach", "physical_contact"):
            raise ValueError("transport_mode must be logical_attach or physical_contact")
        physical = self.transport_mode == "physical_contact"
        self.modeled_grasp_offset = [0.0, 0.0, 0.185 if physical else 0.21]
        self.declare_parameter("planning_frame", "bluerov2/base_link")
        self.declare_parameter("ik_group", "alpha5_contact" if physical else "alpha5_grasp")
        self.declare_parameter("grasp_center_link", "bluerov2/alpha5_contact_center" if physical else "bluerov2/alpha5_grasp_center")
        self.declare_parameter("target_pose_topic", "/bluerov2/detected_object_pose")
        self.declare_parameter("target_id", "carry_sphere_test")
        self.declare_parameter("parent_link", "bluerov2/alpha5_m1_link")
        self.declare_parameter("tcp_link", "bluerov2/alpha5_tcp")
        self.declare_parameter("grasp_offset", self.modeled_grasp_offset)
        self.declare_parameter("grasp_alignment_tolerance", 0.006 if physical else 0.04)
        self.declare_parameter("max_detection_age", 1.0)
        self.declare_parameter("visual_lock_max_age", 45.0)
        self.declare_parameter("physical_pregrasp_lateral_offset", 0.0)
        self.declare_parameter("grasp_correction_gain", 0.5)
        # This Alpha 5 wrist orientation was used in the successful grasp-frame trial.
        self.declare_parameter("grasp_orientation_xyzw", [-0.378, 0.654, -0.328, 0.567])
        self.declare_parameter("pregrasp_distance", 0.08)
        self.declare_parameter("place_position", [0.55, 0.20, -0.12])
        # The current finger proxies cross at zero; .35 rad clears the 30 mm target.
        self.declare_parameter("jaw_open_angle", 0.35)
        self.declare_parameter("jaw_close_angle", 0.08)
        self.declare_parameter("physical_release_ramp_seconds", 0.0)
        self.declare_parameter("require_bilateral_contact", physical)
        self.declare_parameter("position_tolerance", 0.006)
        self.declare_parameter("planning_time", 10.0)
        self.declare_parameter("planning_retries", 2)
        self.declare_parameter("ik_joint_tolerance", 0.01)
        self.declare_parameter("ik_wrist_roll_seed", -1.0)
        self.declare_parameter("action_timeout", 300.0)
        self.declare_parameter("velocity_scaling", 0.10)
        self.declare_parameter("acceleration_scaling", 0.10)
        self.declare_parameter("trajectory_record_path", "")

        self.planning_frame = self.get_parameter("planning_frame").value
        self.target_id = self.get_parameter("target_id").value
        self.parent_link = self.get_parameter("parent_link").value
        self.grasp_center_link = self.get_parameter("grasp_center_link").value
        self.tcp_link = self.get_parameter("tcp_link").value
        self.grasp_offset = list(self.get_parameter("grasp_offset").value)
        if physical and (self.grasp_center_link != "bluerov2/alpha5_contact_center"
                         or self.get_parameter("ik_group").value != "alpha5_contact"
                         or self.grasp_offset != self.modeled_grasp_offset):
            raise ValueError("physical_contact requires the modeled contact center, offset and IK group")
        self.grasp_alignment_tolerance = float(
            self.get_parameter("grasp_alignment_tolerance").value
        )
        self.grasp_correction_gain = float(
            self.get_parameter("grasp_correction_gain").value
        )
        self.grasp_orientation = list(
            self.get_parameter("grasp_orientation_xyzw").value
        )
        self.pregrasp_distance = float(self.get_parameter("pregrasp_distance").value)
        self.place_position = list(self.get_parameter("place_position").value)
        self.jaw_open_angle = float(self.get_parameter("jaw_open_angle").value)
        self.jaw_close_angle = float(self.get_parameter("jaw_close_angle").value)
        self.physical_release_ramp_seconds = float(self.get_parameter("physical_release_ramp_seconds").value)
        if not 0.0 <= self.physical_release_ramp_seconds <= 5.0:
            raise ValueError("physical_release_ramp_seconds must be in [0, 5]")
        if physical and self.physical_release_ramp_seconds > 0 and self.jaw_open_angle <= self.jaw_close_angle:
            raise ValueError("Physical release ramp requires an open angle above the close angle")
        self.position_tolerance = float(self.get_parameter("position_tolerance").value)
        self.planning_time = float(self.get_parameter("planning_time").value)
        self.planning_retries = int(self.get_parameter("planning_retries").value)
        self.ik_joint_tolerance = float(self.get_parameter("ik_joint_tolerance").value)
        self.action_timeout = float(self.get_parameter("action_timeout").value)
        self.velocity_scaling = float(self.get_parameter("velocity_scaling").value)
        self.acceleration_scaling = float(self.get_parameter("acceleration_scaling").value)
        record_location = str(self.get_parameter("trajectory_record_path").value).strip()
        self.trajectory_record_path = Path(record_location).expanduser() if record_location else None
        if self.trajectory_record_path is not None:
            self.trajectory_record_path.parent.mkdir(parents=True, exist_ok=True)
            self.trajectory_record_path.open("x").close()
        if len(self.grasp_offset) != 3 or len(self.grasp_orientation) != 4:
            raise ValueError("grasp_offset must have 3 values and grasp_orientation_xyzw 4")
        if len(self.place_position) != 3:
            raise ValueError("place_position must have 3 values")
        numeric = (
            self.grasp_offset
            + self.grasp_orientation
            + self.place_position
            + [self.pregrasp_distance, self.position_tolerance, self.planning_time,
               self.action_timeout, self.jaw_open_angle, self.jaw_close_angle,
               self.velocity_scaling, self.acceleration_scaling]
        )
        if not all(math.isfinite(float(value)) for value in numeric):
            raise ValueError("mission parameters must be finite")
        if self.planning_retries < 0:
            raise ValueError("planning_retries must be nonnegative")
        if not 0.0 < self.grasp_correction_gain <= 1.0:
            raise ValueError("grasp_correction_gain must be in (0, 1]")
        if not math.isfinite(self.ik_joint_tolerance) or self.ik_joint_tolerance <= 0.0:
            raise ValueError("ik_joint_tolerance must be positive and finite")
        if self.pregrasp_distance <= 0 or self.position_tolerance <= 0:
            raise ValueError("pregrasp_distance and position_tolerance must be positive")
        if not 0.0 < self.velocity_scaling <= 1.0 or not 0.0 < self.acceleration_scaling <= 1.0:
            raise ValueError("velocity_scaling and acceleration_scaling must be in (0, 1]")
        if not 0.0 <= self.jaw_open_angle <= 0.5 or not 0.0 <= self.jaw_close_angle <= 0.5:
            raise ValueError("jaw angles must be in [0, 0.5] radians")

        self.max_detection_age = float(self.get_parameter("max_detection_age").value)
        if not math.isfinite(self.max_detection_age) or self.max_detection_age <= 0.0:
            raise ValueError("max_detection_age must be positive and finite")
        self.ik_wrist_roll_seed = float(self.get_parameter("ik_wrist_roll_seed").value)
        if not math.isfinite(self.ik_wrist_roll_seed) or self.ik_wrist_roll_seed < -1.0:
            raise ValueError("ik_wrist_roll_seed must be -1 (disabled) or nonnegative")
        if -1.0 < self.ik_wrist_roll_seed < 0.0:
            raise ValueError("ik_wrist_roll_seed must be -1 (disabled) or nonnegative")
        self.visual_lock_max_age = float(self.get_parameter("visual_lock_max_age").value)
        if not math.isfinite(self.visual_lock_max_age) or self.visual_lock_max_age <= 0:
            raise ValueError("visual_lock_max_age must be positive and finite")
        self.physical_pregrasp_lateral_offset = float(self.get_parameter("physical_pregrasp_lateral_offset").value)
        if not math.isfinite(self.physical_pregrasp_lateral_offset):
            raise ValueError("physical_pregrasp_lateral_offset must be finite")
        self.visual_lock = None
        self.visual_lock_confirmed_ns = None
        self.latest_detection = None
        self.detection_generation = 0
        self.latest_joint_state = None
        self.grasp_state = None
        self.require_bilateral_contact = bool(self.get_parameter("require_bilateral_contact").value)
        if physical and not self.require_bilateral_contact:
            raise ValueError("physical_contact mode requires bilateral contact confirmation")
        self.monitor_physical_contact = False
        self.contact_fault = None
        self.active_motion_handle = None
        self.payload_offset = None
        self.latest_target_contacts = None
        self.scene_payload_owned = False
        self.approach_guard_active = False
        self.approach_guard_since_ns = 0
        self.scene_owner_state = None
        self.owner_command_pub = self.create_publisher(String, "/bluerov2/scene_object_command", 10)
        self.create_subscription(String, "/bluerov2/scene_object_state", self.on_scene_owner_state, 10)
        self.phase_pub = self.create_publisher(
            String, "/bluerov2/manipulation_phase",
            QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(0.05, self.check_physical_contact)
        self.contact_confirmation = BilateralContactConfirmation(
            self.target_id,
            ["bluerov2/alpha5_rs1_130_link", "bluerov2/alpha5_rs1_139_link"],
        )
        if self.require_bilateral_contact:
            self.create_subscription(Contacts, "/bluerov2/target_contacts",
                                     self.on_target_contacts, qos_profile_sensor_data)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(
            PoseStamped,
            self.get_parameter("target_pose_topic").value,
            self.on_detection,
            10,
        )
        self.create_subscription(
            JointState, "/bluerov2/joint_states", self.on_joint_state, 10
        )
        self.create_subscription(String, "/bluerov2/grasp_state", self.on_grasp_state, 10)
        self.grasp_command_pub = self.create_publisher(
            String, "/bluerov2/grasp_command", 10
        )
        self.move_group = ActionClient(self, MoveGroup, "/move_action")
        self.execute_trajectory = ActionClient(self, ExecuteTrajectory, "/execute_trajectory")
        self.ik_client = self.create_client(GetPositionIK, "/compute_ik")
        self.scene_client = self.create_client(GetPlanningScene, "/get_planning_scene")
        self.apply_scene_client = self.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self.fk_client = self.create_client(GetPositionFK, "/compute_fk")
        self.validity_client = self.create_client(GetStateValidity, "/check_state_validity")
        self.hold_parameters = AsyncParameterClient(
            self, "/bluerov2/pose_and_arm_hold"
        )

    def phase(self, value):
        self.phase_pub.publish(String(data=value))
        self.get_logger().info("Physical phase: " + value)

    def fail_physical_contact(self, reason):
        if self.contact_fault is None:
            self.contact_fault = reason
            self.get_logger().error(reason)
            if self.active_motion_handle is not None:
                self.active_motion_handle.cancel_goal_async()

    def check_physical_contact(self):
        if self.monitor_physical_contact and not self.contact_confirmation.confirmed(
            self.get_clock().now().nanoseconds, time.monotonic()
        ):
            self.fail_physical_contact("Bilateral target contact lost during physical transport")

    def require_physical_contact(self):
        self.check_physical_contact()
        if self.contact_fault:
            raise RuntimeError(self.contact_fault)

    def on_scene_owner_state(self, msg):
        self.scene_owner_state = msg.data

    def handoff_payload_scene(self, owned):
        token = str(time.time_ns())
        command = ("claim_payload:" if owned else "release_payload:") + token
        expected = ("payload_owned:" if owned else "perception_owned:") + token
        deadline = time.monotonic() + 8.0
        while self.owner_command_pub.get_subscription_count() == 0:
            if time.monotonic() >= deadline:
                raise TimeoutError("Target scene owner command unavailable")
            rclpy.spin_once(self, timeout_sec=0.05)
        self.owner_command_pub.publish(String(data=command))
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.scene_owner_state == expected:
                self.scene_payload_owned = owned
                return
            if owned:
                self.require_physical_contact()
        raise TimeoutError("Target scene ownership handoff not acknowledged")

    def payload_touch_links(self):
        return [self.parent_link, "bluerov2/alpha5_rs1_124_link",
                "bluerov2/alpha5_rs1_130_link", "bluerov2/alpha5_rs1_139_link", self.tcp_link]

    def touch_collision_matrix(self, allowed):
        acm = copy.deepcopy(self.planning_scene().allowed_collision_matrix)
        names = list(acm.entry_names)
        rows = [list(v.enabled) for v in acm.entry_values]
        if len(rows) != len(names) or any(len(row) != len(names) for row in rows):
            raise RuntimeError("Collision permission matrix is not square")
        for name in [self.target_id, *self.payload_touch_links()]:
            if name not in names:
                for row in rows:
                    row.append(False)
                names.append(name)
                rows.append([False] * len(names))
        index = names.index(self.target_id)
        for link in self.payload_touch_links():
            other = names.index(link)
            rows[index][other] = allowed
            rows[other][index] = allowed
        acm.entry_names = names
        acm.entry_values = [AllowedCollisionEntry(enabled=row) for row in rows]
        return acm

    def configure_approach_collisions(self, allowed=False):
        scene = PlanningScene(is_diff=True)
        scene.allowed_collision_matrix = self.touch_collision_matrix(allowed)
        if not self.apply_scene_client.wait_for_service(timeout_sec=8.):
            raise RuntimeError("ApplyPlanningScene unavailable for approach permissions")
        response = self.spin_future(self.apply_scene_client.call_async(ApplyPlanningScene.Request(scene=scene)),
                                    10., "approach collision permissions")
        if response is None or not response.success:
            raise RuntimeError("Approach collision permissions rejected")

    def recover_unloaded_scene(self):
        if self.transport_mode != "physical_contact" or not self.scene_payload_owned:
            return
        scene = self.planning_scene()
        if any(v.object.id == self.target_id for v in scene.robot_state.attached_collision_objects):
            return  # Keep loaded payload ownership for explicit recovery.
        self.approach_guard_active = False
        self.configure_approach_collisions(True)
        self.handoff_payload_scene(False)

    def validate_alignment_correction(self, error):
        if self.transport_mode == "physical_contact" and error > 0.02:
            raise RuntimeError("Target moved beyond 20 mm physical alignment limit; refusing corrective chase")

    def move_physical_pregrasp(self, position, orientation, approach_direction):
        # Keep the lateral camera offset and move away along the same approach axis.
        for extra_standoff in (0.0, 0.015, 0.030):
            candidate = [p - extra_standoff * direction for p, direction in zip(position, approach_direction)]
            try:
                self.move_to("pregrasp", self.grasp_center_link, candidate, orientation)
                return
            except (NoCollisionFreeIK, InvalidWristGoal) as exc:
                if extra_standoff == 0.030:
                    raise
                self.get_logger().warning(f"Pregrasp candidate rejected at {extra_standoff:.3f} m extra standoff: {exc}")

    def move_grasp_alignment(self, correction, target, orientation, parent_position, error):
        self.validate_alignment_correction(error)
        offset = self.rotate_vector_xyzw(orientation, self.grasp_offset)
        center = [p + d for p, d in zip(parent_position, offset)]
        gain = self.grasp_correction_gain
        # Only a rejected goal state can trigger a smaller step. Execution errors
        # still stop the task because the current pose may have changed.
        for attempt in range(2):
            goal = [p + gain * (t - p) for p, t in zip(center, target)]
            self.get_logger().warning(
                f"Grasp alignment error is {error:.3f} m; applying {gain:.2f} position step ({correction + 1}/3)"
            )
            try:
                self.move_to(f"grasp_alignment_{correction + 1}", self.grasp_center_link, goal, orientation)
                return
            except InvalidWristGoal as exc:
                if self.transport_mode != "physical_contact" or attempt == 1:
                    raise
                self.get_logger().warning(f"Alignment goal rejected before execution; retrying at half step: {exc}")
                gain *= 0.5

    def apply_payload_scene(self, attached):
        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.is_diff = True
        entry = AttachedCollisionObject()
        entry.link_name = self.parent_link
        entry.object.id = self.target_id
        if attached:
            self.require_physical_contact()
            entry.touch_links = self.payload_touch_links()
            # Open gripper clearance is enforced during approach; carrying
            # contacts are enabled atomically with the scene payload transfer.
            scene.allowed_collision_matrix = self.touch_collision_matrix(True)
            entry.object.header.frame_id = self.parent_link
            primitive = SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.015])
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = self.payload_offset
            pose.orientation.w = 1.0
            entry.object.primitives = [primitive]
            entry.object.primitive_poses = [pose]
            entry.object.operation = CollisionObject.ADD
        else:
            entry.object.operation = CollisionObject.REMOVE
            # No Gazebo pose/reset service is invoked: release is physical opening.
            obj = CollisionObject()
            obj.id = self.target_id
            obj.header.frame_id = "world"
            tf = self.tf_buffer.lookup_transform("world", self.parent_link, rclpy.time.Time()).transform
            rotated = self.rotate_vector_xyzw((tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w), self.payload_offset)
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = [rotated[i] + getattr(tf.translation, "xyz"[i]) for i in range(3)]
            pose.orientation.w = 1.0
            obj.primitives = [SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.015])]
            obj.primitive_poses = [pose]
            obj.operation = CollisionObject.ADD
            scene.world.collision_objects = [obj]
        scene.robot_state.attached_collision_objects = [entry]
        if not self.apply_scene_client.wait_for_service(timeout_sec=8.0):
            raise RuntimeError("ApplyPlanningScene unavailable")
        request = ApplyPlanningScene.Request(scene=scene)
        response = self.spin_future(self.apply_scene_client.call_async(request), 10., "physical payload scene")
        if response is None or not response.success:
            raise RuntimeError("Physical payload scene update rejected")
        self.wait_for_scene_attachment(attached)

    def on_target_contacts(self, msg):
        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        previous_stamp = self.contact_confirmation.last_ns
        self.contact_confirmation.update(
            stamp_ns, self.get_clock().now().nanoseconds, time.monotonic(),
            [(v.collision1.name, v.collision2.name) for v in msg.contacts],
        )
        if stamp_ns != previous_stamp and stamp_ns == self.contact_confirmation.last_ns:
            self.latest_target_contacts = msg
        if (self.approach_guard_active and stamp_ns > self.approach_guard_since_ns
                and 0 <= self.get_clock().now().nanoseconds - stamp_ns <= 200_000_000):
            for contact in msg.contacts:
                models = {contact.collision1.name.split("::")[0], contact.collision2.name.split("::")[0]}
                if models == {self.target_id, "bluerov2"}:
                    self.fail_physical_contact("Unexpected target contact during open-gripper approach")
                    break

    def measure_contact_payload_offset(self, timeout=2.0):
        deadline = time.monotonic() + timeout
        sample = None
        while rclpy.ok() and time.monotonic() < deadline:
            self.require_physical_contact()
            msg = self.latest_target_contacts
            if sample is None and msg is not None and msg.header.frame_id in ("", "world", "ocean"):
                stamp = rclpy.time.Time.from_msg(msg.header.stamp)
                if 0 <= self.get_clock().now().nanoseconds - stamp.nanoseconds <= 200_000_000:
                    estimate = self.contact_confirmation.estimate_sphere_center(msg.contacts, 0.015)
                    if estimate is not None:
                        residual, center = estimate
                        sample = PoseStamped()
                        # The Gazebo contact bridge supplies world coordinates.
                        sample.header.frame_id = "world"
                        sample.header.stamp = msg.header.stamp
                        sample.pose.position.x, sample.pose.position.y, sample.pose.position.z = center
                        sample.pose.orientation.w = 1.0
            if sample is not None:
                try:
                    point = self.tf_buffer.transform(sample, self.parent_link, timeout=Duration(seconds=0.0)).pose.position
                except TransformException:
                    # Hold the contact sample while TF catches up to its source stamp.
                    rclpy.spin_once(self, timeout_sec=0.05)
                    continue
                offset = (point.x, point.y, point.z)
                distance = math.dist(offset, self.grasp_offset)
                if not math.isfinite(distance) or distance > 0.025:
                    raise RuntimeError("Contact-derived sphere center is outside the grasp region")
                self.get_logger().info(f"Contact sphere center in {self.parent_link}: {offset}, normal agreement={residual:.5f} m")
                return offset
            rclpy.spin_once(self, timeout_sec=0.05)
        raise RuntimeError("No valid bilateral sphere center with source-stamped TF")

    def close_and_verify_grasp(self, timeout=12.0):
        if not self.require_bilateral_contact:
            self.set_jaw_angle(self.jaw_close_angle)
            self.wait_for_gripper(self.jaw_close_angle)
            return
        self.contact_confirmation.reset(self.get_clock().now().nanoseconds)
        self.set_jaw_angle(self.jaw_close_angle)
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.contact_confirmation.confirmed(
                self.get_clock().now().nanoseconds, time.monotonic()
            ):
                self.get_logger().info("Sustained target contact confirmed on both fingers")
                return
        # Empty/missing/one-sided contacts must not permit logical attachment.
        self.set_jaw_angle(self.jaw_open_angle)
        raise TimeoutError("No sustained bilateral target contact; jaws opened, refusing attach")

    def on_detection(self, msg):
        self.latest_detection = copy.deepcopy(msg)
        self.detection_generation += 1

    def capture_world_detection(self, after_ns=None, timeout=5.0):
        deadline = time.monotonic() + timeout
        selected = None
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if selected is None and self.latest_detection is not None:
                candidate = self.latest_detection
                stamp = candidate.header.stamp.sec * 1_000_000_000 + candidate.header.stamp.nanosec
                if (candidate.header.frame_id and self.detection_is_fresh(candidate)
                        and (after_ns is None or stamp > after_ns)):
                    selected = copy.deepcopy(candidate)
            if selected is None:
                continue
            if not self.detection_is_fresh(selected):
                selected = None
                continue
            try:
                world = self.tf_buffer.transform(selected, "world", timeout=Duration(seconds=0.0))
                world.header.stamp = selected.header.stamp
                return world
            except TransformException:
                continue  # Spin TF callbacks while keeping this capture time.
        raise TimeoutError("No fresh world-frame visual lock at the required capture time")

    def confirm_stationary_visual_lock(self, initial, observation):
        a, b = initial.pose.position, observation.pose.position
        innovation = math.dist((a.x, a.y, a.z), (b.x, b.y, b.z))
        if not math.isfinite(innovation) or innovation > 0.01:
            raise RuntimeError("Target moved over 10 mm before visual lock; refusing final approach")
        # Keep the clear initial sphere geometry. At pregrasp a finger can
        # clip the silhouette, biasing the fresh projection by millimeters.
        # Track observation time separately from the position provenance.
        self.visual_lock = copy.deepcopy(initial)
        stamp = observation.header.stamp
        self.visual_lock_confirmed_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        self.get_logger().info(f"Stationary target confirmed at pregrasp: visual difference={innovation:.4f} m")

    def visual_lock_remaining_seconds(self):
        if self.visual_lock is None or self.visual_lock_confirmed_ns is None:
            raise RuntimeError("No pregrasp visual lock")
        age = self.get_clock().now().nanoseconds - self.visual_lock_confirmed_ns
        if not 0 <= age <= self.visual_lock_max_age * 1e9:
            raise RuntimeError("Pregrasp visual lock exceeded its prediction horizon")
        return self.visual_lock_max_age - age / 1e9

    def locked_target_in_frame(self, frame):
        self.visual_lock_remaining_seconds()
        # This is an explicitly stationary world-target prediction, not a fresh
        # observation. Exact target bilateral contacts still authorize carrying.
        prediction = copy.deepcopy(self.visual_lock)
        prediction.header.stamp = rclpy.time.Time().to_msg()
        return self.tf_buffer.transform(prediction, frame, timeout=Duration(seconds=0.0))

    def update_scene_target(self, detection):
        point = detection.pose.position
        if detection.header.frame_id != "world" or not all(math.isfinite(v) for v in (point.x, point.y, point.z)):
            raise RuntimeError("Invalid world-frame visual target for planning scene")
        scene = PlanningScene(is_diff=True)
        obj = CollisionObject(id=self.target_id, operation=CollisionObject.ADD)
        obj.header = detection.header
        obj.primitives = [SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.015])]
        obj.primitive_poses = [detection.pose]
        scene.world.collision_objects = [obj]
        response = self.spin_future(self.apply_scene_client.call_async(ApplyPlanningScene.Request(scene=scene)),
                                    10., "visual target scene")
        if response is None or not response.success:
            raise RuntimeError("Visual target scene update rejected")

    def prepare_physical_approach_scene(self, detection):
        # The perception bridge may still be applying its first detection.
        # Claim ownership and seed the same target used by the mission before moving.
        self.handoff_payload_scene(True)
        if not self.detection_is_fresh(detection):
            detection = self.capture_world_detection()
        self.update_scene_target(detection)
        self.configure_approach_collisions(False)
        self.get_logger().info("Initialized physical approach scene from current camera observation")
        return detection

    def predict_locked_alignment(self):
        self.require_physical_contact()
        target = self.locked_target_in_frame(self.planning_frame).pose.position
        tf = self.tf_buffer.lookup_transform(self.planning_frame, self.parent_link, rclpy.time.Time()).transform
        q, t = tf.rotation, tf.translation
        delta = self.rotate_vector_xyzw((-q.x, -q.y, -q.z, q.w),
                                        (target.x-t.x, target.y-t.y, target.z-t.z))
        error = math.dist(delta, self.grasp_offset)
        self.get_logger().info(f"Predicted alignment from pregrasp visual lock: error={error:.4f} m; contact confirmation still required")
        return ((target.x, target.y, target.z), (q.x,q.y,q.z,q.w), (t.x,t.y,t.z), error)

    def verify_grasp_alignment(self, after_generation, timeout=5.0):
        deadline = time.monotonic() + timeout
        # Callback generation alone does not imply a new image: the detector
        # republishes its last estimate. Require an image captured after motion.
        motion_finished_ns = self.get_clock().now().nanoseconds
        detection = None
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.detection_generation > after_generation:
                candidate = self.latest_detection
                stamp = candidate.header.stamp
                captured_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
                now_ns = self.get_clock().now().nanoseconds
                if motion_finished_ns < captured_ns <= now_ns:
                    detection = copy.deepcopy(candidate)
                    break
        if detection is None:
            raise TimeoutError(
                "No target image captured after the grasp motion arrived; refusing to attach"
            )
        if not detection.header.frame_id:
            raise RuntimeError("Fresh target detection has no frame_id")
        try:
            target = self.tf_buffer.transform(
                detection, self.planning_frame, timeout=Duration(seconds=0.5)
            )
            parent_tf = self.tf_buffer.lookup_transform(
                self.planning_frame,
                self.parent_link,
                rclpy.time.Time.from_msg(detection.header.stamp),
                timeout=Duration(seconds=0.5),
            ).transform
        except TransformException as exc:
            raise RuntimeError(
                f"Cannot verify target-to-gripper alignment at detection time: {exc}"
            ) from exc

        t = parent_tf.translation
        q = parent_tf.rotation
        p = target.pose.position
        delta_in_planning = (p.x - t.x, p.y - t.y, p.z - t.z)
        delta_in_parent = self.rotate_vector_xyzw(
            (-q.x, -q.y, -q.z, q.w), delta_in_planning
        )
        error = math.sqrt(
            sum((delta_in_parent[i] - self.grasp_offset[i]) ** 2 for i in range(3))
        )
        self.get_logger().info(
            f"Grasp alignment in {self.parent_link}: measured="
            f"({delta_in_parent[0]:.3f}, {delta_in_parent[1]:.3f}, {delta_in_parent[2]:.3f}) m; "
            f"expected=({self.grasp_offset[0]:.3f}, {self.grasp_offset[1]:.3f}, "
            f"{self.grasp_offset[2]:.3f}) m; error={error:.3f} m"
        )
        return (
            (p.x, p.y, p.z),
            (q.x, q.y, q.z, q.w),
            (t.x, t.y, t.z),
            error,
        )

    def on_joint_state(self, msg):
        self.latest_joint_state = copy.deepcopy(msg)

    def on_grasp_state(self, msg):
        self.grasp_state = msg.data.strip().lower()
        if self.transport_mode == "physical_contact" and self.grasp_state == "attached":
            self.fail_physical_contact("Unexpected Gazebo fixed attachment in physical mode")

    def spin_future(self, future, timeout, label):
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done():
            raise TimeoutError(f"Timed out waiting for {label}")
        return future.result()

    def detection_is_fresh(self, msg):
        stamp = msg.header.stamp
        captured_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        age_ns = self.get_clock().now().nanoseconds - captured_ns
        return captured_ns > 0 and 0 <= age_ns <= self.max_detection_age * 1e9

    def wait_for_inputs(self):
        deadline = time.monotonic() + 30.0
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.latest_joint_state is None or self.latest_detection is None:
                continue
            frame = self.latest_detection.header.frame_id
            if not frame or not self.detection_is_fresh(self.latest_detection):
                continue
            # TransformListener callbacks share this executor; keep spinning until
            # the camera-to-planning-frame transform is actually in the buffer.
            if self.tf_buffer.can_transform(
                self.planning_frame, frame,
                rclpy.time.Time.from_msg(self.latest_detection.header.stamp)
            ):
                self.get_logger().info(
                    f"Inputs ready: target frame {frame} transforms to {self.planning_frame}"
                )
                return
        raise TimeoutError(
            "No joint state, fresh target detection, or camera-to-planning-frame TF was received"
        )

    def get_target_in_planning_frame(self):
        msg = copy.deepcopy(self.latest_detection)
        if not msg.header.frame_id:
            raise RuntimeError("Target detection has no frame_id")
        if not self.detection_is_fresh(msg):
            raise RuntimeError("Target image is stale or has an invalid timestamp")
        # Preserve capture time so vehicle motion cannot mix an old image with
        # a current camera transform. TF interpolates between joint-state stamps.
        # The same executor receives TF and images. A blocking TF timeout here
        # prevents its listener from ingesting the transform we are waiting for.
        # Freeze this image, keep servicing callbacks, and never use latest TF.
        deadline = time.monotonic() + 1.0
        while True:
            if not self.detection_is_fresh(msg):
                raise RuntimeError("Target image became stale while waiting for capture-time TF")
            try:
                target = self.tf_buffer.transform(
                    msg, self.planning_frame, timeout=Duration(seconds=0.0)
                )
                return target.pose.position
            except TransformException as exc:
                if not rclpy.ok() or time.monotonic() >= deadline:
                    raise RuntimeError(f"Cannot transform target pose: {exc}") from exc
                rclpy.spin_once(self, timeout_sec=0.05)

    @staticmethod
    def rotate_vector_xyzw(quaternion, vector):
        qx, qy, qz, qw = quaternion
        norm = math.sqrt(qx*qx + qy*qy + qz*qz + qw*qw)
        if norm < 1e-9:
            raise ValueError("grasp_orientation_xyzw cannot be a zero quaternion")
        qx, qy, qz, qw = qx/norm, qy/norm, qz/norm, qw/norm
        vx, vy, vz = vector
        tx = 2.0 * (qy*vz - qz*vy)
        ty = 2.0 * (qz*vx - qx*vz)
        tz = 2.0 * (qx*vy - qy*vx)
        return (
            vx + qw*tx + qy*tz - qz*ty,
            vy + qw*ty + qz*tx - qx*tz,
            vz + qw*tz + qx*ty - qy*tx,
        )

    def planning_scene(self):
        if not self.scene_client.wait_for_service(timeout_sec=8.0):
            raise RuntimeError("MoveIt planning-scene service is unavailable")
        request = GetPlanningScene.Request()
        request.components.components = 255
        response = self.spin_future(
            self.scene_client.call_async(request), 10.0, "planning scene"
        )
        return response.scene

    def wait_for_scene_attachment(self, should_be_attached):
        deadline = time.monotonic() + 12.0
        while rclpy.ok() and time.monotonic() < deadline:
            scene = self.planning_scene()
            attached = any(
                entry.object.id == self.target_id
                for entry in scene.robot_state.attached_collision_objects
            )
            if attached == should_be_attached:
                return
            time.sleep(0.25)
        expected = "attached" if should_be_attached else "detached"
        raise TimeoutError(f"MoveIt did not report target as {expected}")

    def set_jaw_angle(self, angle):
        if not self.hold_parameters.wait_for_services(timeout_sec=8.0):
            raise RuntimeError("pose_and_arm_hold parameter service is unavailable")
        parameter = Parameter("jaw_angle", value=float(angle)).to_parameter_msg()
        response = self.spin_future(
            self.hold_parameters.set_parameters([parameter]),
            8.0,
            "gripper parameter update",
        )
        results = response.results
        if not results or not results[0].successful:
            reason = results[0].reason if results else "no response"
            raise RuntimeError(f"Could not set jaw_angle: {reason}")

    def wait_for_gripper(self, angle, timeout=12.0):
        left = "bluerov2/alpha5_rs1_130_joint"
        right = "bluerov2/alpha5_rs1_139_joint"
        deadline = time.monotonic() + timeout
        stable = 0
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.latest_joint_state is None:
                continue
            positions = dict(zip(self.latest_joint_state.name, self.latest_joint_state.position))
            if left not in positions or right not in positions:
                continue
            if abs(positions[left] - angle) <= 0.05 and abs(positions[right] - angle) <= 0.05:
                stable += 1
                if stable >= 5:
                    return
            else:
                stable = 0
        raise TimeoutError(f"Gripper joints did not reach {angle:.3f} rad")

    def send_grasp_command(self, command):
        if self.transport_mode == "physical_contact":
            raise RuntimeError("Gazebo attachment commands are forbidden in physical_contact mode")
        if command == "attach" and self.require_bilateral_contact:
            if not self.contact_confirmation.confirmed(
                self.get_clock().now().nanoseconds, time.monotonic()
            ):
                raise RuntimeError("Bilateral target contact expired; refusing attach")
        self.grasp_state = None
        msg = String()
        msg.data = command
        deadline = time.monotonic() + 5.0
        while rclpy.ok() and time.monotonic() < deadline:
            if self.grasp_command_pub.get_subscription_count() > 0:
                break
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.grasp_command_pub.get_subscription_count() == 0:
            raise RuntimeError("GraspManager is not subscribed to grasp_command")
        # Discovery can take seconds; check again at the actual publication.
        if command == "attach" and self.require_bilateral_contact:
            if not self.contact_confirmation.confirmed(
                self.get_clock().now().nanoseconds, time.monotonic()
            ):
                raise RuntimeError("Bilateral target contact expired before publication; refusing attach")
        self.grasp_command_pub.publish(msg)
        expected = "attached" if command == "attach" else "detached"
        deadline = time.monotonic() + 15.0
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.grasp_state == expected:
                self.wait_for_scene_attachment(command == "attach")
                return
        raise TimeoutError(f"Gazebo did not report grasp state {expected}")

    def make_constraints(self, link_name, position, orientation=None, point_offset=None):
        constraints = Constraints()
        position_constraint = PositionConstraint()
        position_constraint.header.frame_id = self.planning_frame
        position_constraint.link_name = link_name
        position_constraint.weight = 1.0
        if point_offset is not None:
            (position_constraint.target_point_offset.x,
             position_constraint.target_point_offset.y,
             position_constraint.target_point_offset.z) = point_offset
        shape = SolidPrimitive()
        shape.type = SolidPrimitive.SPHERE
        shape.dimensions = [self.position_tolerance]
        center = Pose()
        center.position.x, center.position.y, center.position.z = position
        center.orientation.w = 1.0
        position_constraint.constraint_region = BoundingVolume(
            primitives=[shape], primitive_poses=[center]
        )
        constraints.position_constraints = [position_constraint]
        if orientation is not None:
            orientation_constraint = OrientationConstraint()
            orientation_constraint.header.frame_id = self.planning_frame
            orientation_constraint.link_name = link_name
            (orientation_constraint.orientation.x,
             orientation_constraint.orientation.y,
             orientation_constraint.orientation.z,
             orientation_constraint.orientation.w) = orientation
            orientation_constraint.absolute_x_axis_tolerance = 0.30
            orientation_constraint.absolute_y_axis_tolerance = 0.30
            orientation_constraint.absolute_z_axis_tolerance = 0.30
            orientation_constraint.weight = 1.0
            constraints.orientation_constraints = [orientation_constraint]
        return constraints

    def apply_wrist_roll_seed(self, ik_request):
        if self.ik_wrist_roll_seed < 0.0:
            return
        name = "bluerov2/alpha5_axis_b"
        state = ik_request.robot_state.joint_state
        if name not in state.name:
            raise RuntimeError("Joint state omitted wrist roll joint")
        state.position[state.name.index(name)] = self.ik_wrist_roll_seed
    def enforce_wrist_roll(self, state, link_name, position):
        # KDL random restarts can change the redundant roll despite its seed.
        # Set that joint explicitly, then independently verify FK and collision.
        name = "bluerov2/alpha5_axis_b"
        joints = state.joint_state
        if name not in joints.name:
            raise RuntimeError("IK solution omitted wrist roll joint")
        if self.ik_wrist_roll_seed >= 0.0:
            joints.position[joints.name.index(name)] = self.ik_wrist_roll_seed
        for client in (self.fk_client, self.validity_client):
            if not client.wait_for_service(timeout_sec=8.0):
                raise RuntimeError("Wrist roll validation service unavailable")
        fk = GetPositionFK.Request()
        fk.header.frame_id = self.planning_frame
        fk.fk_link_names = [link_name]
        fk.robot_state = copy.deepcopy(state)
        result = self.spin_future(self.fk_client.call_async(fk), 8.0, "wrist roll FK")
        if result.error_code.val != 1 or len(result.pose_stamped) != 1:
            raise RuntimeError("Could not verify wrist roll FK")
        p = result.pose_stamped[0].pose.position
        error = math.dist((p.x, p.y, p.z), position)
        if not math.isfinite(error) or error > self.position_tolerance:
            raise RuntimeError(f"IK/FK requested-link error after setting wrist roll is {error:.4f} m")
        validity = GetStateValidity.Request()
        validity.robot_state = copy.deepcopy(state)
        validity.group_name = "alpha5"
        constraint = JointConstraint()
        constraint.joint_name = name
        constraint.position = self.ik_wrist_roll_seed
        constraint.tolerance_above = self.ik_joint_tolerance
        constraint.tolerance_below = self.ik_joint_tolerance
        constraint.weight = 1.0
        if self.ik_wrist_roll_seed >= 0.0:
            validity.constraints.joint_constraints = [constraint]
        result = self.spin_future(
            self.validity_client.call_async(validity), 8.0, "wrist roll state validity"
        )
        if not result.valid:
            pairs = sorted({f"{contact.contact_body_1} / {contact.contact_body_2}"
                            for contact in result.contacts})
            details = ", ".join(pairs) if pairs else "no contact pair returned"
            raise InvalidWristGoal(f"Requested wrist roll is not a valid collision-free state: {details}")

    def point_goal_joint_constraints(self, link_name, position, point_offset):
        """Solve at the configured tip, then verify the actual attached center."""
        if len(point_offset) != 3 or not all(math.isfinite(v) for v in point_offset):
            raise ValueError("point_offset must contain three finite coordinates")
        # Reserve error budget for trajectory tracking before the release gate.
        solve_tolerance = self.position_tolerance * 0.25
        joint_tolerance = min(self.ik_joint_tolerance, 0.002)
        goal = list(position)
        seed = copy.deepcopy(self.latest_joint_state)
        for attempt in range(4):
            if not self.ik_client.wait_for_service(timeout_sec=8.0):
                raise RuntimeError("Placement IK service unavailable")
            request = GetPositionIK.Request()
            ik = request.ik_request
            ik.group_name = self.get_parameter("ik_group").value
            ik.ik_link_name = self.grasp_center_link
            ik.robot_state.joint_state = copy.deepcopy(seed)
            ik.robot_state.is_diff = True
            self.apply_wrist_roll_seed(ik)
            ik.avoid_collisions = True
            ik.timeout.nanosec = 800_000_000
            ik.pose_stamped.header.frame_id = self.planning_frame
            ik.pose_stamped.pose.orientation.w = 1.0
            p = ik.pose_stamped.pose.position
            p.x, p.y, p.z = goal
            result = self.spin_future(self.ik_client.call_async(request), 8.0, "placement IK")
            if result.error_code.val != 1:
                raise RuntimeError(f"Placement IK failed: {result.error_code.val}")
            self.enforce_wrist_roll(result.solution, self.grasp_center_link, goal)
            fk = GetPositionFK.Request()
            fk.header.frame_id = self.planning_frame
            fk.fk_link_names = [link_name]
            fk.robot_state = copy.deepcopy(result.solution)
            actual = self.spin_future(self.fk_client.call_async(fk), 8.0, "attached center FK")
            if actual.error_code.val != 1 or len(actual.pose_stamped) != 1:
                raise RuntimeError("Attached-center FK failed")
            pose = actual.pose_stamped[0].pose
            q = pose.orientation
            rotated = self.rotate_vector_xyzw((q.x, q.y, q.z, q.w), point_offset)
            p = pose.position
            center = (p.x + rotated[0], p.y + rotated[1], p.z + rotated[2])
            error = [position[i] - center[i] for i in range(3)]
            if math.sqrt(sum(v*v for v in error)) <= solve_tolerance:
                solution = dict(zip(result.solution.joint_state.name, result.solution.joint_state.position))
                constraints = Constraints()
                for suffix in ("b", "c", "d", "e"):
                    name = "bluerov2/alpha5_axis_" + suffix
                    if name not in solution:
                        raise RuntimeError(f"Placement IK omitted {name}")
                    joint = JointConstraint()
                    joint.joint_name = name
                    joint.position = solution[name]
                    joint.tolerance_above = joint_tolerance
                    joint.tolerance_below = joint_tolerance
                    joint.weight = 1.0
                    constraints.joint_constraints.append(joint)
                self.get_logger().info(f"Placement IK center error={math.dist(center, position):.4f} m")
                return constraints
            goal = [goal[i] + error[i] for i in range(3)]
            seed = copy.deepcopy(result.solution.joint_state)
        raise RuntimeError("Could not align attached center with placement goal")

    def placement_center(self, link_name, point_offset):
        tf = self.tf_buffer.lookup_transform(
            self.planning_frame, link_name, rclpy.time.Time()
        ).transform
        q, p = tf.rotation, tf.translation
        rotated = self.rotate_vector_xyzw((q.x, q.y, q.z, q.w), point_offset)
        return (p.x + rotated[0], p.y + rotated[1], p.z + rotated[2])

    def verify_placement_center(self, link_name, point_offset, timeout=3.0, *, raise_on_error=True):
        deadline = time.monotonic() + timeout
        last_error = None
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            try:
                center = self.placement_center(link_name, point_offset)
            except TransformException:
                continue
            last_error = math.dist(center, self.place_position)
            if math.isfinite(last_error) and last_error <= self.position_tolerance:
                self.get_logger().info(f"Executed placement center error={last_error:.4f} m")
                return last_error
        if not raise_on_error:
            return last_error
        raise RuntimeError(f"Placement center outside release tolerance: error={last_error}; retaining attachment")

    def verify_physical_placement(self, link_name):
        previous_error = math.inf
        max_corrections = 3
        for attempt in range(max_corrections + 1):
            offset = self.measure_contact_payload_offset()
            self.get_logger().info(f"Payload offset change since previous motion={math.dist(self.payload_offset, offset):.4f} m")
            self.payload_offset = offset
            error = self.verify_placement_center(link_name, offset, timeout=0.5, raise_on_error=False)
            if error is not None and math.isfinite(error) and error <= self.position_tolerance:
                return
            if error is None or not math.isfinite(error) or error > 0.020:
                raise RuntimeError(f"Cannot make a bounded physical placement correction: error={error}")
            if attempt == max_corrections:
                raise RuntimeError(f"Placement error {error:.4f} m after {max_corrections} corrections; retaining grip")

            self.require_physical_contact()
            self.apply_payload_scene(True)
            scene_link, scene_offset = self.attached_center_offset()
            if scene_link != link_name or math.dist(offset, scene_offset) > 0.0001:
                raise RuntimeError("Corrected payload pose did not reach the planning scene")
            center = self.placement_center(link_name, offset)
            error = math.dist(center, self.place_position)
            if not math.isfinite(error) or error > 0.020:
                raise RuntimeError(f"Placement correction became invalid: error={error}")
            gain = 0.5 if error <= 0.006 or error >= previous_error else 1.0
            goal = [p + gain * (g - p) for p, g in zip(center, self.place_position)]
            self.get_logger().info(f"Correcting physical placement {attempt + 1}/{max_corrections}: error={error:.4f} m, gain={gain:.1f}")
            self.move_to("place_contact_correction", link_name, goal, point_offset=offset)
            previous_error = error

    def open_physical_release_jaws(self):
        duration = self.physical_release_ramp_seconds
        if duration == 0:
            self.set_jaw_angle(self.jaw_open_angle)
            return
        steps = math.ceil(duration / 0.05)
        step_ns = round(duration * 1e9 / steps)
        deadline = time.monotonic() + 30.0
        for index in range(1, steps + 1):
            # Time from the preceding setpoint, so a slow service call never
            # causes a burst of skipped intermediate angles.
            next_stamp = self.get_clock().now().nanoseconds + step_ns
            while self.get_clock().now().nanoseconds < next_stamp:
                if not rclpy.ok() or time.monotonic() >= deadline:
                    raise TimeoutError("Physical release ramp did not advance")
                rclpy.spin_once(self, timeout_sec=0.02)
            fraction = index / steps
            self.set_jaw_angle(self.jaw_close_angle + fraction * (self.jaw_open_angle - self.jaw_close_angle))

    def release_physical_payload(self):
        self.require_physical_contact()
        self.phase("transport_complete")
        self.phase("release_started")
        self.monitor_physical_contact = False
        self.open_physical_release_jaws()
        self.wait_for_gripper(self.jaw_open_angle)
        self.apply_payload_scene(False)
        self.handoff_payload_scene(False)
        self.phase("released")

    def constrain_physical_wrist_path(self, request, label):
        if self.transport_mode != "physical_contact" or self.ik_wrist_roll_seed < 0 or label == "pregrasp":
            return
        # Pregrasp establishes the roll. Later motion must hold it along the
        # path as well as at the IK goal, to avoid reorienting the contact plane.
        constraint = JointConstraint()
        constraint.joint_name = "bluerov2/alpha5_axis_b"
        constraint.position = self.ik_wrist_roll_seed
        constraint.tolerance_above = 0.04
        constraint.tolerance_below = 0.04
        constraint.weight = 1.0
        request.path_constraints.joint_constraints.append(constraint)

    def record_motion_event(self, event, label, attempt, request=None, scene=None, result=None):
        """Durably record the ROS messages used in one MoveIt motion attempt."""
        if self.trajectory_record_path is None:
            return
        row = {"schema_version": 1, "event": event, "label": label,
               "attempt": attempt, "wall_unix_s": time.time(),
               "ros_stamp_ns": self.get_clock().now().nanoseconds}
        for name, message in (("request", request), ("scene", scene), ("result", result)):
            if message is not None:
                row[name] = message_to_ordereddict(message)
        with self.trajectory_record_path.open("a") as stream:
            stream.write(json.dumps(row, separators=(",", ":"), allow_nan=False) + "\n")

    def run_motion_action(self, client, request, label):
        physical = self.transport_mode == "physical_contact"
        if physical:
            self.require_physical_contact()
        handle = self.spin_future(client.send_goal_async(request), 20.0, f"{label} goal response")
        if handle is None or not handle.accepted:
            raise RuntimeError(f"Action rejected {label}")
        self.active_motion_handle = handle
        try:
            if physical:
                if self.contact_fault:
                    handle.cancel_goal_async()
                self.require_physical_contact()
            result = handle.get_result_async()
            rclpy.spin_until_future_complete(self, result, timeout_sec=self.action_timeout)
            if not result.done():
                cancel = handle.cancel_goal_async()
                rclpy.spin_until_future_complete(self, cancel, timeout_sec=10.0)
                raise TimeoutError(f"Timed out waiting for {label}; cancellation was requested")
            if physical:
                self.require_physical_contact()
            return result.result().result
        finally:
            self.active_motion_handle = None

    def approach_plan_fits(self, trajectory, label):
        points = trajectory.joint_trajectory.points
        if not points:
            raise RuntimeError(f"No joint trajectory points for {label}")
        duration = points[-1].time_from_start
        seconds = duration.sec + duration.nanosec / 1e9
        if seconds <= 0.0:
            raise RuntimeError(f"Invalid trajectory duration for {label}: {seconds:.3f}s")
        remaining = self.visual_lock_remaining_seconds()
        # Leave time for dispatch and post-motion alignment, including corrective moves.
        reserve = 5.0 if label == "grasp" else 1.0
        fits = seconds + reserve <= remaining
        self.get_logger().info(
            f"Approach time budget for {label}: plan={seconds:.3f}s, "
            f"remaining={remaining:.3f}s, reserve={reserve:.3f}s, fits={fits}"
        )
        return fits

    def move_to(self, label, link_name, position, orientation=None, point_offset=None):
        if point_offset is not None and orientation is not None:
            raise ValueError("Offset point goals currently require position-only planning")
        if not self.move_group.wait_for_server(timeout_sec=12.0):
            raise RuntimeError("MoveGroup action server is unavailable")
        request = MoveGroup.Goal()
        request.request.group_name = "alpha5"
        request.request.pipeline_id = "ompl"
        request.request.start_state.joint_state = copy.deepcopy(self.latest_joint_state)
        request.request.num_planning_attempts = 5
        request.request.allowed_planning_time = self.planning_time
        request.request.max_velocity_scaling_factor = self.velocity_scaling
        request.request.max_acceleration_scaling_factor = self.acceleration_scaling
        self.constrain_physical_wrist_path(request.request, label)
        request.request.workspace_parameters.header.frame_id = self.planning_frame
        request.request.workspace_parameters.min_corner.x = -1.0
        request.request.workspace_parameters.min_corner.y = -1.0
        request.request.workspace_parameters.min_corner.z = -1.0
        request.request.workspace_parameters.max_corner.x = 1.0
        request.request.workspace_parameters.max_corner.y = 1.0
        request.request.workspace_parameters.max_corner.z = 1.0
        if point_offset is not None:
            request.request.goal_constraints = [
                self.point_goal_joint_constraints(link_name, position, point_offset)
            ]
        elif orientation is not None:
            if not self.ik_client.wait_for_service(timeout_sec=8.0):
                raise RuntimeError("MoveIt IK service is unavailable")
            ik = GetPositionIK.Request()
            ik.ik_request.group_name = self.get_parameter("ik_group").value
            ik.ik_request.ik_link_name = link_name
            ik.ik_request.pose_stamped.header.frame_id = self.planning_frame
            (ik.ik_request.pose_stamped.pose.position.x,
             ik.ik_request.pose_stamped.pose.position.y,
             ik.ik_request.pose_stamped.pose.position.z) = position
            (ik.ik_request.pose_stamped.pose.orientation.x,
             ik.ik_request.pose_stamped.pose.orientation.y,
             ik.ik_request.pose_stamped.pose.orientation.z,
             ik.ik_request.pose_stamped.pose.orientation.w) = orientation
            ik.ik_request.robot_state.joint_state = copy.deepcopy(self.latest_joint_state)
            ik.ik_request.robot_state.is_diff = True
            self.apply_wrist_roll_seed(ik.ik_request)
            ik.ik_request.avoid_collisions = True
            ik.ik_request.timeout.sec = 0
            ik.ik_request.timeout.nanosec = 800_000_000
            ik_result = self.spin_future(
                self.ik_client.call_async(ik), 5.0, f"{label} inverse kinematics"
            )
            if ik_result.error_code.val == -31:
                raise NoCollisionFreeIK(f"No collision-free IK solution for {label}: error code -31")
            if ik_result.error_code.val != 1:
                raise RuntimeError(f"IK failed for {label}: error code {ik_result.error_code.val}")
            self.enforce_wrist_roll(ik_result.solution, link_name, position)
            solution = dict(
                zip(
                    ik_result.solution.joint_state.name,
                    ik_result.solution.joint_state.position,
                )
            )
            if self.ik_wrist_roll_seed >= 0.0:
                wrist = solution.get("bluerov2/alpha5_axis_b")
                if wrist is None or abs(wrist - self.ik_wrist_roll_seed) > self.ik_joint_tolerance:
                    raise RuntimeError("IK did not satisfy the requested wrist roll")
            constraints = Constraints()
            joint_tolerance = self.ik_joint_tolerance
            if self.transport_mode == "physical_contact" and label.startswith("grasp_alignment_"):
                # The normal tolerance permits millimeters of tip error, which
                # can erase the final small correction before the closure gate.
                joint_tolerance = min(joint_tolerance, 0.003)
            for joint_name in (
                "bluerov2/alpha5_axis_b",
                "bluerov2/alpha5_axis_c",
                "bluerov2/alpha5_axis_d",
                "bluerov2/alpha5_axis_e",
            ):
                if joint_name not in solution:
                    raise RuntimeError(f"IK response omitted {joint_name}")
                joint_constraint = JointConstraint()
                joint_constraint.joint_name = joint_name
                joint_constraint.position = solution[joint_name]
                joint_constraint.tolerance_above = joint_tolerance
                joint_constraint.tolerance_below = joint_tolerance
                joint_constraint.weight = 1.0
                constraints.joint_constraints.append(joint_constraint)
            request.request.goal_constraints = [constraints]
        else:
            request.request.goal_constraints = [
                self.make_constraints(link_name, position, point_offset=point_offset)
            ]
        bounded_approach = self.transport_mode == "physical_contact" and (
            label == "grasp" or label.startswith("grasp_alignment_")
        )
        if bounded_approach and not self.execute_trajectory.wait_for_server(timeout_sec=8.0):
            raise RuntimeError("MoveIt trajectory execution server is unavailable")
        request.planning_options.plan_only = bounded_approach
        request.planning_options.replan = False
        request.planning_options.look_around = False
        self.get_logger().info(
            f"Planning {label}: {link_name} -> "
            f"({position[0]:.3f}, {position[1]:.3f}, {position[2]:.3f})"
        )
        result = None
        total_attempts = self.planning_retries + 1
        for attempt in range(1, total_attempts + 1):
            if self.latest_joint_state is not None:
                request.request.start_state.joint_state = copy.deepcopy(
                    self.latest_joint_state
                )
            if bounded_approach:
                self.visual_lock_remaining_seconds()
            scene_before = self.planning_scene() if self.trajectory_record_path is not None else None
            self.record_motion_event("move_group_request", label, attempt,
                                     request=request, scene=scene_before)
            result = self.run_motion_action(self.move_group, request, f"{label} attempt {attempt}")
            self.record_motion_event("move_group_result", label, attempt, result=result)
            if result.error_code.val == 1:
                if bounded_approach:
                    trajectory = result.planned_trajectory
                    if not self.approach_plan_fits(trajectory, label):
                        if attempt == total_attempts:
                            raise RuntimeError(f"No {label} trajectory fits the remaining visual lock time")
                        self.get_logger().warning(f"Discarding overlong {label} plan {attempt}/{total_attempts}")
                        continue
                    execution = ExecuteTrajectory.Goal(trajectory=trajectory)
                    self.record_motion_event("execute_trajectory_request", label, attempt,
                                             request=execution)
                    reply = self.run_motion_action(self.execute_trajectory, execution, f"{label} execution")
                    self.record_motion_event("execute_trajectory_result", label, attempt,
                                             result=reply)
                    if reply.error_code.val != 1:
                        raise RuntimeError(f"{label} execution failed with MoveIt error code {reply.error_code.val}")
                break
            # The MoveGroup action can collapse a ValidateSolution rejection
            # to FAILURE. Retry that code only when execution was disabled.
            retryable = result.error_code.val in (-1, -2) or (
                bounded_approach and result.error_code.val == 99999
            )
            if not retryable or attempt == total_attempts:
                raise RuntimeError(
                    f"{label} failed with MoveIt error code {result.error_code.val} "
                    f"after {attempt} attempt(s)"
                )
            self.get_logger().warning(
                f"{label} plan attempt {attempt}/{total_attempts} returned "
                f"MoveIt error {result.error_code.val}; retrying from current state"
            )
            rclpy.spin_once(self, timeout_sec=0.2)
        if result is None or result.error_code.val != 1:
            raise RuntimeError(f"{label} did not produce a valid plan")
        points = result.planned_trajectory.joint_trajectory.points
        self.get_logger().info(f"{label} complete; trajectory points={len(points)}")

    def attached_center_offset(self):
        scene = self.planning_scene()
        matches = [entry for entry in scene.robot_state.attached_collision_objects
                   if entry.object.id == self.target_id]
        if len(matches) != 1:
            raise RuntimeError("Expected exactly one attached target before placing")
        entry = matches[0]
        obj = entry.object
        if len(obj.primitives) != 1 or len(obj.primitive_poses) != 1:
            raise RuntimeError("Placement requires a single target primitive")
        if obj.primitives[0].type != SolidPrimitive.SPHERE:
            raise RuntimeError("Placement center currently supports spherical targets")
        q = obj.pose.orientation
        quat = (q.x, q.y, q.z, q.w)
        # An unset CollisionObject pose denotes the identity in our scene publisher.
        if sum(v*v for v in quat) == 0.0:
            quat = (0.0, 0.0, 0.0, 1.0)
        p = obj.primitive_poses[0].position
        rotated = self.rotate_vector_xyzw(quat, (p.x, p.y, p.z))
        center = PoseStamped()
        center.header.frame_id = obj.header.frame_id or entry.link_name
        center.pose.orientation.w = 1.0
        center.pose.position.x = obj.pose.position.x + rotated[0]
        center.pose.position.y = obj.pose.position.y + rotated[1]
        center.pose.position.z = obj.pose.position.z + rotated[2]
        if center.header.frame_id != entry.link_name:
            center = self.tf_buffer.transform(
                center, entry.link_name, timeout=Duration(seconds=1.0)
            )
        p = center.pose.position
        offset = (p.x, p.y, p.z)
        if not all(math.isfinite(v) for v in offset):
            raise RuntimeError("Attached target center is not finite")
        self.get_logger().info(
            f"Placing object center: link={entry.link_name}, offset={offset}"
        )
        return entry.link_name, offset

    def run_mission(self):
        self.wait_for_inputs()
        scene = self.planning_scene()
        if any(
            entry.object.id == self.target_id
            for entry in scene.robot_state.attached_collision_objects
        ):
            raise RuntimeError("Target is already attached; release/reset before a new run")
        if self.transport_mode == "physical_contact":
            initial_visual_world = self.prepare_physical_approach_scene(self.capture_world_detection())
            target = self.tf_buffer.transform(initial_visual_world, self.planning_frame,
                                              timeout=Duration(seconds=0.0)).pose.position
        else:
            if not any(obj.id == self.target_id for obj in scene.world.collision_objects):
                raise RuntimeError("Target is absent from MoveIt world collision objects")
            target = self.get_target_in_planning_frame()
        q = self.grasp_orientation
        if any(abs(a-b) > 1e-9 for a,b in zip(self.grasp_offset, self.modeled_grasp_offset)):
            raise RuntimeError("grasp_offset must match the modeled grasp_center link")
        grasp_position = [target.x, target.y, target.z]
        approach = self.rotate_vector_xyzw(q, (0.0, 0.0, 1.0))
        approach_norm = math.sqrt(sum(value * value for value in approach))
        pregrasp_position = [
            grasp_position[i] - self.pregrasp_distance * approach[i] / approach_norm
            for i in range(3)
        ]
        self.get_logger().info(
            f"Target in {self.planning_frame}: "
            f"({target.x:.3f}, {target.y:.3f}, {target.z:.3f})"
        )

        self.set_jaw_angle(self.jaw_open_angle)
        self.wait_for_gripper(self.jaw_open_angle)
        if self.transport_mode == "physical_contact":
            self.approach_guard_since_ns = self.get_clock().now().nanoseconds
            self.approach_guard_active = True
            self.phase("approach_started")
        if self.transport_mode == "physical_contact":
            # A lateral view offset can keep the fingers out of the camera ray.
            pregrasp_position[1] += self.physical_pregrasp_lateral_offset
            direction = [value / approach_norm for value in approach]
            self.move_physical_pregrasp(pregrasp_position, q, direction)
        else:
            self.move_to("pregrasp", self.grasp_center_link, pregrasp_position, q)
        if self.transport_mode == "physical_contact":
            finished_ns = self.get_clock().now().nanoseconds
            observation = self.capture_world_detection(after_ns=finished_ns)
            self.confirm_stationary_visual_lock(initial_visual_world, observation)
            self.update_scene_target(self.visual_lock)
            locked = self.locked_target_in_frame(self.planning_frame).pose.position
            grasp_position = [locked.x, locked.y, locked.z]
            self.phase("visual_lock_acquired")
        generation_before_alignment = self.detection_generation
        self.move_to("grasp", self.grasp_center_link, grasp_position, q)
        aligned = False
        for correction in range(4):
            (
                target_position,
                parent_orientation,
                parent_position,
                alignment_error,
            ) = (self.predict_locked_alignment() if self.transport_mode == "physical_contact"
                 else self.verify_grasp_alignment(generation_before_alignment))
            if alignment_error <= self.grasp_alignment_tolerance:
                aligned = True
                break
            if correction == 3:
                break
            generation_before_alignment = self.detection_generation
            self.move_grasp_alignment(correction, target_position, parent_orientation, parent_position, alignment_error)
        if not aligned:
            raise RuntimeError(
                f"Target remains outside the {self.grasp_alignment_tolerance:.3f} m "
                "grasp tolerance after 3 position corrections; refusing to close/attach"
            )
        # Physical mode freezes the bounded pregrasp prediction; logical mode
        # freezes a fresh post-motion observation. Contacts remain mandatory in
        # physical mode before the estimated payload is used for transport.
        delta = [target_position[i] - parent_position[i] for i in range(3)]
        self.payload_offset = self.rotate_vector_xyzw(
            (-parent_orientation[0], -parent_orientation[1], -parent_orientation[2], parent_orientation[3]), delta
        )
        self.approach_guard_active = False
        if self.transport_mode == "physical_contact":
            self.phase("closing")
        self.close_and_verify_grasp()
        if self.transport_mode == "physical_contact":
            self.monitor_physical_contact = True
            self.require_physical_contact()
            self.phase("contacts_confirmed")
            self.payload_offset = self.measure_contact_payload_offset()
            self.apply_payload_scene(True)
            self.phase("payload_scene_added")
        else:
            self.send_grasp_command("attach")
        place_link, place_offset = self.attached_center_offset()
        self.move_to("place", place_link, self.place_position, point_offset=place_offset)
        if self.transport_mode == "physical_contact":
            self.verify_physical_placement(place_link)
            self.release_physical_payload()
        else:
            self.verify_placement_center(place_link, place_offset)
            self.set_jaw_angle(self.jaw_open_angle)
            self.wait_for_gripper(self.jaw_open_angle)
            self.send_grasp_command("detach")
        self.get_logger().info("Pick-and-place cycle completed")


def main():
    rclpy.init()
    node = AutonomousPickPlace()
    try:
        node.run_mission()
        return 0
    except Exception as exc:
        node.get_logger().error(f"Pick-and-place mission stopped: {exc}")
        try:
            node.recover_unloaded_scene()
        except Exception as recovery_exc:
            node.get_logger().error(f"Unloaded scene recovery failed: {recovery_exc}")
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
