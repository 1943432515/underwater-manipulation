#!/usr/bin/env python3
import copy
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from moveit_msgs.msg import AllowedCollisionEntry, CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import String
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
import tf2_geometry_msgs  # noqa: F401 - registers PoseStamped transforms


class TargetSceneObject(Node):
    """Mirror a detected spherical object into MoveIt planning scene."""

    def __init__(self):
        super().__init__("target_scene_object")
        self.declare_parameter("object_id", "carry_sphere_test")
        self.declare_parameter("radius", 0.015)
        self.declare_parameter("pose_update_threshold", 0.005)
        self.declare_parameter("detection_timeout", 1.0)
        self.declare_parameter("scene_refresh_period", 2.0)
        self.declare_parameter(
            "touch_links",
            [
                "bluerov2/alpha5_m1_link",
                "bluerov2/alpha5_rs1_124_link",
                "bluerov2/alpha5_rs1_130_link",
                "bluerov2/alpha5_rs1_139_link",
                "bluerov2/alpha5_tcp",
            ],
        )
        self.declare_parameter("planning_frame", "world")
        self.planning_frame = self.get_parameter("planning_frame").value
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.object_id = self.get_parameter("object_id").value
        self.radius = float(self.get_parameter("radius").value)
        self.pose_update_threshold = float(
            self.get_parameter("pose_update_threshold").value
        )
        self.detection_timeout = float(self.get_parameter("detection_timeout").value)
        self.touch_links = list(self.get_parameter("touch_links").value)
        if not math.isfinite(self.radius) or self.radius <= 0.0:
            raise ValueError("radius must be positive and finite")
        if (
            not math.isfinite(self.pose_update_threshold)
            or self.pose_update_threshold <= 0.0
        ):
            raise ValueError("pose_update_threshold must be positive and finite")

        if not math.isfinite(self.detection_timeout) or self.detection_timeout <= 0.0:
            raise ValueError("detection_timeout must be positive and finite")

        self.scene_refresh_period = float(self.get_parameter("scene_refresh_period").value)
        if not math.isfinite(self.scene_refresh_period) or self.scene_refresh_period <= 0.0:
            raise ValueError("scene_refresh_period must be positive and finite")
        self.last_scene_refresh_wall = 0.0
        self.object_attached = False
        self.declare_parameter("startup_payload_owned", False)
        self.payload_owned = bool(self.get_parameter("startup_payload_owned").value)
        self.scene_epoch = 0
        self.inflight_scene_updates = []
        self.scene_write_failed = False
        self.pending_owner_ack = None
        self.owner_state_pub = self.create_publisher(String, "scene_object_state", 10)
        self.owner_timer = self.create_timer(0.05, self.publish_owner_ack)
        self.detached_at_ns = None
        self.pending_collision_object = None
        self.last_detection_time = None
        self.service_warned = False
        self.last_pose_key = None
        self.retry_timer = self.create_timer(0.5, self.retry_pending_update)
        self.detection_timer = self.create_timer(0.25, self.expire_lost_detection)
        self.scene_client = self.create_client(
            ApplyPlanningScene, "/apply_planning_scene"
        )
        self.scene_query_client = self.create_client(
            GetPlanningScene, "/get_planning_scene"
        )
        self.pose_sub = self.create_subscription(
            PoseStamped, "detected_object_pose", self.on_pose, 10
        )
        self.command_sub = self.create_subscription(
            String, "scene_object_command", self.on_command, 10
        )
        self.grasp_state_sub = self.create_subscription(
            String, "grasp_state", self.on_grasp_state, 10
        )
        self.get_logger().info(
            "Listening for detected_object_pose; scene_object_command accepts remove"
        )

    def apply_collision_object(self, collision_object):
        if not self.scene_client.service_is_ready():
            self.pending_collision_object = collision_object
            if not self.service_warned:
                self.get_logger().warning(
                    "MoveIt apply_planning_scene is unavailable; keeping the latest scene update"
                )
                self.service_warned = True
            return
        if collision_object.operation != CollisionObject.ADD:
            self.send_scene_update(collision_object)
            return
        if not self.scene_query_client.service_is_ready():
            self.pending_collision_object = collision_object
            if not self.service_warned:
                self.get_logger().warning(
                    "MoveIt get_planning_scene is unavailable; keeping the latest scene update"
                )
                self.service_warned = True
            return
        query = GetPlanningScene.Request()
        query.components.components = 128  # ALLOWED_COLLISION_MATRIX
        epoch = self.scene_epoch
        future = self.scene_query_client.call_async(query)
        future.add_done_callback(
            lambda result: self.on_current_acm(result, collision_object, epoch)
        )

    def on_current_acm(self, future, collision_object, epoch=None):
        if epoch is not None and epoch != self.scene_epoch:
            return
        if (self.object_attached or self.payload_owned) and collision_object.operation == CollisionObject.ADD:
            self.pending_collision_object = None
            return
        try:
            acm = future.result().scene.allowed_collision_matrix
        except Exception as exc:
            self.get_logger().error(f"Could not read MoveIt collision matrix: {exc}")
            self.pending_collision_object = collision_object
            return
        names = list(acm.entry_names)
        rows = [list(entry.enabled) for entry in acm.entry_values]
        if len(rows) != len(names) or any(len(row) != len(names) for row in rows):
            self.get_logger().error("MoveIt collision matrix is not square; refusing scene update")
            self.pending_collision_object = collision_object
            return

        def ensure_entry(name):
            if name in names:
                return
            for row in rows:
                row.append(False)
            names.append(name)
            rows.append([False] * len(names))

        ensure_entry(collision_object.id)
        for link in self.touch_links:
            ensure_entry(link)
        object_index = names.index(collision_object.id)
        for link in self.touch_links:
            link_index = names.index(link)
            rows[object_index][link_index] = True
            rows[link_index][object_index] = True
        acm.entry_names = names
        acm.entry_values = [
            AllowedCollisionEntry(enabled=row) for row in rows
        ]
        self.send_scene_update(collision_object, acm)

    def send_scene_update(self, collision_object, acm=None):
        if (self.object_attached or self.payload_owned) and collision_object.operation == CollisionObject.ADD:
            self.pending_collision_object = None
            return
        if not self.scene_client.service_is_ready():
            self.pending_collision_object = collision_object
            return
        self.pending_collision_object = None
        self.service_warned = False
        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects = [collision_object]
        if acm is not None:
            scene.allowed_collision_matrix = acm
        request = ApplyPlanningScene.Request()
        request.scene = scene
        future = self.scene_client.call_async(request)
        self.inflight_scene_updates.append(future)
        future.add_done_callback(self.on_scene_result)

    def retry_pending_update(self):
        if self.object_attached or self.payload_owned:
            self.pending_collision_object = None
            return
        if self.pending_collision_object is not None and self.scene_client.service_is_ready():
            collision_object = self.pending_collision_object
            self.apply_collision_object(collision_object)

    def expire_lost_detection(self):
        if self.object_attached or self.payload_owned or self.last_detection_time is None:
            return
        elapsed = (self.get_clock().now() - self.last_detection_time).nanoseconds / 1e9
        if elapsed < self.detection_timeout:
            return
        self.last_detection_time = None
        if self.last_pose_key is None:
            return
        self.get_logger().warning(
            f"No target detection for {self.detection_timeout:.1f}s; retaining the "
            f"last known collision-object pose in {self.planning_frame}"
        )

    def on_grasp_state(self, msg):
        was_attached = self.object_attached
        self.object_attached = msg.data.strip().lower() == "attached"
        # Ignore camera poses from before release so they cannot overwrite the
        # release pose that GraspManager just placed in the world frame.
        if self.object_attached:
            self.detached_at_ns = None
        elif was_attached:
            self.detached_at_ns = self.get_clock().now().nanoseconds
        self.last_detection_time = None
        self.last_pose_key = None
        if self.object_attached:
            self.pending_collision_object = None

    def on_pose(self, msg):
        if self.object_attached or self.payload_owned:
            return
        p = msg.pose.position
        q = msg.pose.orientation
        values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
        if not all(math.isfinite(value) for value in values):
            self.get_logger().warning("Ignoring object pose with non-finite values")
            return
        if not msg.header.frame_id:
            self.get_logger().warning("Ignoring object pose without frame_id")
            return
        if self.detached_at_ns is not None:
            stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            if stamp_ns <= self.detached_at_ns:
                return

        # Transform first so the collision object stays fixed when the ROV moves.
        try:
            pose_for_tf = copy.deepcopy(msg)
            # Gazebo target and TF stamps can differ by a few simulation ticks.
            # A zero stamp requests the latest common transform.
            pose_for_tf.header.stamp = Time().to_msg()
            planning_pose = self.tf_buffer.transform(
                pose_for_tf, self.planning_frame, timeout=Duration(seconds=0.2)
            )
        except TransformException as exc:
            self.get_logger().warning(
                f"Could not transform object pose from {msg.header.frame_id} "
                f"to {self.planning_frame}: {exc}"
            )
            return

        self.last_detection_time = self.get_clock().now()
        p = planning_pose.pose.position
        # A sphere is orientation-independent; filter jitter in the planning frame.
        pose_key = (p.x, p.y, p.z)
        if self.last_pose_key is not None:
            old_x, old_y, old_z = self.last_pose_key
            distance = math.sqrt((p.x-old_x)**2 + (p.y-old_y)**2 + (p.z-old_z)**2)
            if (distance < self.pose_update_threshold
                    and time.monotonic() - self.last_scene_refresh_wall < self.scene_refresh_period):
                return
        self.last_pose_key = pose_key
        # Periodically reapply even an unchanged observation: MoveIt can restart
        # while this publisher retains its previous pose-deduplication cache.
        self.last_scene_refresh_wall = time.monotonic()

        primitive = SolidPrimitive()
        primitive.type = SolidPrimitive.SPHERE
        primitive.dimensions = [self.radius]
        collision_object = CollisionObject()
        collision_object.header.frame_id = self.planning_frame
        collision_object.header.stamp = planning_pose.header.stamp
        collision_object.id = self.object_id
        collision_object.primitives = [primitive]
        collision_object.primitive_poses = [planning_pose.pose]
        collision_object.operation = CollisionObject.ADD
        self.apply_collision_object(collision_object)

    def publish_owner_ack(self):
        if self.pending_owner_ack and not self.scene_write_failed and all(f.done() for f in self.inflight_scene_updates):
            try:
                if not all(f.result().success for f in self.inflight_scene_updates):
                    return
            except Exception:
                return
            self.owner_state_pub.publish(String(data=self.pending_owner_ack))
            self.pending_owner_ack = None

    def on_command(self, msg):
        command, _, token = msg.data.partition(":")
        if command in ("claim_payload", "release_payload") and token:
            self.scene_epoch += 1
            self.payload_owned = command == "claim_payload"
            self.pending_collision_object = None
            self.last_pose_key = None
            self.last_detection_time = None
            if not self.payload_owned:
                self.detached_at_ns = self.get_clock().now().nanoseconds
            self.pending_owner_ack = ("payload_owned:" if self.payload_owned else "perception_owned:") + token
            self.publish_owner_ack()
            return
        if msg.data.strip().lower() != "remove":
            self.get_logger().warning("Only the remove scene command is supported")
            return
        collision_object = CollisionObject()
        collision_object.header.frame_id = "bluerov2/base_link"
        collision_object.id = self.object_id
        collision_object.operation = CollisionObject.REMOVE
        self.last_pose_key = None
        self.apply_collision_object(collision_object)

    def on_scene_result(self, future):
        if future in self.inflight_scene_updates:
            self.inflight_scene_updates.remove(future)
        try:
            response = future.result()
        except Exception as exc:
            self.scene_write_failed = True
            self.get_logger().error(f"Planning scene update failed: {exc}")
            return
        if response.success:
            self.get_logger().info(f"Updated planning-scene object {self.object_id}")
        else:
            self.scene_write_failed = True
            self.get_logger().error("MoveIt rejected the planning-scene update")


def main():
    rclpy.init()
    node = TargetSceneObject()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
