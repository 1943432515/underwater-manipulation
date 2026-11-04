#!/usr/bin/env python3
"""Bridge grasp commands and synchronize the carried object with MoveIt."""

import rclpy
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.msg import AttachedCollisionObject, CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.node import Node
from rclpy.time import Time
from ros_gz_interfaces.msg import Entity, EntityFactory
from ros_gz_interfaces.srv import DeleteEntity, SpawnEntity
from tf2_ros import Buffer, TransformException, TransformListener
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Empty, String


class GraspManager(Node):
    def __init__(self):
        super().__init__("grasp_manager")
        self.declare_parameter("release_on_startup", True)
        self.declare_parameter("reset_target_after_startup_detach", False)
        self.declare_parameter("target_model_sdf", "")
        self.declare_parameter("world_name", "ocean")
        self.declare_parameter("startup_target_pose", [1.35, 0.30, -1.30, 0.0, 0.0, 0.0, 1.0])
        self.declare_parameter("object_id", "carry_sphere_test")
        self.declare_parameter("object_radius", 0.015)
        self.declare_parameter("parent_link", "bluerov2/alpha5_m1_link")
        self.declare_parameter("planning_frame", "world")
        self.declare_parameter("object_center_in_parent", [0.0, 0.0, 0.21])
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
        self.object_id = self.get_parameter("object_id").value
        self.target_model_sdf = self.get_parameter("target_model_sdf").value
        self.world_name = self.get_parameter("world_name").value
        self.startup_target_pose = list(
            self.get_parameter("startup_target_pose").value
        )
        self.reset_target_after_startup_detach = bool(
            self.get_parameter("reset_target_after_startup_detach").value
        )
        if len(self.startup_target_pose) != 7:
            raise ValueError("startup_target_pose must contain x,y,z,qx,qy,qz,qw")
        self.object_radius = float(self.get_parameter("object_radius").value)
        self.parent_link = self.get_parameter("parent_link").value
        self.planning_frame = self.get_parameter("planning_frame").value
        self.object_center = list(self.get_parameter("object_center_in_parent").value)
        self.object_orientation = [0.0, 0.0, 0.0, 1.0]
        self.touch_links = list(self.get_parameter("touch_links").value)
        self.last_object_pose = None
        self.object_attached = False
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.attach_pub = self.create_publisher(Empty, "grasp_attach", 10)
        self.detach_pub = self.create_publisher(Empty, "grasp_detach", 10)
        self.command_sub = self.create_subscription(
            String, "grasp_command", self.on_command, 10
        )
        self.state_sub = self.create_subscription(
            String, "grasp_state", self.on_state, 10
        )
        self.pose_sub = self.create_subscription(
            PoseStamped, "detected_object_pose", self.on_object_pose, 10
        )
        self.scene_client = self.create_client(
            ApplyPlanningScene, "/apply_planning_scene"
        )
        self.delete_entity_client = self.create_client(
            DeleteEntity, f"/world/{self.world_name}/remove"
        )
        self.spawn_entity_client = self.create_client(
            SpawnEntity, f"/world/{self.world_name}/create"
        )
        self.startup_respawn_pending = False

        self.startup_release_pending = bool(
            self.get_parameter("release_on_startup").value
        )
        self.get_logger().info(
            "Ready on grasp_command; startup detach is "
            + ("enabled" if self.startup_release_pending else "disabled")
        )

    def on_object_pose(self, msg):
        # Keep the latest camera estimate while attached so detach restores the
        # object's release pose instead of its stale pre-grasp pose.
        if msg.header.frame_id:
            self.last_object_pose = msg

    def send_scene_diff(self, scene):
        if not self.scene_client.service_is_ready():
            self.get_logger().warning(
                "MoveIt apply_planning_scene is unavailable; skipped grasp scene sync"
            )
            return
        request = ApplyPlanningScene.Request()
        request.scene = scene
        self.scene_client.call_async(request).add_done_callback(self.on_scene_result)

    def on_scene_result(self, future):
        try:
            response = future.result()
        except Exception as exc:
            self.get_logger().error(f"MoveIt grasp scene update failed: {exc}")
            return
        if not response.success:
            self.get_logger().error("MoveIt rejected the grasp scene update")

    def sync_attached_object(self, attached):
        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.is_diff = True
        obj = CollisionObject()
        obj.id = self.object_id
        if attached:
            obj.header.frame_id = self.parent_link
            primitive = SolidPrimitive()
            primitive.type = SolidPrimitive.SPHERE
            primitive.dimensions = [self.object_radius]
            from geometry_msgs.msg import Pose
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = self.object_center
            pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = self.object_orientation
            obj.primitives = [primitive]
            obj.primitive_poses = [pose]
            obj.operation = CollisionObject.ADD

            attached_obj = AttachedCollisionObject()
            attached_obj.link_name = self.parent_link
            attached_obj.touch_links = self.touch_links
            attached_obj.object = obj
            scene.robot_state.attached_collision_objects = [attached_obj]
            # MoveIt transfers an ADDed attached collision object out of the
            # world scene itself; a separate world REMOVE races and can make
            # ApplyPlanningScene report failure after the attach was applied.
            self.send_scene_diff(scene)
            self.get_logger().info(
                f"Adding {self.object_id} to MoveIt as attached to {self.parent_link}"
            )
        else:
            attached_obj = AttachedCollisionObject()
            attached_obj.link_name = self.parent_link
            attached_obj.object.id = self.object_id
            attached_obj.object.operation = CollisionObject.REMOVE
            scene.robot_state.attached_collision_objects = [attached_obj]
            release_pose = self.release_pose_in_planning_frame()
            if release_pose is not None or self.last_object_pose is not None:
                world_obj = CollisionObject()
                world_obj.id = self.object_id
                primitive = SolidPrimitive()
                primitive.type = SolidPrimitive.SPHERE
                primitive.dimensions = [self.object_radius]
                world_obj.primitives = [primitive]
                if release_pose is not None:
                    world_obj.header.frame_id = self.planning_frame
                    world_obj.header.stamp = self.get_clock().now().to_msg()
                    world_obj.primitive_poses = [release_pose]
                    p = release_pose.position
                    self.get_logger().info(
                        f"Restoring {self.object_id} at release pose "
                        f"({p.x:.3f}, {p.y:.3f}, {p.z:.3f}) in {self.planning_frame}"
                    )
                else:
                    world_obj.header = self.last_object_pose.header
                    world_obj.primitive_poses = [self.last_object_pose.pose]
                    self.get_logger().warning(
                        "Could not resolve release pose from TF; falling back to last camera estimate"
                    )
                world_obj.operation = CollisionObject.ADD
                scene.world.collision_objects = [world_obj]
            self.send_scene_diff(scene)
            self.get_logger().info(
                f"Removed attached {self.object_id} from the MoveIt robot state"
            )

    def release_pose_in_planning_frame(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                self.planning_frame, self.parent_link, Time()
            )
        except TransformException as exc:
            self.get_logger().warning(
                f"Could not transform {self.parent_link} into {self.planning_frame} at release: {exc}"
            )
            return None
        t = transform.transform.translation
        q = transform.transform.rotation
        rotated = self.rotate_vector((q.x, q.y, q.z, q.w), self.object_center)
        pose = Pose()
        pose.position.x = t.x + rotated[0]
        pose.position.y = t.y + rotated[1]
        pose.position.z = t.z + rotated[2]
        orientation = self.multiply_quaternions(
            (q.x, q.y, q.z, q.w), self.object_orientation
        )
        (pose.orientation.x, pose.orientation.y,
         pose.orientation.z, pose.orientation.w) = orientation
        return pose

    def on_command(self, msg):
        command = msg.data.strip().lower()
        if command == "attach":
            self.startup_release_pending = False
            self.attach_pub.publish(Empty())
            self.get_logger().info("Sent attach command")
        elif command == "detach":
            self.startup_release_pending = False
            self.detach_pub.publish(Empty())
            self.get_logger().info("Sent detach command")
        else:
            self.get_logger().warning(
                f"Ignoring unknown command {msg.data!r}; use attach or detach"
            )

    @staticmethod
    def rotate_vector(quaternion, vector):
        qx, qy, qz, qw = quaternion
        vx, vy, vz = vector
        tx = 2.0 * (qy * vz - qz * vy)
        ty = 2.0 * (qz * vx - qx * vz)
        tz = 2.0 * (qx * vy - qy * vx)
        return (
            vx + qw * tx + qy * tz - qz * ty,
            vy + qw * ty + qz * tx - qx * tz,
            vz + qw * tz + qx * ty - qy * tx,
        )

    @staticmethod
    def multiply_quaternions(a, b):
        ax, ay, az, aw = a
        bx, by, bz, bw = b
        return (
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz,
        )

    def update_attached_pose_from_tf(self):
        if self.last_object_pose is None:
            return
        try:
            transform = self.tf_buffer.lookup_transform(
                self.parent_link, self.last_object_pose.header.frame_id, Time()
            )
        except TransformException as exc:
            self.get_logger().warning(
                f"Could not transform target pose into {self.parent_link}: {exc}"
            )
            return
        t = transform.transform.translation
        q = transform.transform.rotation
        q_parent_world = (q.x, q.y, q.z, q.w)
        p = self.last_object_pose.pose.position
        rotated = self.rotate_vector(q_parent_world, (p.x, p.y, p.z))
        self.object_center = [
            rotated[0] + t.x,
            rotated[1] + t.y,
            rotated[2] + t.z,
        ]
        o = self.last_object_pose.pose.orientation
        self.object_orientation = list(
            self.multiply_quaternions(
                q_parent_world, (o.x, o.y, o.z, o.w)
            )
        )

    def on_state(self, msg):
        self.get_logger().info(f"Gazebo grasp state: {msg.data}")
        if msg.data == "attached":
            self.object_attached = True
        elif msg.data == "detached":
            self.object_attached = False
        if msg.data == "attached" and self.startup_release_pending:
            self.startup_release_pending = False
            self.startup_respawn_pending = (
                self.reset_target_after_startup_detach and bool(self.target_model_sdf)
            )
            self.detach_pub.publish(Empty())
            self.get_logger().info(
                "Released the first target attachment after Gazebo reported it"
            )
            return
        if msg.data == "attached":
            self.update_attached_pose_from_tf()
            self.sync_attached_object(True)
        elif msg.data == "detached":
            if self.startup_respawn_pending:
                self.startup_respawn_pending = False
                self.respawn_startup_target()
                return
            self.sync_attached_object(False)

    def respawn_startup_target(self):
        if not self.delete_entity_client.service_is_ready() or not self.spawn_entity_client.service_is_ready():
            self.get_logger().error(
                "Gazebo entity delete/spawn services are unavailable; startup target velocity was not reset"
            )
            return
        request = DeleteEntity.Request()
        request.entity.name = self.object_id
        request.entity.type = Entity.MODEL
        self.delete_entity_client.call_async(request).add_done_callback(
            self.on_startup_target_deleted
        )

    def on_startup_target_deleted(self, future):
        try:
            response = future.result()
        except Exception as exc:
            self.get_logger().error(f"Could not remove startup target: {exc}")
            return
        if not response.success:
            self.get_logger().error("Gazebo refused to remove startup target")
            return
        request = SpawnEntity.Request()
        factory = EntityFactory()
        factory.name = self.object_id
        factory.sdf_filename = self.target_model_sdf
        factory.relative_to = "world"
        (
            factory.pose.position.x,
            factory.pose.position.y,
            factory.pose.position.z,
            factory.pose.orientation.x,
            factory.pose.orientation.y,
            factory.pose.orientation.z,
            factory.pose.orientation.w,
        ) = self.startup_target_pose
        request.entity_factory = factory
        self.spawn_entity_client.call_async(request).add_done_callback(
            self.on_startup_target_spawned
        )

    def on_startup_target_spawned(self, future):
        try:
            response = future.result()
        except Exception as exc:
            self.get_logger().error(f"Could not respawn startup target: {exc}")
            return
        if response.success:
            self.get_logger().info(
                "Respawned the startup target at its configured pose with zero initial velocity"
            )
        else:
            self.get_logger().error("Gazebo refused to respawn the startup target")


def main():
    rclpy.init()
    node = GraspManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
