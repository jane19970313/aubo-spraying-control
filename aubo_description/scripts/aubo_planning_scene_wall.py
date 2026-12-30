#!/usr/bin/env python3

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive
from visualization_msgs.msg import Marker


class PlanningSceneWall(Node):
    def __init__(self):
        super().__init__("planning_scene_wall")

        self.declare_parameter("enabled", True)
        self.declare_parameter("frame_id", "world")
        self.declare_parameter("object_id", "collision_wall_y_075")
        self.declare_parameter("x_min", 0.0)
        self.declare_parameter("x_max", 5.1)
        self.declare_parameter("y_center", 0.75)
        self.declare_parameter("z_min", 0.0)
        self.declare_parameter("z_max", 2.2)
        self.declare_parameter("thickness", 0.05)

        self._enabled = self.get_parameter("enabled").value
        if not self._enabled:
            self.get_logger().info("Planning-scene wall is disabled by configuration.")
            return

        frame_id = self.get_parameter("frame_id").value
        object_id = self.get_parameter("object_id").value
        x_min = self.get_parameter("x_min").value
        x_max = self.get_parameter("x_max").value
        y_center = self.get_parameter("y_center").value
        z_min = self.get_parameter("z_min").value
        z_max = self.get_parameter("z_max").value
        thickness = self.get_parameter("thickness").value

        size_x = x_max - x_min
        size_z = z_max - z_min
        if size_x <= 0.0 or size_z <= 0.0 or thickness <= 0.0:
            raise ValueError(
                "Collision wall requires x_max > x_min, z_max > z_min, "
                "and thickness > 0."
            )

        collision_object = CollisionObject()
        collision_object.header.frame_id = frame_id
        collision_object.id = object_id
        collision_object.operation = CollisionObject.ADD

        box = SolidPrimitive()
        box.type = SolidPrimitive.BOX
        box.dimensions = [size_x, thickness, size_z]

        pose = Pose()
        pose.position.x = (x_min + x_max) / 2.0
        pose.position.y = y_center
        pose.position.z = (z_min + z_max) / 2.0
        pose.orientation.w = 1.0

        collision_object.primitives.append(box)
        collision_object.primitive_poses.append(pose)

        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects.append(collision_object)

        self._client = self.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self.get_logger().info("Waiting for MoveIt /apply_planning_scene service...")
        while rclpy.ok() and not self._client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info("MoveIt Planning Scene service is not ready yet.")

        if not rclpy.ok():
            return

        request = ApplyPlanningScene.Request()
        request.scene = scene
        future = self._client.call_async(request)
        rclpy.spin_until_future_complete(self, future)

        if future.exception() is not None:
            raise RuntimeError(f"Failed to apply collision wall: {future.exception()}")

        response = future.result()
        if response is None or not response.success:
            raise RuntimeError("MoveIt rejected the collision wall Planning Scene update.")

        self.get_logger().info(
            f"Added collision wall '{object_id}' in '{frame_id}': "
            f"x=[{x_min:.3f}, {x_max:.3f}], y={y_center:.3f} "
            f"(thickness={thickness:.3f}), z=[{z_min:.3f}, {z_max:.3f}] m."
        )

        # Publish a matching RViz marker; the CollisionObject above remains
        # the authoritative geometry used by MoveIt collision checking.
        self._marker_publisher = self.create_publisher(
            Marker, "/planning_scene_collision_wall", 10
        )
        self._marker = Marker()
        self._marker.header.frame_id = frame_id
        self._marker.ns = "planning_scene_collision_objects"
        self._marker.id = 1
        self._marker.type = Marker.CUBE
        self._marker.action = Marker.ADD
        self._marker.pose = pose
        self._marker.scale.x = size_x
        self._marker.scale.y = thickness
        self._marker.scale.z = size_z
        self._marker.color.r = 0.95
        self._marker.color.g = 0.25
        self._marker.color.b = 0.12
        self._marker.color.a = 0.35
        self._marker_timer = self.create_timer(1.0, self._publish_marker)
        self._publish_marker()

    def _publish_marker(self):
        self._marker.header.stamp = self.get_clock().now().to_msg()
        self._marker_publisher.publish(self._marker)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = PlanningSceneWall()
        if node._enabled:
            rclpy.spin(node)
    except Exception as exc:
        if node is not None:
            node.get_logger().error(str(exc))
        else:
            raise
        raise
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
