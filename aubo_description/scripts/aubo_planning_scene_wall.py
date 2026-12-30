#!/usr/bin/env python3

import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive
from visualization_msgs.msg import Marker, MarkerArray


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

        self._enabled = bool(self.get_parameter("enabled").value)
        self._frame_id = self.get_parameter("frame_id").value
        self._object_id = self.get_parameter("object_id").value
        self._x_min = float(self.get_parameter("x_min").value)
        self._x_max = float(self.get_parameter("x_max").value)
        self._y_center = float(self.get_parameter("y_center").value)
        self._z_min = float(self.get_parameter("z_min").value)
        self._z_max = float(self.get_parameter("z_max").value)
        self._thickness = float(self.get_parameter("thickness").value)

        self._marker_publisher = self.create_publisher(
            MarkerArray, "/collision_wall/marker_array", 10
        )

        if not self._enabled:
            self._apply_collision_object(CollisionObject.REMOVE)
            self.get_logger().info(
                "Collision wall disabled: removed any existing wall and "
                "will not publish a visualization marker."
            )
            return

        self._size_x = self._x_max - self._x_min
        self._size_z = self._z_max - self._z_min
        if (
            self._size_x <= 0.0
            or self._size_z <= 0.0
            or self._thickness <= 0.0
        ):
            raise ValueError(
                "Collision wall requires x_max > x_min, z_max > z_min, "
                "and thickness > 0."
            )

        self._pose = Pose()
        self._pose.position.x = (self._x_min + self._x_max) / 2.0
        self._pose.position.y = self._y_center
        self._pose.position.z = (self._z_min + self._z_max) / 2.0
        self._pose.orientation.w = 1.0

        self._apply_collision_object(CollisionObject.ADD)

        # Periodic publication makes the marker visible even if RViz starts later.
        self._publish_marker()
        self._marker_timer = self.create_timer(0.5, self._publish_marker)

        self.get_logger().info(
            f"Added collision and RViz wall '{self._object_id}' in "
            f"'{self._frame_id}': x=[{self._x_min:.3f}, {self._x_max:.3f}], "
            f"y={self._y_center:.3f} (thickness={self._thickness:.3f}), "
            f"z=[{self._z_min:.3f}, {self._z_max:.3f}] m."
        )

    def _apply_collision_object(self, operation):
        collision_object = CollisionObject()
        collision_object.header.frame_id = self._frame_id
        collision_object.id = self._object_id
        collision_object.operation = operation

        if operation == CollisionObject.ADD:
            box = SolidPrimitive()
            box.type = SolidPrimitive.BOX
            box.dimensions = [
                self._size_x,
                self._thickness,
                self._size_z,
            ]
            collision_object.primitives.append(box)
            collision_object.primitive_poses.append(self._pose)

        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects.append(collision_object)

        client = self.create_client(
            ApplyPlanningScene, "/apply_planning_scene"
        )
        self.get_logger().info(
            "Waiting for MoveIt /apply_planning_scene service..."
        )
        while rclpy.ok() and not client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info(
                "MoveIt Planning Scene service is not ready yet."
            )

        if not rclpy.ok():
            self.destroy_client(client)
            return

        request = ApplyPlanningScene.Request()
        request.scene = scene
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future)

        if future.exception() is not None:
            self.destroy_client(client)
            raise RuntimeError(
                f"Failed to update collision wall: {future.exception()}"
            )

        response = future.result()
        self.destroy_client(client)
        if response is None or not response.success:
            raise RuntimeError(
                "MoveIt rejected the collision wall Planning Scene update."
            )

    def _publish_marker(self):
        marker = Marker()
        marker.header.frame_id = self._frame_id
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = self._object_id
        marker.id = 0
        marker.type = Marker.CUBE
        marker.action = Marker.ADD
        marker.pose = self._pose
        marker.scale.x = self._size_x
        marker.scale.y = self._thickness
        marker.scale.z = self._size_z
        marker.color.r = 0.10
        marker.color.g = 0.65
        marker.color.b = 0.95
        marker.color.a = 0.38
        marker.lifetime = Duration(sec=1, nanosec=0)

        marker_array = MarkerArray()
        marker_array.markers.append(marker)
        self._marker_publisher.publish(marker_array)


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
