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
        self.declare_parameter("active_robots", [1, 2, 3])
        self.declare_parameter("frame_id", "world")
        self.declare_parameter("object_id", "collision_wall_y_075")
        self.declare_parameter("x_min", 0.0)
        self.declare_parameter("x_max", 5.1)
        self.declare_parameter("y_center", 0.75)
        self.declare_parameter("z_min", 0.0)
        self.declare_parameter("z_max", 2.2)
        self.declare_parameter("thickness", 0.05)

        self._enabled = bool(self.get_parameter("enabled").value)
        self._active_robots = [
            int(robot) for robot in self.get_parameter("active_robots").value
        ]
        if not self._active_robots or any(robot not in (1, 2, 3) for robot in self._active_robots):
            raise ValueError("active_robots must contain robot IDs from (1, 2, 3).")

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
        self._size_x = self._x_max - self._x_min
        self._size_z = self._z_max - self._z_min
        if self._enabled and (
            self._size_x <= 0.0 or self._size_z <= 0.0 or self._thickness <= 0.0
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

        self._scene_clients = {}
        self._scene_futures = {}
        self._scene_applied = set()
        for robot_id in self._active_robots:
            endpoint = f"/robot{robot_id}/apply_planning_scene"
            self._scene_clients[robot_id] = self.create_client(
                ApplyPlanningScene, endpoint
            )

        # Publish independently of MoveIt service readiness so RViz can display the wall.
        if self._enabled:
            self._publish_marker()
            self._marker_timer = self.create_timer(0.5, self._publish_marker)

        self._scene_timer = self.create_timer(0.25, self._process_scene_updates)
        self.get_logger().info(
            f"Collision wall {'enabled' if self._enabled else 'disabled'}; "
            f"updating MoveIt scenes for robots {self._active_robots}."
        )

    def _make_scene_request(self):
        collision_object = CollisionObject()
        collision_object.header.frame_id = self._frame_id
        collision_object.id = self._object_id
        collision_object.operation = (
            CollisionObject.ADD if self._enabled else CollisionObject.REMOVE
        )

        if self._enabled:
            box = SolidPrimitive()
            box.type = SolidPrimitive.BOX
            box.dimensions = [self._size_x, self._thickness, self._size_z]
            collision_object.primitives.append(box)
            collision_object.primitive_poses.append(self._pose)

        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects.append(collision_object)
        request = ApplyPlanningScene.Request()
        request.scene = scene
        return request

    def _process_scene_updates(self):
        for robot_id, client in self._scene_clients.items():
            if robot_id in self._scene_applied:
                continue

            future = self._scene_futures.get(robot_id)
            if future is not None:
                if not future.done():
                    continue
                self._scene_futures.pop(robot_id, None)
                try:
                    response = future.result()
                except Exception as exc:
                    self.get_logger().error(
                        f"Robot {robot_id} Planning Scene update failed: {exc}"
                    )
                    continue
                if response is None or not response.success:
                    self.get_logger().error(
                        f"Robot {robot_id} rejected the collision wall update."
                    )
                    continue
                self._scene_applied.add(robot_id)
                self.get_logger().info(
                    f"Collision wall {'added' if self._enabled else 'removed'} "
                    f"from Robot {robot_id} Planning Scene."
                )
                continue

            if not client.service_is_ready():
                continue

            self._scene_futures[robot_id] = client.call_async(
                self._make_scene_request()
            )

        if len(self._scene_applied) == len(self._active_robots):
            self._scene_timer.cancel()
            self.get_logger().info(
                "Collision wall Planning Scene update completed for all active robots."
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
