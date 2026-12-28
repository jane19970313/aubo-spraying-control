"""Legacy paint collision visualizer logic adapted for Operator Station RViz.

This module keeps only the original product/CSV Marker construction. MoveIt
PlanningScene collision registration and the standalone ROS node are
intentionally excluded; TrajectoryVisualizationManager owns publication.
"""

import math


class PaintCollisionVisualizer:
    """Build the product and planned-path markers used by the HMI."""

    PATH_COLORS = (
        (1.0, 0.15, 0.10),
        (0.10, 0.80, 1.00),
        (0.20, 1.00, 0.25),
        (1.00, 0.70, 0.10),
        (0.80, 0.20, 1.00),
    )
    PRODUCT_COLOR = (0.65, 0.68, 0.72)
    WAYPOINT_COLOR = (0.0, 1.0, 0.0)
    ARROW_CORRECTION = (
        0.0,
        -math.sin(math.pi / 4.0),
        0.0,
        math.cos(math.pi / 4.0),
    )

    def __init__(
        self,
        marker_type,
        point_type,
        robot_frames,
        product_tf_frame,
        mesh_scale=0.001,
    ):
        self._marker_type = marker_type
        self._point_type = point_type
        self._robot_frames = robot_frames
        self._product_tf_frame = product_tf_frame
        self._mesh_scale = float(mesh_scale)

    def create_product_marker(self, mesh_path):
        """Create the STL marker attached to the moving product TF frame."""
        marker = self._marker_type()
        marker.header.frame_id = self._product_tf_frame
        marker.frame_locked = True
        marker.ns = "operator_station_product"
        marker.id = 0
        marker.type = self._marker_type.MESH_RESOURCE
        marker.action = self._marker_type.ADD
        marker.mesh_resource = mesh_path.as_uri()
        marker.mesh_use_embedded_materials = False
        marker.pose.orientation.w = 1.0
        marker.scale.x = self._mesh_scale
        marker.scale.y = self._mesh_scale
        marker.scale.z = self._mesh_scale
        (
            marker.color.r,
            marker.color.g,
            marker.color.b,
        ) = self.PRODUCT_COLOR
        marker.color.a = 1.0
        return marker

    def create_trajectory_markers(self, robot, points):
        """Recreate legacy grouped paths, waypoint dots, and sparse TCP arrows."""
        frame_id = self._robot_frames[robot]
        grouped = {}
        for item in points:
            grouped.setdefault(item["group_id"], []).append(item)

        markers = []
        for group_index, (group_id, group_points) in enumerate(grouped.items()):
            color = self.PATH_COLORS[group_index % len(self.PATH_COLORS)]
            namespace = f"operator_station_robot{robot}_{group_id}"

            line = self._marker_type()
            line.header.frame_id = frame_id
            line.ns = f"paint_path_{namespace}"
            line.id = group_index
            line.type = self._marker_type.LINE_STRIP
            line.action = self._marker_type.ADD
            line.scale.x = 0.002
            line.color.r, line.color.g, line.color.b = color
            line.color.a = 1.0

            waypoints = self._marker_type()
            waypoints.header.frame_id = frame_id
            waypoints.ns = f"paint_waypoints_{namespace}"
            waypoints.id = group_index
            waypoints.type = self._marker_type.SPHERE_LIST
            waypoints.action = self._marker_type.ADD
            waypoints.scale.x = 0.006
            waypoints.scale.y = 0.006
            waypoints.scale.z = 0.006
            (
                waypoints.color.r,
                waypoints.color.g,
                waypoints.color.b,
            ) = self.WAYPOINT_COLOR
            waypoints.color.a = 1.0

            for item in group_points:
                position = item["position"]
                line_point = self._point_type()
                line_point.x, line_point.y, line_point.z = position
                line.points.append(line_point)

                waypoint = self._point_type()
                waypoint.x, waypoint.y, waypoint.z = position
                waypoints.points.append(waypoint)

            markers.extend((line, waypoints))

            arrow_step = max(1, len(group_points) // 30)
            for point_index in range(0, len(group_points), arrow_step):
                item = group_points[point_index]
                orientation = self._multiply_quaternions(
                    item["orientation"], self.ARROW_CORRECTION
                )
                arrow = self._marker_type()
                arrow.header.frame_id = frame_id
                arrow.ns = f"tcp_orientation_{namespace}"
                arrow.id = point_index
                arrow.type = self._marker_type.ARROW
                arrow.action = self._marker_type.ADD
                arrow.pose.position.x, arrow.pose.position.y, arrow.pose.position.z = (
                    item["position"]
                )
                (
                    arrow.pose.orientation.x,
                    arrow.pose.orientation.y,
                    arrow.pose.orientation.z,
                    arrow.pose.orientation.w,
                ) = orientation
                arrow.scale.x = 0.025
                arrow.scale.y = 0.0025
                arrow.scale.z = 0.0025
                arrow.color.r, arrow.color.g, arrow.color.b = color
                arrow.color.a = 1.0
                markers.append(arrow)

        return markers

    @staticmethod
    def _multiply_quaternions(first, second):
        ax, ay, az, aw = first
        bx, by, bz, bw = second
        result = (
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz,
        )
        norm = math.sqrt(sum(value * value for value in result))
        if norm <= 1e-12:
            return (0.0, 0.0, 0.0, 1.0)
        return tuple(value / norm for value in result)
