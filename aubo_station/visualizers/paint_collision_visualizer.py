"""Legacy paint collision visualizer logic adapted for Operator Station RViz.

This module keeps only the original product/CSV Marker construction. MoveIt
PlanningScene collision registration and the standalone ROS node are
intentionally excluded; TrajectoryVisualizationManager owns publication.
"""



class PaintCollisionVisualizer:
    """Build the product and planned-path markers used by the HMI."""

    PATH_COLOR = (0.72, 0.73, 0.75)
    PATH_ALPHA = 0.20
    PRODUCT_COLOR = (0.65, 0.68, 0.72)
    WAYPOINT_COLOR = (0.58, 0.60, 0.63)
    WAYPOINT_ALPHA = 0.18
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
        """Recreate the legacy grouped paths and waypoint dots."""
        frame_id = self._robot_frames[robot]
        grouped = {}
        for item in points:
            grouped.setdefault(item["group_id"], []).append(item)

        markers = []
        for group_index, (group_id, group_points) in enumerate(grouped.items()):
            namespace = f"operator_station_robot{robot}_{group_id}"

            line = self._marker_type()
            line.header.frame_id = frame_id
            line.ns = f"paint_path_{namespace}"
            line.id = group_index
            line.type = self._marker_type.LINE_STRIP
            line.action = self._marker_type.ADD
            line.scale.x = 0.002
            line.color.r, line.color.g, line.color.b = self.PATH_COLOR
            line.color.a = self.PATH_ALPHA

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
            waypoints.color.a = self.WAYPOINT_ALPHA

            for item in group_points:
                position = item["position"]
                line_point = self._point_type()
                line_point.x, line_point.y, line_point.z = position
                line.points.append(line_point)

                waypoint = self._point_type()
                waypoint.x, waypoint.y, waypoint.z = position
                waypoints.points.append(waypoint)

            markers.extend((line, waypoints))


        return markers

