"""Legacy actual TCP path logic adapted as an in-process HMI component.

The manager supplies measured TCP positions from its existing TF listener.
This class only records the read-only trace and builds its RViz marker; it
does not create another ROS node or subscribe to a second joint-state stream.
"""

import math


class ActualTcpPathVisualizer:
    """Accumulate measured TCP positions and maintain one marker per robot."""

    SAMPLE_DISTANCE_METERS = 0.0005
    MAX_PATH_POINTS = 20000
    PATH_COLOR = (0.0, 0.88, 0.08)
    PATH_WIDTH = 0.006

    def __init__(self, marker_type, point_type, robot_frames, robot_ids):
        self._marker_type = marker_type
        self._point_type = point_type
        self._robot_frames = robot_frames
        self._robot_ids = tuple(robot_ids)
        self._points = {robot: [] for robot in self._robot_ids}
        self._markers = {}

    def reset(self, robot_ids=None):
        """Clear selected traces without disturbing other visualization markers."""
        robots = self._robot_ids if robot_ids is None else tuple(robot_ids)
        for robot in robots:
            self._points.setdefault(robot, []).clear()
            marker = self._markers.get(robot)
            if marker is not None:
                marker.points.clear()

    def create_marker(self, robot):
        marker = self._marker_type()
        marker.header.frame_id = self._robot_frames[robot]
        marker.ns = f"operator_station_robot{robot}_actual_tcp_path"
        marker.id = 0
        marker.type = self._marker_type.LINE_STRIP
        marker.action = self._marker_type.ADD
        marker.scale.x = self.PATH_WIDTH
        (
            marker.color.r,
            marker.color.g,
            marker.color.b,
        ) = self.PATH_COLOR
        marker.color.a = 1.0
        self._markers[robot] = marker
        self._points.setdefault(robot, [])
        return marker

    def append(self, robot, position):
        """Append a point only after the legacy minimum-distance threshold."""
        xyz = tuple(float(value) for value in position)
        if len(xyz) != 3 or not all(math.isfinite(value) for value in xyz):
            return False

        points = self._points.setdefault(robot, [])
        if points:
            previous = points[-1]
            distance = math.sqrt(sum(
                (xyz[index] - previous[index]) ** 2 for index in range(3)
            ))
            if distance < self.SAMPLE_DISTANCE_METERS:
                return False

        marker = self._markers.get(robot)
        if marker is None:
            marker = self.create_marker(robot)

        points.append(xyz)
        point = self._point_type()
        point.x, point.y, point.z = xyz
        marker.points.append(point)

        if len(points) > self.MAX_PATH_POINTS:
            del points[0]
            del marker.points[0]
        return True
