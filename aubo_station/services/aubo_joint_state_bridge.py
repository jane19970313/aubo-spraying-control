"""Publish measured ARCS joint positions to the shared ROS 2 joint_states topic."""

import threading

from PySide6.QtCore import QThread, Signal

from ..config import ACTIVE_ROBOTS, AUBO_REAL_ROBOT_NUMBER
from .aubo_sdk_connection import connect_arcs, read_joint_state


JOINT_SUFFIXES = (
    "shoulder_joint",
    "upperArm_joint",
    "foreArm_joint",
    "wrist1_joint",
    "wrist2_joint",
    "wrist3_joint",
)


class AuboJointStateBridge(QThread):
    """Read-only ARCS bridge; publishes no power, brake, or motion commands."""

    connection_changed = Signal(bool, str)
    error_occurred = Signal(str)

    def __init__(self, parent=None, poll_interval_s=0.1):
        super().__init__(parent)
        self.poll_interval_s = max(0.05, float(poll_interval_s))
        self._stop_event = threading.Event()

    def stop(self):
        self._stop_event.set()

    def shutdown(self):
        self.stop()
        self.wait(5000)

    def run(self):
        import rclpy
        from rclpy.context import Context
        from sensor_msgs.msg import JointState

        context = Context()
        node = None
        rpc = None
        try:
            rclpy.init(context=context)
            node = rclpy.create_node(
                "aubo_arcs_joint_state_bridge",
                context=context,
            )
            publisher = node.create_publisher(JointState, "/joint_states", 10)

            all_names = [
                f"robot{robot}_{suffix}"
                for robot in ACTIVE_ROBOTS
                for suffix in JOINT_SUFFIXES
            ]
            self_positions = {
                robot: [0.0] * 6 for robot in ACTIVE_ROBOTS
            }
            self_speeds = {
                robot: [0.0] * 6 for robot in ACTIVE_ROBOTS
            }

            while not self._stop_event.is_set():
                rpc = None
                try:
                    rpc, _, state = connect_arcs()
                    self.connection_changed.emit(
                        True,
                        f"ARCS connected: {AUBO_REAL_ROBOT_NUMBER} <- measured "
                        "joint states",
                    )
                    failures = 0

                    while not self._stop_event.is_set():
                        try:
                            positions, speeds = read_joint_state(state)
                            self_positions[AUBO_REAL_ROBOT_NUMBER] = positions
                            self_speeds[AUBO_REAL_ROBOT_NUMBER] = speeds

                            message = JointState()
                            message.header.stamp = node.get_clock().now().to_msg()
                            message.name = list(all_names)
                            message.position = [
                                value
                                for robot in ACTIVE_ROBOTS
                                for value in self_positions[robot]
                            ]
                            message.velocity = [
                                value
                                for robot in ACTIVE_ROBOTS
                                for value in self_speeds[robot]
                            ]
                            publisher.publish(message)
                            failures = 0
                        except Exception as exc:
                            failures += 1
                            self.error_occurred.emit(
                                f"ARCS state read failed ({failures}/3): "
                                f"{type(exc).__name__}: {exc}"
                            )
                            if failures >= 3:
                                raise RuntimeError(
                                    "Three consecutive ARCS state reads failed."
                                ) from exc

                        self._stop_event.wait(self.poll_interval_s)

                except Exception as exc:
                    self.connection_changed.emit(
                        False, f"ARCS disconnected: {type(exc).__name__}: {exc}"
                    )
                    if not self._stop_event.is_set():
                        self.error_occurred.emit(str(exc))
                        self._stop_event.wait(2.0)
                finally:
                    if rpc is not None:
                        try:
                            rpc.disconnect()
                        except Exception:
                            pass
                    rpc = None
        finally:
            if node is not None:
                node.destroy_node()
            if rclpy.ok(context=context):
                rclpy.shutdown(context=context)
