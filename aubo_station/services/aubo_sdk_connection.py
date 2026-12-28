"""Shared read-only connection helpers for AUBO ARCS RPC endpoints."""

import math


def connect_arcs(setting):
    """Connect and authenticate to one configured ARCS robot."""
    host = str(setting.get("host", "")).strip()
    port = int(setting.get("port", 0))
    username = str(setting.get("username", "")).strip()
    password = str(setting.get("password", ""))
    robot_name = str(setting.get("robot_name", "")).strip()

    missing = [
        key for key, value in (
            ("host", host),
            ("port", port),
            ("username", username),
            ("password", password),
            ("robot_name", robot_name),
        )
        if not value
    ]
    if missing:
        raise RuntimeError(
            "ARCS settings are incomplete: " + ", ".join(missing)
        )

    try:
        import pyaubo_sdk
    except ImportError as exc:
        raise RuntimeError(
            "pyaubo_sdk is not installed in the Operator Station Python environment."
        ) from exc

    rpc = pyaubo_sdk.RpcClient()
    try:
        if hasattr(rpc, "setRequestTimeout"):
            rpc.setRequestTimeout(3000)

        result = rpc.connect(host, port)
        if result not in (None, 0):
            raise RuntimeError(f"ARCS RPC connect returned error code: {result}")

        rpc.login(username, password)
        robot_names = list(rpc.getRobotNames())
        if robot_name not in robot_names:
            raise RuntimeError(
                f"ARCS robot '{robot_name}' not found at {host}:{port}. "
                f"Available robots: {', '.join(robot_names)}"
            )

        robot = rpc.getRobotInterface(robot_name)
        state = robot.getRobotState()
        read_joint_state(state)
        return rpc, robot, state
    except Exception:
        try:
            rpc.disconnect()
        except Exception:
            pass
        raise


def read_joint_state(state):
    """Read and validate the six measured joint positions and speeds."""
    positions = [float(value) for value in state.getJointPositions()]
    if len(positions) != 6:
        raise RuntimeError(
            f"Expected six measured joint positions, received {len(positions)}."
        )
    if not all(math.isfinite(value) for value in positions):
        raise RuntimeError("Measured joint positions contain non-finite values.")

    try:
        speeds = [float(value) for value in state.getJointSpeeds()]
    except Exception:
        speeds = []
    if len(speeds) != 6 or not all(math.isfinite(value) for value in speeds):
        speeds = [0.0] * 6

    return positions, speeds
