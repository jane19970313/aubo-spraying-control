"""Shared read-only connection helpers for the AUBO ARCS RPC endpoint."""

import math
import os

from ..config import (
    AUBO_ARCS_HOST,
    AUBO_ARCS_PORT,
    AUBO_ARCS_USERNAME,
    AUBO_ARCS_ROBOT_NAME,
    AUBO_RPC_PASSWORD_ENV,
)


def connect_arcs():
    """Connect and authenticate to ARCS; return (rpc, robot, robot_state)."""
    password = os.environ.get(AUBO_RPC_PASSWORD_ENV, "")
    if not password:
        raise RuntimeError(
            f"Missing {AUBO_RPC_PASSWORD_ENV}. Set it in the shell before "
            "starting Operator Station; the password is never stored in config."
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

        result = rpc.connect(AUBO_ARCS_HOST, int(AUBO_ARCS_PORT))
        if result not in (None, 0):
            raise RuntimeError(f"ARCS RPC connect returned error code: {result}")

        rpc.login(AUBO_ARCS_USERNAME, password)
        robot_names = list(rpc.getRobotNames())
        if not robot_names:
            raise RuntimeError("ARCS returned an empty robot list.")

        if AUBO_ARCS_ROBOT_NAME not in robot_names:
            raise RuntimeError(
                f"ARCS robot '{AUBO_ARCS_ROBOT_NAME}' not found. "
                f"Available robots: {', '.join(robot_names)}"
            )

        robot = rpc.getRobotInterface(AUBO_ARCS_ROBOT_NAME)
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
