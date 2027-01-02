"""Global Operator Station painting-cell configuration."""

from pathlib import Path

OPERATOR_STATION_DIR = Path(__file__).resolve().parent
LOG_DIRECTORY = OPERATOR_STATION_DIR / "logs"

LOG_FILENAMES = {
    "robot1_painting": "robot1_painting.log",
    "robot2_painting": "robot2_painting.log",
    "robot3_painting": "robot3_painting.log",
    "robot1_home": "robot1_home.log",
    "robot2_home": "robot2_home.log",
    "robot3_home": "robot3_home.log",
    "real": "real.log",
    "aubo_viewer": "aubo_viewer.log",
    "simulation": "simulation.log",
    "robot1_fk_solver": "robot1_fk_solver.log",
    "robot2_fk_solver": "robot2_fk_solver.log",
    "robot3_fk_solver": "robot3_fk_solver.log",
    "work_orchestrator": "work_orchestrator.log",
    "hmi_diagnostics": "hmi_diagnostics.log",
    "megapose_camera": "megapose_camera.log",
    "production_summary": "production_summary.log",
}

ROBOT_PAINTING_LOG_KEYS = {
    1: "robot1_painting",
    2: "robot2_painting",
    3: "robot3_painting",
}
ROBOT_HOME_LOG_KEYS = {
    1: "robot1_home",
    2: "robot2_home",
    3: "robot3_home",
}

# Robots listed here are the only robots connected and displayed as physical robots.
ACTIVE_ROBOTS = (1, 2, 3)

# Each HMI robot has an independent ARCS RPC endpoint and ARCS robot interface.
# Use the same host for robots managed by one ARCS instance, or different hosts
# when each controller has its own ARCS instance.
AUBO_ARCS_SETTING = {
    1: {
        "host": "172.18.0.3",
        "port": 30004,
        "username": "aubo",
        "password": "ajau",
        "robot_name": "rob1",
    },
    2: {
        "host": "172.18.0.4",
        "port": 30004,
        "username": "aubo",
        "password": "ajau",
        "robot_name": "rob2",
    },
    3: {
        "host": "172.18.0.2",
        "port": 30004,
        "username": "aubo",
        "password": "ajau",
        "robot_name": "rob3",
    },
}

# Keep fake joint-state publication opt-in; real mode uses measured ARCS positions.
AUBO_USE_FAKE_JOINT_STATES = False

# World installation pose for each robot: ((x, y, z) in meters,
# (roll, pitch, yaw) in degrees). These are the established cell defaults.
ROBOT_BASE_POSES = {
    1: ((0.9400, 0.6400, 0.8000), (0.0, 0.0, 0.0)),
    2: ((0.3950, -0.5000, 0.5000), (0.0, 0.0, 180.0)),
    3: ((1.7000, -0.5500, 0.8000), (0.0, 0.0, 180.0)),
}

# Robot model file (without extension) and model-specific tool/root frames.
ROBOT_MODELS = {
    1: "aubo_i5",
    2: "aubo_i5",
    3: "aubo_i5",
}
ROBOT_ROOT_LINKS = {
    1: "world",
    2: "world",
    3: "world",
}
ROBOT_TOOL_PARENT_LINKS = {
    1: "wrist3_Link",
    2: "wrist3_Link",
    3: "wrist3_Link",
}

# Actual TCP speed sampling and display update frequency.
PAINTING_SPEED_UPDATE_HZ = 2.0

ROBOT_START_X = {
    1: 0.490,
    2: 0.212,
    3: 1.883,
}

PRODUCT_INFEED_X = -0.3
MEGAPOSE_ENTRY_X = PRODUCT_INFEED_X
CONVEYOR_MAX_X = 10.1

# Collision objects added to the shared MoveIt Planning Scene.
# Coordinates and dimensions are in meters in the world frame.
# Edit these values to move or resize the wall without changing the ROS node.
COLLISION_WALL = {
    "enabled": True,
    "name": "collision_wall_y_075",
    "frame_id": "world",
    "x_min": -0.5,
    "x_max": 5.1,
    "y_center": 0.80,
    "z_min": 0.0,
    "z_max": 2.2,
    "thickness": 0.05,
}

# TF frame IDs are prefixed directly in the shared multi-robot cell Xacro.
# Trajectory markers and TCP measurements use each robot's base frame and spray TCP.
ROBOT_FRAMES = {
    1: "robot1_base_link",
    2: "robot2_base_link",
    3: "robot3_base_link",
}
ROBOT_TCP_FRAMES = {
    1: "robot1_spray_nozzle_tcp",
    2: "robot2_spray_nozzle_tcp",
    3: "robot3_spray_nozzle_tcp",
}
ROBOT_TOPICS = {
    1: "/robot1/paint_visualization",
    2: "/robot2/paint_visualization",
    3: "/robot3/paint_visualization",
}

INITIAL_PRODUCT_POSITION = (PRODUCT_INFEED_X, 0.005, 1.200)
INITIAL_PRODUCT_RPY = (126.2, 17.0, 107.0)

ROBOT_CONTROL_SCRIPTS = {
    1: "aubo_robot_1_tcp_json_path_track.py",
    2: "aubo_robot_2_tcp_json_path_track.py",
    3: "aubo_robot_3_tcp_json_path_track.py",
}

# Robot-specific HOME scripts used by the RESET workflow.
ROBOT_RESET_SCRIPTS = {
    1: "aubo_robot_1_back_home.py",
    2: "aubo_robot_2_back_home.py",
    3: "aubo_robot_3_back_home.py",
}

# Hook-axis correction outside this absolute limit is shown as an operator warning.
HOOK_CORRECTION_LIMIT_DEG = 12.0

# Admin access password. Keep this in one configuration location.
ADMIN_PASSWORD = "JINCAI"

# 1: retain the synthetic MegaPose input; 0: use the live RealSense MegaPose process.
USE_FAKE_MEGAPOSE = 1

# ============================================================
# AUBO ROBOT STATUS INDICATOR CONFIGURATION
# Main screen: lamp only. Analysis screen: configured description.
# ============================================================

ROBOT_STATUS_COLORS = {
    "BLUE": "#168BFF",
    "GREEN": "#00E676",
    "ORANGE": "#FF8700",
    "YELLOW": "#FFD600",
    "RED": "#FF1744",
    "GRAY": "#9AA4AE",
}

ROBOT_STATUS_SLOW_BLINK_HZ = 1.0
ROBOT_STATUS_FAST_BLINK_HZ = 5.0

# Live AUBO telemetry polling frequencies.
AUBO_JOINT_STATE_UPDATE_HZ = 10.0
AUBO_JOINT_TEMPERATURE_UPDATE_HZ = 0.2

# Analysis display thresholds (operator indication; not manufacturer safety limits).
AUBO_JOINT_LIMIT_WARNING_MARGIN_DEG = 10.0
AUBO_JOINT_LIMIT_DANGER_MARGIN_DEG = 5.0
AUBO_JOINT_TEMPERATURE_WARNING_C = 60.0
AUBO_JOINT_TEMPERATURE_DANGER_C = 65.0

ROBOT_STATUS_MOTION_SPEED_THRESHOLD_RAD_S = 0.01

ROBOT_STATUS_DISPLAY_MODES = {
    "STEADY": "steady",
    "SLOW_BLINK": "slow_blink",
    "FAST_BLINK": "fast_blink",
}

ROBOT_STATUS_TEXTS = {
    "INITIALIZING": "Initializing",
    "POWERING_ON": "Powering on",
    "CONNECTED_IDLE": "Connected · Idle",
    "MOVING": "Moving",
    "PROTECTIVE_STOP": "Protective stop",
    "SAFEGUARD_STOP": "Safeguard stop",
    "VIOLATION": "Safety violation",
    "RECOVERY": "Recovery",
    "PAUSED": "Paused",
    "RESETTING": "Resetting",
    "EMERGENCY_STOP": "Emergency stop",
    "FAULT": "Fault",
    "COLLISION": "Collision",
    "CONTROLLER_ERROR": "Controller error",
    "POWER_OFF": "Robot power off",
    "DISCONNECTED": "Disconnected",
    "UNDEFINED": "Undefined",
    "STATUS_UNKNOWN": "Status unknown",
}

# Each status maps to one palette color and one display mode.
ROBOT_STATUS_DEFINITIONS = {
    "INITIALIZING": ("BLUE", "SLOW_BLINK"),
    "POWERING_ON": ("BLUE", "SLOW_BLINK"),
    "CONNECTED_IDLE": ("GREEN", "STEADY"),
    "MOVING": ("GREEN", "SLOW_BLINK"),
    "PROTECTIVE_STOP": ("ORANGE", "FAST_BLINK"),
    "SAFEGUARD_STOP": ("ORANGE", "FAST_BLINK"),
    "VIOLATION": ("ORANGE", "FAST_BLINK"),
    "RECOVERY": ("ORANGE", "FAST_BLINK"),
    "PAUSED": ("YELLOW", "STEADY"),
    "RESETTING": ("YELLOW", "SLOW_BLINK"),
    "EMERGENCY_STOP": ("RED", "FAST_BLINK"),
    "FAULT": ("RED", "FAST_BLINK"),
    "COLLISION": ("RED", "FAST_BLINK"),
    "CONTROLLER_ERROR": ("RED", "FAST_BLINK"),
    "POWER_OFF": ("GRAY", "SLOW_BLINK"),
    "DISCONNECTED": ("GRAY", "STEADY"),
    "UNDEFINED": ("GRAY", "SLOW_BLINK"),
    "STATUS_UNKNOWN": ("GRAY", "SLOW_BLINK"),
}
