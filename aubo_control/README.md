# AUBO Control

This directory contains the AUBO robot motion-control layer: reusable planning
logic, robot-specific motion scripts, and standalone tests. It is designed to
run from the ROS 2 workspace at `~/aubo_ws`.

## Directory structure

```text
~/aubo_ws/aubo_control/
├── README.md
├── modules/
│   ├── __init__.py
│   └── moveit_joint_motion.py
├── scripts/
│   ├── aubo_robot_1_back_home.py
│   ├── aubo_robot_2_back_home.py
│   ├── aubo_robot_3_back_home.py
│   ├── aubo_robot_1_tcp_json_path.py
│   ├── aubo_robot_1_tcp_json_path_track.py
│   ├── aubo_robot_2_tcp_json_path_track.py
│   └── aubo_robot_3_tcp_json_path_track.py
└── tests/
    ├── test_moveit_initial_approach.py
    └── test_moveit_home_approach.py
```

## Modules

### `modules/moveit_joint_motion.py`

Shared MoveIt joint-space planning and trajectory preparation for all AUBO
robots.

Main responsibilities:

- Builds a MoveGroup goal for the selected robot's planning group
  (`robotN_arm`) and action endpoint (`/robotN/move_action`).
- Uses `RRTConnectkConfigDefault`, 5 planning attempts, and velocity and
  acceleration scaling factors of 0.5.
- Allows 5 seconds for the first planning request. If it fails, it retries
  once with the same planner and request settings, allowing 10 seconds.
- Validates the returned six-joint trajectory, joint ordering, timestamps,
  and agreement between the planned start state and the measured start state.
- Resamples the time-parameterized trajectory at approximately 40 ms intervals
  for the ARCS `trackJoint()` interface.
- Does not connect to ARCS and does not execute robot motion.

### `modules/__init__.py`

Exports the shared planning functions and constants so tests and other control
code can import them from `aubo_control.modules`.

## Robot scripts

The scripts are selected/configured by the Operator Station through
`aubo_station/config.py`. Robot-specific scripts are kept separate because
each controller connection and robot interface is configured independently.

### HOME scripts

| File | Purpose |
|---|---|
| `scripts/aubo_robot_1_back_home.py` | Return Robot 1 to its HOME joint position |
| `scripts/aubo_robot_2_back_home.py` | Return Robot 2 to its HOME joint position |
| `scripts/aubo_robot_3_back_home.py` | Return Robot 3 to its HOME joint position |

### Painting-path scripts

| File | Purpose |
|---|---|
| `scripts/aubo_robot_1_tcp_json_path.py` | Robot 1 TCP path execution using the JSON path script |
| `scripts/aubo_robot_1_tcp_json_path_track.py` | Robot 1 TCP path execution using the trackJoint path |
| `scripts/aubo_robot_2_tcp_json_path_track.py` | Robot 2 TCP path execution using the trackJoint path |
| `scripts/aubo_robot_3_tcp_json_path_track.py` | Robot 3 TCP path execution using the trackJoint path |

The painting scripts consume the configured trajectory inputs and use the
robot-specific ARCS connection settings from `aubo_station/config.py`.
The HOME scripts are also referenced by the Operator Station RESET workflow.
The two MoveIt tests documented below are standalone diagnostic/test programs;
they are not the Operator Station's painting or RESET entry points.

## MoveIt tests

Both tests use the shared functions in
`modules/moveit_joint_motion.py`. They connect to the configured ARCS
controller to read the selected robot's measured joint state and check its
readiness, then request a plan from that robot's namespaced MoveGroup server.
The selected robot must be included in `ACTIVE_ROBOTS`.

### Prerequisites

1. Build the ROS packages and source the workspace.
2. Start the multi-robot cell launch in a separate terminal so the robot
   descriptions, joint states, Planning Scenes, and MoveGroup action servers
   are available.
3. Make sure the selected ARCS controller is reachable and the robot reports
   Running mode, Normal safety mode, power ON, steady state, no collision,
   within safety limits, and empty motion queues.
4. For planning, ensure the measured joint states for all robots in
   `ACTIVE_ROBOTS` are available on `/joint_states`.

Open a terminal and prepare the environment:

```bash
cd ~/aubo_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
```

Keep the cell launch running in another terminal.

### 1. Initial approach to the first JSON joint waypoint

File: `~/aubo_ws/aubo_control/tests/test_moveit_initial_approach.py`

This test reads the first group's first six-joint waypoint from a
`.joints.json` file. Joint values are interpreted in radians.

PLAN ONLY (default):

```bash
cd ~/aubo_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

python3 aubo_control/tests/test_moveit_initial_approach.py \
  --robot-id 1 \
  --json /absolute/path/to/trajectory.joints.json
```

Change `--robot-id` to `2` or `3` for another robot in
`ACTIVE_ROBOTS`. Supply the full path to the trajectory JSON file. The
script reports the measured ARCS starting joints, JSON target, planning
result, trajectory duration, resampled target count, and sampling interval.
PLAN ONLY sends no robot motion command.

### 2. Move to HOME (all six joints at zero radians)

File: `~/aubo_ws/aubo_control/tests/test_moveit_home_approach.py`

PLAN ONLY (default):

```bash
cd ~/aubo_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

python3 aubo_control/tests/test_moveit_home_approach.py --robot-id 1
```

Change `--robot-id` to select another active robot. If the measured
configuration is already within the HOME tolerance, the script reports that
the robot is already at HOME.

### Planning behavior

Both tests use the following shared settings:

| Setting | Value |
|---|---:|
| Planner | `RRTConnectkConfigDefault` |
| Planning attempts | 5 |
| First planning time limit | 5 s |
| Retry planning time limit | 10 s |
| Velocity scaling | 0.5 |
| Acceleration scaling | 0.5 |
| ARCS trackJoint resampling interval | approximately 40 ms |

If the first request fails, the same robot group, planner, start state, and
target are requested once more with the 10-second planning limit. If the
second request also fails, the test exits with an error. There is no
`moveJoint()` fallback.

### Physical execution — explicit opt-in

Both scripts default to PLAN ONLY. Adding `--execute` changes the behavior:
after planning, the script checks the robot state and verifies that the
measured starting position has not drifted beyond the allowed tolerance.
It then streams the planned trajectory through ARCS `trackJoint()` and waits
for the target joint position to settle.

**The `--execute` option sends real motion commands to the physical robot.**
Use it only after confirming the work area is clear, the robot is in a safe
state, and execution is explicitly authorized.

Initial approach:

```bash
cd ~/aubo_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

python3 aubo_control/tests/test_moveit_initial_approach.py \
  --robot-id 1 \
  --json /absolute/path/to/trajectory.joints.json \
  --execute
```

HOME:

```bash
cd ~/aubo_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

python3 aubo_control/tests/test_moveit_home_approach.py \
  --robot-id 1 \
  --execute
```

Replace the robot ID as needed. Do not add `--execute` when the intention
is only to validate MoveIt planning.

## Related configuration

The control scripts read robot and controller settings from
`aubo_station/config.py`, especially:

- `ACTIVE_ROBOTS`: which robot IDs are enabled.
- `AUBO_ARCS_SETTING`: ARCS host, port, login and robot name per robot.
- `ROBOT_CONTROL_SCRIPTS`: painting-path script mapping.
- `ROBOT_RESET_SCRIPTS`: HOME script mapping.

Controller credentials are configuration secrets; do not publish real
passwords in a public repository.
