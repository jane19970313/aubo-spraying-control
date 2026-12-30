# AUBO Spraying Control

ROS 2 Humble-based visualization, MoveIt planning, and operator-station project
for an **AUBO i5 (Auboi5-FB) multi-robot painting cell**. The project uses
MoveIt for collision-aware path planning and the AUBO ARCS SDK for robot motion
execution.

## Architecture and motion responsibility

- **Robot model and cell:** `aubo_description` contains the AUBO i5 URDF/Xacro,
  spray tool, installation stands, SRDF, and multi-robot cell launch.
- **Planning:** one independent MoveGroup process is launched for each robot
  in `ACTIVE_ROBOTS`. The action endpoints are
  `/robot1/move_action`, `/robot2/move_action`, and
  `/robot3/move_action`; each plans only for its own `robotN_arm` group.
- **Execution:** MoveIt trajectory execution is disabled. The ARCS SDK
  `trackJoint()` interface is the motion executor for the planned, resampled
  joint path.
- **State feedback:** the ARCS joint-state bridge publishes measured, prefixed
  joint states on `/joint_states` for MoveIt and RViz.
- **Planning scene:** the collision-wall node adds the configured wall to each
  active robot's PlanningScene and publishes a MarkerArray for RViz.
- **Operator Station:** `aubo_station` contains the HMI, configuration,
  visualization integration, and supporting services.

**Important:** a test in PLAN ONLY mode does not command robot motion, but it
still connects to ARCS and reads the selected physical robot's state. The
optional `--execute` flag sends motion commands through ARCS. Do not use it
unless the cell is clear, the robot is in a safe state, and execution has been
deliberately authorized.

## Repository layout

```text
aubo-spraying-control/
├── aubo_description/
│   ├── launch/
│   │   ├── aubo_viewer.launch.py
│   │   └── aubo_cell.launch.py
│   ├── config/                       # MoveIt kinematics, joint limits, OMPL
│   ├── urdf/
│   │   ├── aubo_i5.urdf
│   │   └── xacro/inc/                # Single-robot and multi-robot cell models
│   ├── meshes/
│   │   └── bottom_frame/             # robot1/2/3 installation stands
│   ├── rviz/
│   └── src/                          # Native Qt/RViz RenderPanel host
├── aubo_control/
│   ├── modules/
│   │   └── moveit_joint_motion.py    # Shared MoveIt planning/resampling logic
│   └── tests/
│       ├── test_moveit_initial_approach.py
│       └── test_moveit_home_approach.py
└── aubo_station/
    ├── config.py                     # ACTIVE_ROBOTS, ARCS, cell and wall config
    ├── main.py / app.py / window.py
    ├── pages/                        # Admin and analysis pages
    ├── widgets/
    ├── services/
    ├── startup/
    ├── assets/
    └── README.md                     # Operator Station details
```

## Requirements

- Ubuntu 22.04
- ROS 2 Humble
- Python 3.10
- MoveIt 2 for ROS 2 Humble, including the OMPL planner
- AUBO ARCS SDK and its Python binding (`pyaubo_sdk`)
- A reachable ARCS controller for the robot selected by a test
- X11 desktop, `xdotool`, and `xwininfo` for native RViz window embedding

The ARCS SDK and controller are required by the two MoveIt test scripts even
when running in PLAN ONLY mode, because they obtain the actual starting joint
positions and check robot readiness.

## Configuration

The main cell configuration is `aubo_station/config.py`.

- `ACTIVE_ROBOTS`: robot IDs included in the cell and planning setup, e.g.
  `(1, 2, 3)` or `(1, 3)`.
- `AUBO_ARCS_SETTING`: per-robot ARCS host, port, login, and ARCS robot name.
  Keep controller credentials private; do not commit real passwords to a
  public repository.
- `ROBOT_BASE_POSES`: each robot's world installation pose. Position is in
  metres; roll, pitch, and yaw are in degrees.
- `COLLISION_WALL`: enables and positions the planning-scene wall. Its
  coordinates and dimensions are in metres in the `world` frame.
- `ROBOT_MODELS`, `ROBOT_ROOT_LINKS`, and
  `ROBOT_TOOL_PARENT_LINKS`: robot model and tool mounting configuration.

The cell Xacro uses the installation stand meshes
`robot1_bottom.STL`, `robot2_bottom.STL`, and `robot3_bottom.STL`.
The meshes are authored in millimetres and scaled in the URDF.

## Build the ROS package

The commands below assume this repository is at
`~/aubo_ws/src/aubo-spraying-control`:

```bash
cd ~/aubo_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select aubo_description --symlink-install
source install/setup.bash
```

Rebuild `aubo_description` after changing launch files, Xacro/URDF/SRDF,
MoveIt configuration, C++ RViz host code, or robot meshes.

## Launch the cell and MoveIt planning servers

Start the multi-robot cell in a terminal:

```bash
cd ~/aubo_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch aubo_description aubo_cell.launch.py
```

The launch reads `ACTIVE_ROBOTS` and the cell configuration from
`aubo_station/config.py`. It starts the robot description and state
visualization, one namespaced MoveGroup per active robot, the collision-wall
PlanningScene updater, and the RViz RenderPanel host.

Check that the expected action servers are available:

```bash
ros2 action list | grep move_action
```

For all three active robots, the expected endpoints are:

```text
/robot1/move_action
/robot2/move_action
/robot3/move_action
```

The collision-wall MarkerArray topic is
`/collision_wall/marker_array`.

### Single-robot viewer

The independent single-robot viewer remains available:

```bash
cd ~/aubo_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch aubo_description aubo_viewer.launch.py
```

## MoveIt test scripts

Run these scripts from the repository root in a **second terminal**, after
sourcing ROS and starting the cell launch. The selected robot must be included
in `ACTIVE_ROBOTS`. The ARCS controller must be reachable and the robot must
satisfy the script's readiness checks.

```bash
cd ~/aubo_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
cd src/aubo-spraying-control
```

Both scripts use the shared planner in
`aubo_control/modules/moveit_joint_motion.py`:

- Robot-specific planning group: `robotN_arm`.
- Robot-specific MoveGroup action: `/robotN/move_action`.
- Planner: `RRTConnectkConfigDefault`, 5 planning attempts.
- Planning limit: first 5 seconds; if planning fails, retry once with the
  same settings and a 10-second planning limit.
- Velocity and acceleration scaling: 0.5.
- The resulting time-parameterized path is resampled at approximately 40 ms
  intervals for ARCS `trackJoint()`.
- A planning failure after both attempts is treated as a failure; there is no
  `moveJoint()` fallback.

### 1. Plan the initial approach to the first JSON waypoint

The initial-approach test reads the first group's first six-joint waypoint
from the supplied `.joints.json` file. Joint values are in radians.

PLAN ONLY (default; no motion command is sent):

```bash
python3 aubo_control/tests/test_moveit_initial_approach.py \
  --robot-id 1 \
  --json /absolute/path/to/trajectory.joints.json
```

To select another active robot, change `--robot-id` to `2` or `3`.
The JSON path must exist on the machine running the test.

The script reports the ARCS starting joints, JSON target, planning result,
time-parameterized duration, number of resampled targets, and sample interval.
It also verifies the robot's state and joint limits before planning.

### 2. Plan a move to HOME

The HOME test plans to six zero-radian joint positions:

```bash
python3 aubo_control/tests/test_moveit_home_approach.py --robot-id 1
```

Change `--robot-id` to select another active robot. If the robot is already
within the HOME tolerance, the script reports that it is already at HOME.

### Physical execution — explicit opt-in only

Both tests default to PLAN ONLY. Adding `--execute` changes the behavior:
after planning, the script rechecks the robot state and starting-position
drift, then streams the planned path through ARCS `trackJoint()` and waits
for the target position to settle.

**This sends real motion commands to the physical robot.** Example syntax
only (do not run without the required safety checks and authorization):

```bash
# Initial approach
python3 aubo_control/tests/test_moveit_initial_approach.py \
  --robot-id 1 \
  --json /absolute/path/to/trajectory.joints.json \
  --execute

# HOME
python3 aubo_control/tests/test_moveit_home_approach.py \
  --robot-id 1 \
  --execute
```

The scripts also require the ARCS robot to be in Running mode, Normal safety
mode, powered on, steady, within safety limits, and with empty motion queues.
They verify that the measured joint states for all active robots are present
on `/joint_states` before requesting a MoveIt plan.

## Run the Operator Station

```bash
cd ~/aubo_ws
bash aubo_station/run_operator_hmi.sh
```

The HMI uses the multi-robot cell viewer and keeps its RViz instance alive
while switching between REAL and SIMULATION pages. The viewer is stopped when
the HMI shuts down.

For the Operator Station's internal file map and workflow details, see
[`aubo_station/README.md`](aubo_station/README.md).
