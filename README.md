# AUBO Spraying Control

ROS 2 Humble-based visualization and operator-station project for an
**AUBO i5 (Auboi5-FB) multi-robot painting cell**. The project combines the
robot description, MoveIt planning infrastructure, ARCS-based robot control,
and the Qt Operator Station.

## Workspace layout

The repository is used directly as the `~/aubo_ws` ROS 2 workspace source
tree. The main directories are therefore available at paths such as
`~/aubo_ws/aubo_control`, `~/aubo_ws/aubo_description`, and
`~/aubo_ws/aubo_station`.

```text
~/aubo_ws/
├── aubo_control/       # Robot motion scripts, shared control modules and tests
├── aubo_description/   # URDF/Xacro, SRDF, MoveIt and RViz cell description
├── aubo_station/       # Operator Station, configuration and supporting services
└── ...
```

For the control code structure and MoveIt test instructions, see
[`aubo_control/README.md`](aubo_control/README.md).

For the Operator Station's internal structure and HMI workflow, see
[`aubo_station/README.md`](aubo_station/README.md).

## Requirements

- Ubuntu 22.04
- ROS 2 Humble
- Python 3.10
- MoveIt 2 for ROS 2 Humble
- AUBO ARCS SDK and Python binding (`pyaubo_sdk`) for physical robot connection
- X11 desktop, `xdotool`, and `xwininfo` for native RViz window embedding

## Configuration

The main cell and robot configuration is in
[`aubo_station/config.py`](aubo_station/config.py).

Important settings include:

- `ACTIVE_ROBOTS`: robot IDs included in the cell.
- `AUBO_ARCS_SETTING`: per-robot ARCS host, port, account and robot name.
- `ROBOT_BASE_POSES`: world installation poses. Position is in metres;
  roll, pitch and yaw are in degrees.
- `ROBOT_MODELS`, `ROBOT_ROOT_LINKS`, and
  `ROBOT_TOOL_PARENT_LINKS`: robot model and tool mounting configuration.
- `USE_FAKE_MEGAPOSE`: selects the synthetic MegaPose file input (`1`) or
  the live MegaPose camera pipeline (`0`).
- `COLLISION_WALL`: enables and defines the wall collision object used by
  MoveIt's Planning Scene.

### Collision wall

The `COLLISION_WALL` dictionary in `aubo_station/config.py` controls the
collision wall independently of the ROS node implementation. All dimensions
and coordinates are in **metres**, relative to the configured `frame_id`
(currently `world`).

Current configuration:

| Setting | Current value | Meaning |
|---|---:|---|
| `enabled` | `True` | Add the wall to each active robot's Planning Scene |
| `frame_id` | `world` | Reference coordinate frame |
| `x_min` | `-0.5` | Wall minimum X |
| `x_max` | `5.1` | Wall maximum X |
| `y_center` | `0.80` | Wall centre along Y |
| `z_min` | `0.0` | Wall bottom height |
| `z_max` | `2.2` | Wall top height |
| `thickness` | `0.05` | Wall thickness along Y |
| `name` | `collision_wall_y_075` | Planning Scene object identifier |

The wall is a rectangular box spanning X from -0.5 m to 5.1 m and Z from
0.0 m to 2.2 m, centred at Y=0.80 m with 0.05 m thickness (Y=0.775 m to
0.825 m). The `name` field is only the Planning Scene object ID; the actual
placement is controlled by `y_center`. Thus, if the ID text contains an older
coordinate label, it does not change the wall's actual position.

The collision-wall updater applies the object to the Planning Scene of every
robot in `ACTIVE_ROBOTS`. It also publishes a MarkerArray on
`/collision_wall/marker_array` for RViz visualization. To move or resize the
wall, change the corresponding values in `COLLISION_WALL`; keep the object
enabled if it must constrain planning.

## Build

The commands below assume this repository is the workspace at `~/aubo_ws`:

```bash
cd ~/aubo_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select aubo_description --symlink-install
source install/setup.bash
```

Rebuild `aubo_description` after changing its launch files, Xacro/URDF/SRDF,
MoveIt configuration, C++ RViz host, or robot meshes.

## Launch the multi-robot cell

```bash
cd ~/aubo_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch aubo_description aubo_cell.launch.py
```

The launch reads `ACTIVE_ROBOTS` and the cell settings from
`aubo_station/config.py`. It starts the robot description and joint-state
visualization, one namespaced MoveGroup planning server per active robot,
the collision-wall Planning Scene updater, and the RViz RenderPanel host.

Check the MoveGroup action endpoints:

```bash
ros2 action list | grep move_action
```

For three active robots, the expected endpoints are
`/robot1/move_action`, `/robot2/move_action`, and
`/robot3/move_action`.

The independent single-robot viewer is also available:

```bash
cd ~/aubo_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch aubo_description aubo_viewer.launch.py
```

## Test the synthetic MegaPose input

The synthetic publisher is located at
`aubo_station/tests/test_megapose_pose_publihser.py` (the filename uses the
existing spelling `publihser`). It writes a MegaPose-compatible JSON record
to `/tmp/openarmx_megapose_pose.json`. The Operator Station's fake-input
receiver polls this file and updates the product pose and status display.

1. In `aubo_station/config.py`, set:

   ```python
   USE_FAKE_MEGAPOSE = 1
   ```

2. Start the Operator Station in one terminal:

   ```bash
   cd ~/aubo_ws
   source /opt/ros/humble/setup.bash
   source install/setup.bash
   bash aubo_station/run_operator_hmi.sh
   ```

3. In a second terminal, start the synthetic publisher:

   ```bash
   cd ~/aubo_ws
   source /opt/ros/humble/setup.bash
   source install/setup.bash
   python3 aubo_station/tests/test_megapose_pose_publihser.py
   ```

The default test moves a synthetic object along X from -0.5 m to 1.5 m at
0.03 m/s and publishes at 5 Hz. When the object reaches the end X, the test
increments `object_id` and starts the next object at the initial X position.
Stop the publisher with Ctrl+C.

Optional parameters:

| Argument | Default | Description |
|---|---:|---|
| `--start-x` | `-0.5` | Initial X position in metres |
| `--end-x` | `1.5` | End X position in metres |
| `--speed` | `0.03` | Conveyor velocity in m/s |
| `--rate` | `5.0` | Pose publication rate in Hz |
| `--object-id` | `1` | Initial object ID |
| `--y`, `--z` | `0.005`, `1.2` | Y and Z position in metres |
| `--roll`, `--pitch`, `--yaw` | `126.2`, `17.0`, `107.0` | Orientation in degrees |

For example, to simulate a faster conveyor and a longer travel range:

```bash
python3 aubo_station/tests/test_megapose_pose_publihser.py \
  --start-x -0.5 --end-x 2.0 --speed 0.05 --rate 5
```

To use the live MegaPose camera pipeline instead, set
`USE_FAKE_MEGAPOSE = 0` and configure the local
`~/aubo_ws/megapose6d_cpu` environment required by the camera widget.

## Run the Operator Station

```bash
cd ~/aubo_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
bash aubo_station/run_operator_hmi.sh
```

The HMI uses the multi-robot cell viewer and keeps its RViz instance alive
while switching between REAL and SIMULATION pages. The viewer is stopped when
the HMI shuts down.

## Motion execution responsibility

MoveIt is used for collision-aware planning. Its trajectory execution is
disabled; the AUBO ARCS SDK is the only component that sends physical motion
commands. The detailed control modules, script descriptions, and test
procedures are documented in [`aubo_control/README.md`](aubo_control/README.md).

**Safety:** visualization and planning are not equivalent to safe physical
execution. Any operation that sends motion commands must be deliberately
authorized and performed with the robot workspaces clear and the cell in a
verified safe state.
