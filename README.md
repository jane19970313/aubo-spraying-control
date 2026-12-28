# AUBO Spraying Control

A ROS 2 Humble-based visualization and operator-station project for an
**AUBO i5 (Auboi5-FB) painting cell**. The repository contains the robot
description, spray-nozzle model, multi-robot cell visualization, and the
Qt-based Operator Station.

## System layout

```text
aubo-spraying-control/
├── aubo_description/                 # ROS 2 robot-description package
│   ├── launch/
│   │   ├── aubo_viewer.launch.py     # Standalone, single-robot viewer
│   │   └── aubo_cell.launch.py       # ACTIVE_ROBOTS-based cell viewer
│   ├── urdf/
│   │   ├── aubo_i5.urdf              # Vendor AUBO i5 robot model
│   │   └── xacro/inc/
│   │       ├── aubo.xacro            # Existing single-robot description
│   │       ├── aubo_macro.xacro      # Existing single-robot macro
│   │       ├── aubo_cell.xacro       # One selected robot plus spray tool
│   │       └── aubo_cell_macro.xacro # Generic URDF loader and spray-tool macro
│   ├── meshes/                       # Robot and spray-nozzle geometry
│   ├── rviz/                         # RViz resources
│   └── src/                          # Native Qt/RViz RenderPanel host
└── aubo_station/                     # Operator Station application
    ├── config.py                     # Active robots and cell installation poses
    ├── main.py / app.py / window.py  # Startup, application wiring, main HMI
    ├── pages/                        # Admin and analysis pages
    ├── widgets/                      # Reusable HMI and visualization widgets
    ├── services/                     # Robot, trajectory, product and logging services
    ├── startup/                      # Startup checks and cleanup workflow
    ├── assets/                       # HMI artwork and static assets
    └── tests/                        # Operator Station tests
```

## Build

The commands below assume the workspace is `~/aubo_ws` and ROS 2 Humble is
installed:

```bash
cd ~/aubo_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select aubo_description --symlink-install
source install/setup.bash
```

Rebuild `aubo_description` after changing its launch files, Xacro descriptions,
C++ RViz host, or robot meshes.

## Run the robot viewer

### Single-robot viewer

Use this launch to inspect one AUBO robot independently of the cell setup:

```bash
cd ~/aubo_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch aubo_description aubo_viewer.launch.py
```

The single-robot path continues to use `aubo.xacro` and
`aubo_macro.xacro`. These files and the launch remain the independent
single-robot fallback.

### Multi-robot cell viewer

```bash
cd ~/aubo_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch aubo_description aubo_cell.launch.py
```

The cell launch reads `ACTIVE_ROBOTS`, `ROBOT_BASE_POSES`, and each robot's
model/root/tool-link settings from `aubo_station/config.py`. It starts one
namespaced robot-description and joint-state pipeline per active robot. Each
pipeline loads its selected source URDF through the generic `aubo_cell_macro`
and receives a unique TF frame prefix and a world installation transform.
The RViz host displays all active robot models together, along with the world
Grid and TF coordinate axes. The common wrapper adds the electrostatic
spray-nozzle geometry and `spray_nozzle_tcp` frame without copying the robot's
link and joint geometry into the cell macro.

Installation poses are expressed as `((x, y, z), (roll, pitch, yaw))`, with
position in metres and orientation in degrees:

| Robot | x | y | z | Roll | Pitch | Yaw |
|---|---:|---:|---:|---:|---:|---:|
| 1 | 0.9400 | 0.6550 | 0.8000 | 0° | 0° | 180° |
| 2 | 0.3945 | -0.5000 | 0.5000 | 0° | 0° | 60° |
| 3 | 1.7000 | -0.4500 | 0.8000 | 0° | 0° | 90° |

For example, to visualize Robots 1 and 3 only, edit the configuration:

```python
ACTIVE_ROBOTS = (1, 3)
```

To reposition a robot, change its entry in `ROBOT_BASE_POSES`. To select a
different model, change `ROBOT_MODELS`; set `ROBOT_ROOT_LINKS` and
`ROBOT_TOOL_PARENT_LINKS` to the root and tool-mount link names used by that
model's URDF. The cell launch converts installation angles from degrees to
radians.

## Run the Operator Station

```bash
cd ~/aubo_ws
bash aubo_station/run_operator_hmi.sh
```

The HMI uses the multi-robot cell viewer and keeps that one RViz instance alive
while switching between REAL and SIMULATION pages. The viewer is stopped when
the HMI shuts down.

Native RViz embedding requires an X11 desktop session plus `xdotool` and
`xwininfo`. The HMI's embedded render-panel host publishes its window ID for
the embedding widget; the existing embedding and resize behavior is shared by
the single- and multi-robot launch paths.

## Current control scope

The robot-description launches are **visualization-only**. Starting RViz and
publishing robot joint states does not establish a connection to an AUBO
controller or enable physical robot motion. The Operator Station therefore
keeps painting START disabled until the robot motion-control backend is
implemented and reports ready.

For the internal Operator Station file map, see
[`aubo_station/README.md`](aubo_station/README.md).
