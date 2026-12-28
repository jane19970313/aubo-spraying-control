# AUBO Operator Station

The Operator Station is the Qt-based HMI for the AUBO painting cell. It
combines the operator workspace, product administration, analysis views,
robot-environment visualization, startup workflow, and supporting services.

The application entry point is `main.py`. It runs the startup splash and then
hands control to `app.py`, which creates the HMI and connects its services,
widgets, and page signals.

## Directory and file guide

```text
aubo_station/
├── README.md
├── __init__.py
├── main.py
├── app.py
├── window.py
├── config.py
├── run_operator_hmi.sh
├── assets/
├── pages/
├── services/
├── startup/
├── tests/
└── widgets/
```

### Main application files

| File | Responsibility |
|---|---|
| `main.py` | Application entry point; displays the startup splash before opening the HMI. |
| `app.py` | Creates the Qt application, constructs service objects, and connects signals between the HMI and services. |
| `window.py` | Defines the main Operator Station window, page navigation, operation controls, status displays, and shutdown flow. |
| `config.py` | Central configuration for active robots, installation poses, log names, trajectory scripts, product input, and other cell settings. |
| `run_operator_hmi.sh` | Shell entry point that sources ROS 2 and the workspace environment before starting the Python application. |

### Subdirectories

| Directory | Responsibility |
|---|---|
| `pages/` | Full-page HMI views. Includes the administration page and the production/engineering analysis dashboard. |
| `widgets/` | Reusable interface components: RViz embedding, MegaPose camera view, product selection and administration dialogs, and pose-status overlays. |
| `services/` | Application logic separated from the UI: robot environment lifecycle, robot status monitoring, painting orchestration, trajectory handling and visualization, product catalog, MegaPose pose reception, and log management. |
| `startup/` | Startup sequence and recovery components, including the splash screen, startup manager, cleanup worker, and hardware worker. |
| `assets/` | Static application artwork, including the startup splash image. |
| `tests/` | Tests and development utilities for validating Operator Station components. |

Runtime logs are written under `aubo_station/logs/` according to the names
defined in `config.py`. The log directory is created/used by the logging
services as needed.

## Configuration relationships

### Robot activation and installation

`ACTIVE_ROBOTS` is the authoritative list of robots included in the cell and
scheduled by the HMI. The multi-robot launch reads this setting together with
`ROBOT_BASE_POSES`, `ROBOT_MODELS`, `ROBOT_ROOT_LINKS`, and
`ROBOT_TOOL_PARENT_LINKS`.

Each `ROBOT_BASE_POSES` entry contains a world-frame position in metres and
roll/pitch/yaw angles in degrees. `ROBOT_MODELS` selects the source URDF for
each robot, while `ROBOT_ROOT_LINKS` and `ROBOT_TOOL_PARENT_LINKS` identify the
model's root and spray-tool mounting links. Each active robot gets its own
namespaced description and joint-state publisher, with a unique TF prefix and
a static transform from the shared `world` frame.

### HMI and visualization lifecycle

`app.py` creates the `RvizRenderPanelWidget` and
`RobotEnvironmentManager`. The manager starts one shared multi-robot cell
viewer for the REAL and SIMULATION modes. Page switching does not terminate or
restart that viewer; HMI shutdown owns its cleanup.

The RViz widget handles native X11 window embedding and resizing. The native
Qt/RViz RenderPanel host is built by the separate `aubo_description` ROS
package and is launched once by the cell launch. It creates one RobotModel
display per active robot, plus the world-origin Axes and TF frame displays.

### Operation readiness

The visualization layer and robot-motion layer are separate. A successful
RViz launch only confirms that the robot models can be displayed. It does not
mean that a physical controller or motion backend is connected. The HMI keeps
painting START disabled until the motion backend is integrated and reports
ready.

## Related documentation

Build instructions, single-robot and multi-robot viewer commands, and the
Operator Station launch command are maintained in the repository's top-level
[`README.md`](../README.md). This file intentionally focuses on the internal
structure and responsibilities of `aubo_station`.
