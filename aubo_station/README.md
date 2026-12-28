# AUBO Operator Station

The AUBO Operator Station reuses the existing Operator HMI layout and starts one
shared AUBO description viewer for both REAL and SIMULATION pages.

## Build the AUBO viewer

The AUBO description package also builds the dedicated Qt5/RViz RenderPanel
host used for native X11 embedding. Rebuild it after pulling changes:

```bash
cd ~/aubo_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select aubo_description --symlink-install
source install/setup.bash
```

## Launch

From the workspace:

```bash
cd ~/aubo_ws/aubo_station
bash run_operator_hmi.sh
```

## AUBO RViz viewer

The HMI starts the viewer with:

```bash
ros2 launch aubo_description aubo_viewer.launch.py
```

The launch starts the AUBO description publishers and the dedicated
`aubo_rviz_renderpanel_host`. The host writes its exact X11 window ID to
`/tmp/aubo_rviz_renderpanel_host.window_id`; the HMI embeds that window in the
right-hand 3D view. It no longer guesses the RViz window from its title.
Joint State Publisher runs without a separate GUI window by default.

Switching between REAL and SIMULATION keeps this same viewer running; it is
stopped when the HMI exits.

RViz embedding requires an X11 desktop session and the `xdotool` and
`xwininfo` utilities.

## Robot-control status

The AUBO description viewer is a visualization-only launch. Its successful
startup does not mean that an AUBO controller or motion backend is connected.
The HMI therefore keeps painting START disabled until the AUBO motion-control
backend is integrated and reports ready.
