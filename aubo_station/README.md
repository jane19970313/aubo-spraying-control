# AUBO Operator Station

The AUBO Operator Station reuses the existing Operator HMI layout and starts one
shared AUBO description viewer for both REAL and SIMULATION pages.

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

The launch must be available in `~/aubo_ws/install`. The RViz2 window is
embedded in the right-hand 3D view of the HMI. Switching between REAL and
SIMULATION keeps this same viewer running; it is stopped when the HMI exits.

RViz embedding requires an X11 desktop session and the `xdotool` and
`xwininfo` utilities.

## Robot-control status

The AUBO description viewer is a visualization-only launch. Its successful
startup does not mean that an AUBO controller or motion backend is connected.
The HMI therefore keeps painting START disabled until the AUBO motion-control
backend is integrated and reports ready.
