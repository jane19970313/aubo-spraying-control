#!/usr/bin/env bash
set -eo pipefail
WORKSPACE_ROOT="$HOME/aubo_ws"
CONTROLSTATION_DIR="$WORKSPACE_ROOT/controlstation"
source /opt/ros/humble/setup.bash
source "$WORKSPACE_ROOT/install/setup.bash"
cd "$CONTROLSTATION_DIR"
exec python3 -m operator_station.main
