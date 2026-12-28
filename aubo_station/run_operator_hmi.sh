#!/usr/bin/env bash
set -eo pipefail
WORKSPACE_ROOT="$HOME/aubo_ws"
AUBOSTATION_DIR="$WORKSPACE_ROOT/aubo_station"
source /opt/ros/humble/setup.bash
source "$WORKSPACE_ROOT/install/setup.bash"
cd "$AUBOSTATION_DIR"
exec python3 -m aubo_station.main
