#!/usr/bin/env bash
set -e
# Wrapper to ensure required shared libraries are found when running sim_node.
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
# Add the script directory (where sim_node is installed) and its parent lib dir
export LD_LIBRARY_PATH="$SCRIPT_DIR:$SCRIPT_DIR/..:$LD_LIBRARY_PATH"
# If the workspace source contains third_party mujoco, add it (useful for dev runs)
WORKSPACE_ROOT="$(cd "$SCRIPT_DIR/../../.." && pwd)"
if [ -d "$WORKSPACE_ROOT/src/ctrl_ros2/third_party/mujoco/lin_x64" ]; then
  export LD_LIBRARY_PATH="$WORKSPACE_ROOT/src/ctrl_ros2/third_party/mujoco/lin_x64:$LD_LIBRARY_PATH"
fi
if [ -d "$WORKSPACE_ROOT/src/ctrl_ros2/third_party/mujoco/lin_arm64" ]; then
  export LD_LIBRARY_PATH="$WORKSPACE_ROOT/src/ctrl_ros2/third_party/mujoco/lin_arm64:$LD_LIBRARY_PATH"
fi
exec "$SCRIPT_DIR/sim_node" "$@"
