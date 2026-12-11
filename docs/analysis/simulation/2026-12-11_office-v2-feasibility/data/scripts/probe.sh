#!/bin/bash
# usage: probe.sh A|B "command" -> RESULT json
W=$1; shift
S=/tmp/claude-1000/s/622009474469/scratchpad
exec env -i HOME=$HOME USER=$USER PATH=/usr/bin:/bin ROS_DOMAIN_ID=177 bash --noprofile --norc -c "source /opt/ros/jazzy/setup.bash; source $S/ws$W/install/setup.bash; timeout 180 ros2 run llm llm_planner_node --dry-run \"\$0\" --ros-args -p llm_timeout_sec:=60.0" "$@"
