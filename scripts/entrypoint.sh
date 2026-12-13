#!/usr/bin/env bash
set -e
source /opt/ros/jazzy/setup.bash
export AERIS_SIMULATION_ONLY=1
export GZ_SIM_SYSTEM_PLUGIN_PATH="/opt/ardupilot_gazebo/build:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
export GZ_SIM_RESOURCE_PATH="/opt/aeris_models:/opt/ardupilot_gazebo/models:/opt/ardupilot_gazebo/worlds:${GZ_SIM_RESOURCE_PATH:-}"
exec "$@"
