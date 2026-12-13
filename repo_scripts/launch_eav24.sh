#!/bin/bash
# The EAV24 driver (angy_eav24) and rosbridge on :9090, in the running
# container. The car's numbers stay in its private AngySim package: its
# parameters file is copied into the container, never into this repository.
#
#   ./repo_scripts/launch_eav24.sh
#   ./repo_scripts/launch_eav24.sh ground_friction:=0.85 output_dir:=/home/dockeruser/ros2_ws/log/angy_eav24/rapier
#   EAV24_ROS_PARAMS=/path/to/eav24_vehicle.params.yaml ./repo_scripts/launch_eav24.sh
#
# By default the file is looked for in the AngySim checkout beside this one;
# make it there with a2rl_eav24_description/scripts/make_ros_params.py.
# Results go to ros2_ws/log/angy_eav24 (ignored by git) unless output_dir says otherwise.

set -e

PROJECT_ROOT="$(cd "$(dirname "$0")"; cd ..; pwd)"
source ${PROJECT_ROOT}/config_docker.sh

PARAMS="${EAV24_ROS_PARAMS:-${PROJECT_ROOT}/../AngySim/private/a2rl_eav24/a2rl_eav24_description/ros/eav24_vehicle.params.yaml}"
if [ ! -f "${PARAMS}" ]; then
    echo "error: no parameters file for the EAV24 at ${PARAMS}" >&2
    echo "make it with the private package's scripts/make_ros_params.py, or set EAV24_ROS_PARAMS" >&2
    exit 1
fi

docker cp "${PARAMS}" ${DOCKER_CONTAINER_NAME}:/tmp/eav24_vehicle.params.yaml
docker exec -it ${DOCKER_CONTAINER_NAME} /bin/bash -c "source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash && ros2 launch angy_eav24 rosbridge_eav24.launch.py vehicle_params:=/tmp/eav24_vehicle.params.yaml output_dir:=/home/dockeruser/ros2_ws/log/angy_eav24 $*"
