#!/bin/bash
# usage: dev.sh [up [-d]|down|exec|build|<any docker compose subcommand>]
# A shell for feature programs (ros2_ws/src at /workspaces/src, build with r), next to
# whichever robot stack is running. Its image is the robot image plus matplotlib, for
# experiment_compare's plots (docker/dev/Dockerfile): after rebuilding the robot image, dev.sh build.
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/utils.sh"

# The dev container goes on the ROS domain of the stack running here (stack_domain, utils.sh), UDP
# only so it also reaches Isaac Sim on the host. `ros2 run six_leg_control experiment` gives each command source its
# stack's domain itself, so this only matters for the shell.
export ROS_DOMAIN_ID FASTDDS_BUILTIN_TRANSPORTS=UDPv4
ROS_DOMAIN_ID="$(stack_domain)"
if [[ "${1:-up}" == up ]]; then
    running="$(docker inspect -f '{{range .Config.Env}}{{println .}}{{end}}' six_leg_dev 2> /dev/null | sed -n 's/^ROS_DOMAIN_ID=//p')"
    if [[ -n "$running" && "$running" != "$ROS_DOMAIN_ID" ]]; then
        echo "Note: the dev container runs on ROS domain $running, the robot stack here on $ROS_DOMAIN_ID:" \
             "dev.sh down first to move it."
    fi
fi

[[ "${1:-up}" == up || "${1:-}" == build ]] && ensure_robot_image

main "${1:-up}" "$COMPOSE_DIR/docker-compose-dev.yaml" "${@:2}"
