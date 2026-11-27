#!/bin/bash
# usage: both.sh [up [-d]|down|exec [robot|sim]|debug|devices|<any docker compose subcommand>]
# The real robot (robot) and its Isaac Sim copy (sim, under /sim) at once, on this machine, with
# the joints wired now (docker/robot.env). By default sim copies every command sent to the
# robot's controllers to its own (MIRROR=true), so one feature program moves both. With
# MIRROR=false each stack takes its own command source instead (`ros2 run six_leg_control experiment`). In Isaac Sim,
# open sim_isaac/scene.usda and press Play first. Both stacks are on the simulation's ROS domain
# (SIM_DOMAIN_ID), so the mirror and one feature program reach both. With the robot and the
# simulation apart (two machines, or two domains on this one), run robot.sh and sim.sh instead.
# HARDWARE=mock both.sh puts mock hardware in place of the real robot.
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/utils.sh"

export SIX_LEG_MODE=both HARDWARE="${HARDWARE:-real}" MIRROR="${MIRROR:-true}" STACK_NAMESPACES="/ /sim"
# One Foxglove bridge per ROS domain: the robot's (FOXGLOVE_PORT) also sees /sim.
export SIM_FOXGLOVE_PORT=0
# The robot's half doesn't talk to Isaac Sim (the sim service is always UDPv4, its compose file).
use_dds sim DEFAULT
# include: gives no useful service order, so say which one to land in.
export COMPOSE_MAIN_SERVICE=robot
[[ "${1:-up}" == up ]] && check_isaac
main "${1:-up}" "$COMPOSE_DIR/docker-compose-both.yaml" "${@:2}"
