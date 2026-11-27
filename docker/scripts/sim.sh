#!/bin/bash
# usage: sim.sh [up [-d]|down|exec|debug|devices|<any docker compose subcommand>]
# The Isaac Sim copy alone, under /sim, with the same joints as the robot (docker/robot.env):
# the simulation's half, on the simulation's ROS domain (SIM_DOMAIN_ID), apart from the robot's
# (robot.sh, on this machine or the robot's). Its commands come from its own command source
# (`ros2 run six_leg_control experiment` in the dev container, the same on both machines), so the 5 ms
# loop and the commands stay on this machine; `experiment pair` connects the two domains for a comparison. In Isaac Sim, open
# sim_isaac/scene_gate.usda and press Play first.
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/utils.sh"

export SIX_LEG_MODE=sim STACK_NAMESPACES=/sim
use_dds sim UDPv4
[[ "${1:-up}" == up ]] && check_isaac
main "${1:-up}" "$COMPOSE_DIR/docker-compose-sim.yaml" "${@:2}"
