#!/bin/bash
# usage: isaac.sh [up [-d]|down|exec|debug|devices|<any docker compose subcommand>]
# The whole robot in Isaac Sim only. In Isaac Sim, open sim_isaac/scene.usda and press Play
# first.
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/utils.sh"

export SIX_LEG_MODE=isaac HARDWARE=isaac JOINTS=all STACK_NAMESPACES=/
# UDP only: Isaac Sim runs on the host as a normal user, this container as root, and Fast DDS shared
# memory doesn't carry data between them.
use_dds sim UDPv4
[[ "${1:-up}" == up ]] && check_isaac
main "${1:-up}" "$COMPOSE_DIR/docker-compose-robot.yaml" "${@:2}"
