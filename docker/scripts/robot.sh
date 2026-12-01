#!/bin/bash
# usage: robot.sh [up [-d]|down|exec|debug|devices|usb_names [...]|<any docker compose subcommand>]
# The real robot, with the joints wired now (docker/robot.env).
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/utils.sh"

export SIX_LEG_MODE=robot HARDWARE=real STACK_NAMESPACES=/
use_dds robot DEFAULT
main "${1:-up}" "$COMPOSE_DIR/docker-compose-robot.yaml" "${@:2}"
