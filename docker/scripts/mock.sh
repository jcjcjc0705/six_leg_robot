#!/bin/bash
# usage: mock.sh [up [-d]|down|exec|debug|devices|<any docker compose subcommand>]
# The whole robot on mock hardware: no motors, commands are echoed back as states. For trying
# feature programs.
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/utils.sh"

export SIX_LEG_MODE=mock HARDWARE=mock JOINTS=all STACK_NAMESPACES=/
use_dds robot DEFAULT
main "${1:-up}" "$COMPOSE_DIR/docker-compose-robot.yaml" "${@:2}"
