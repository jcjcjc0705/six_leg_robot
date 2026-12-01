#!/bin/bash
# Shared by every script here. Each script names its compose file (and, for the robot stack,
# its mode) and calls main.

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
COMPOSE_DIR="$REPO_ROOT/docker/compose"
# The robot as it is wired now (JOINTS, LAUNCH_ARGS). Variables set in the shell win.
ENV_FILE="$REPO_ROOT/docker/robot.env"

# Every compose file here shares one project name so the services show up together, which
# also makes each of them look like an orphan to the others.
export COMPOSE_IGNORE_ORPHANS=True

if docker compose version &> /dev/null; then
    DOCKER_COMPOSE_COMMAND="docker compose"
elif command -v docker-compose &> /dev/null; then
    DOCKER_COMPOSE_COMMAND="docker-compose"
else
    echo "Neither 'docker compose' nor 'docker-compose' is installed."
    exit 1
fi

compose() {
    $DOCKER_COMPOSE_COMMAND --env-file "$ENV_FILE" -f "$COMPOSE_FILE" "$@"
}

# This robot's names for its USB serial devices, /dev/six_leg/<name>: the hardware's usb_names.py with
# each machine's record in docker/usb_names (`robot.sh usb_names` with no command: its menu).
usb_names() {
    python3 "$REPO_ROOT/robot_image/hardware/udev/usb_names.py" --dir six_leg \
        --records "$REPO_ROOT/docker/usb_names" "$@"
}

# Stops this file's services. Not with --timeout 0: the robot needs its SIGINT shutdown
# (stop_grace_period) to disable the motors. Killed early, DM motors with TIMEOUT 0 stay
# enabled and keep running their last command.
cleanup() {
    echo
    echo "Stopping the services in $(basename "$COMPOSE_FILE")..."
    compose down
    exit 0
}

# The robot stack (compose services robot and sim) runs in one mode at a time on a machine: two
# stacks would put two controller_managers on the same topics, or drive the same Isaac joints
# twice. One exception: the robot's (robot.sh, mock.sh) and the simulation's own stack (sim.sh)
# together, each on its own ROS domain, which is the two machines' setup on one machine.
# Prints the stack containers running in a mode that conflicts with this script's, as
# "<name> <mode>". A stack container without the six_leg.mode label (started by hand or by an
# older compose file) counts as another mode, "unknown": compose would otherwise take it for this
# script's service and recreate it.
other_modes() {
    docker ps --filter label=com.docker.compose.project=six_leg_robot \
        --format '{{.Names}} {{.Label "six_leg.mode"}} {{.Label "com.docker.compose.service"}}' |
        awk -v mode="$SIX_LEG_MODE" '$NF == "robot" || $NF == "sim" {
            m = (NF == 3 ? $2 : "unknown")
            apart = (mode == "sim" && (m == "robot" || m == "mock")) || (m == "sim" && (mode == "robot" || mode == "mock"))
            if (m != mode && !apart) print $1, m }'
}

# The two ROS domains (docker/robot.env). Not the shell's ROS_DOMAIN_ID: that one is often left
# over from another ROS project or Isaac Sim. A deliberate change uses robot.env's own names,
# e.g. ROBOT_DOMAIN_ID=41 docker/scripts/mock.sh.
robot_domain() { setting ROBOT_DOMAIN_ID 1; }
sim_domain() { setting SIM_DOMAIN_ID 2; }

# use_dds <robot|sim> <Fast DDS transports>: every script starts by setting ROS_DOMAIN_ID and
# FASTDDS_BUILTIN_TRANSPORTS to what its containers need, whatever the shell has.
use_dds() {
    local domain
    if [[ "$1" == sim ]]; then domain="$(sim_domain)"; else domain="$(robot_domain)"; fi
    if [[ -n "${ROS_DOMAIN_ID:-}" && "$ROS_DOMAIN_ID" != "$domain" ]] ||
       [[ -n "${FASTDDS_BUILTIN_TRANSPORTS:-}" && "$FASTDDS_BUILTIN_TRANSPORTS" != "$2" ]]; then
        echo "Note: $(basename "$0") uses ROS domain $domain and Fast DDS transports $2, not this" \
             "shell's ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-} FASTDDS_BUILTIN_TRANSPORTS=${FASTDDS_BUILTIN_TRANSPORTS:-}."
    fi
    export ROS_DOMAIN_ID="$domain" FASTDDS_BUILTIN_TRANSPORTS="$2"
}

# The ROS domain of the robot stack running here: the robot's (robot.sh, mock.sh) if it runs,
# else the simulation's, else robot.env's robot domain. The dev container joins it.
stack_domain() {
    local name domain=""
    for name in six_leg_robot six_leg_sim; do
        docker ps --format '{{.Names}}' | grep -qx "$name" || continue
        domain="$(docker inspect -f '{{range .Config.Env}}{{println .}}{{end}}' "$name" | sed -n 's/^ROS_DOMAIN_ID=//p')"
        break
    done
    echo "${domain:-$(robot_domain)}"
}

# A setting as the containers get it: the shell's value, else docker/robot.env's, else $2.
setting() {
    local name="$1" value
    if [[ -n "${!name+x}" ]]; then
        echo "${!name}"
        return
    fi
    value="$(grep -E "^[[:space:]]*${name}=" "$ENV_FILE" 2> /dev/null | tail -1 | cut -d= -f2-)"
    echo "${value:-$2}"
}

# other_modes only sees this machine. With the robot on one machine (the AIPC) and the
# simulation on another (the desktop), a second stack in the same namespace on the same ROS
# domain would share every topic with the first. So before starting, look on the ROS domain for
# a controller_manager in the namespaces this script starts (STACK_NAMESPACES: / for the robot,
# /sim for the Isaac copy). SKIP_ROS_CHECK=1 skips it.
check_ros_domain() {
    [[ -z "${STACK_NAMESPACES:-}" || -n "${SKIP_ROS_CHECK:-}" ]] && return 0
    local image=six_leg_robot:local domain="$ROS_DOMAIN_ID" pattern="" ns found
    docker image inspect "$image" &> /dev/null || return 0     # not built yet: nothing to ask with
    for ns in $STACK_NAMESPACES; do
        pattern+="${pattern:+|}${ns%/}/controller_manager"
    done
    echo "Looking for another robot stack on ROS domain $domain..."
    found="$(docker run --rm --network host -e ROS_DOMAIN_ID="$domain" \
        -e ROS_STATIC_PEERS="$(setting ROS_STATIC_PEERS '')" -e FASTDDS_BUILTIN_TRANSPORTS=UDPv4 \
        "$image" bash -c 'source "$ROS_UNDERLAY/setup.bash" && ros2 node list --no-daemon --spin-time 2' \
        2> /dev/null | grep -x -E "$pattern")"
    if [[ -n "$found" ]]; then
        echo "A robot stack is already running on ROS domain $domain, on this machine or another one:"
        echo "$found" | sed 's/^/  /'
        echo "Stop it first, or use another ROS domain (ROBOT_DOMAIN_ID or SIM_DOMAIN_ID, docker/robot.env)."
        exit 1
    fi
}

# dev.sh: the dev image builds on the robot image.
ensure_robot_image() {
    if ! docker image inspect six_leg_robot:local &> /dev/null; then
        echo "Building the robot image first (the dev image builds on it)..."
        $DOCKER_COMPOSE_COMMAND --env-file "$ENV_FILE" -f "$COMPOSE_DIR/docker-compose-robot.yaml" \
            build robot || exit 1
    fi
}

# isaac.sh, sim.sh and both.sh: Isaac Sim runs on the host, outside docker, started by hand.
check_isaac() {
    if ! pgrep -f 'isaacsim[.]exp[.]' > /dev/null; then
        echo "Note: Isaac Sim isn't running. Start it (isaac-sim.selector.sh), open" \
             "sim_isaac/scene.usda and press Play."
    fi
}

main() {
    local mode="$1"
    COMPOSE_FILE="$2"
    shift 2 2>/dev/null

    if [[ ! -f "$COMPOSE_FILE" ]]; then
        echo "Error: Compose file not found: $COMPOSE_FILE" >&2
        exit 1
    fi

    # Which service `up` and `exec` drop you into. Defaults to the first one the file
    # declares; a file that only includes others names one.
    local service
    service="${COMPOSE_MAIN_SERVICE:-$(compose config --services | head -1)}"
    local debug_name="six_leg_${service}_debug"

    case "$mode" in
        down)
            docker rm -f "$debug_name" &> /dev/null || true
            cleanup
            ;;

        usb_names)
            usb_names "$@"
            exit $?
            ;;

        devices)
            # The stack runs: `devices` (device_tui) in it, as typed in the stack's own shell.
            # Not running: the devices the real robot's stack would use on this machine.
            if [[ -n "$(compose ps -q "$service" 2> /dev/null)" ]]; then
                local tty=() once=()
                [[ -t 0 && -t 1 ]] || { tty=(-T); once=(--once); }
                compose exec "${tty[@]}" "$service" bash -c \
                    'source "$ROS_UNDERLAY/setup.bash" && exec devices "$@"' devices "${once[@]}"
            else
                python3 "$REPO_ROOT/robot_image/six_leg_bringup/launch/six_leg_devices.py" \
                    --joints "$(setting JOINTS all)" --devices "$(setting DEVICES auto)" \
                    --launch-args "$(setting LAUNCH_ARGS '')"
                echo
                usb_names list
                echo
                echo "The stack isn't running. Once it is, type devices in its shell ($(basename "$0"))" \
                     "to start, stop or release each device."
            fi
            ;;

        exec)
            # exec [service]: another shell in a running service.
            compose exec -it "${1:-$service}" bash
            ;;

        debug)
            # The service's container without its process (same devices and mounts), e.g.
            # for the dm_tui.py / oid_tui.py tools with no ros2_control holding the ports.
            if ! docker ps --format '{{.Names}}' | grep -qx "$debug_name"; then
                compose stop "$service"
                compose run --rm -d --name "$debug_name" \
                    --entrypoint bash "$service" -c "tail -f /dev/null"
            fi
            docker exec -it "$debug_name" bash
            ;;

        up | "")
            if [[ -n "${SIX_LEG_MODE:-}" ]]; then
                local others
                others="$(other_modes)"
                if [[ -n "$others" ]]; then
                    echo "The robot stack is already running in another mode:"
                    echo "$others" | sed 's/^/  /'
                    echo "Stop it first:"
                    echo "$others" | while read -r name m; do
                        if [[ "$m" == unknown ]]; then
                            echo "  docker stop $name    (not started by these scripts)"
                        else
                            echo "  docker/scripts/$m.sh down"
                        fi
                    done | sort -u
                    exit 1
                fi
            fi
            # Not when this file's services already run here: that's just another shell.
            if [[ -z "$(compose ps -q 2> /dev/null)" ]]; then
                check_ros_domain
                # The real robot: an ASMedia USB controller (PN54's) hangs with its PCIe power saving
                # on; off until the next boot (sudo, once a boot). Starts anyway if it can't.
                if [[ "${HARDWARE:-}" == real ]]; then
                    python3 "$REPO_ROOT/robot_image/hardware/udev/asmedia.py" power || true
                fi
            fi

            if [[ "${1:-}" == "-d" ]]; then      # up -d: start and return, no shell
                compose up -d
                exit $?
            fi

            if [[ -n "$(compose ps -q "$service" 2> /dev/null)" ]]; then
                # Started from another terminal (or with up -d): leave it running on exit.
                echo "$service is already running; opening another shell in it."
                compose exec -it "$service" bash
                exit 0
            fi

            trap cleanup SIGINT
            echo "Starting the services in $(basename "$COMPOSE_FILE")..."
            compose up -d
            compose exec -it "$service" bash
            cleanup
            ;;

        *)
            compose "$mode" "$@"
            ;;
    esac
}
