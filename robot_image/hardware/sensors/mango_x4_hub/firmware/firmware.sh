#!/bin/bash
# The MANGO X4 board's firmware, built and flashed in a container (Dockerfile): the host needs docker only.
#   firmware.sh build             the image if it isn't there, then the firmware: build/<target>.uf2
#   firmware.sh flash [target]    flash build/<target>.uf2 (default gps_bridge) over USB and start it; the
#                                 board in BOOTSEL, or running our firmware (picotool reboots it into BOOTSEL)
#   firmware.sh info              what picotool sees on USB
set -euo pipefail
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
IMAGE=mango_x4_fw:local

image() {
    docker image inspect "$IMAGE" &> /dev/null || docker build -t "$IMAGE" "$DIR"
}
run() {     # as this user: the build files stay theirs
    docker run --rm -u "$(id -u):$(id -g)" -v "$DIR:/fw" "$IMAGE" "$@"
}
usb() {     # USB devices (character major 189) for picotool, not the whole of /dev
    docker run --rm --device-cgroup-rule='c 189:* rmw' -v /dev/bus/usb:/dev/bus/usb -v "$DIR:/fw" "$IMAGE" "$@"
}

case "${1:-}" in
    build)
        image
        run bash -c 'cmake -S . -B build -G Ninja > /dev/null && cmake --build build'
        ;;
    flash)
        image
        target="${2:-gps_bridge}"
        [[ -f "$DIR/build/$target.uf2" ]] || { echo "no build/$target.uf2: firmware.sh build first" >&2; exit 1; }
        # Two containers: picotool can reboot our firmware into BOOTSEL, but then can't find the board
        # again (no udev in a container to tell libusb it came back). Already in BOOTSEL: no harm.
        usb picotool reboot -f -u > /dev/null 2>&1 || true
        sleep 2
        if ! usb picotool load -x "build/$target.uf2"; then
            echo "Not flashed. If the board runs other firmware: hold BOOTSEL while plugging it in (or press" \
                 "RESET with BOOTSEL held), then run this again." >&2
            exit 1
        fi
        ;;
    info)
        image
        usb picotool info -a
        ;;
    *)
        sed -n '2,6p' "$0" | sed 's/^# \{0,1\}//'
        exit 1
        ;;
esac
