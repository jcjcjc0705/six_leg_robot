# Build and flash environment for the MANGO X4 board's firmware (RP2350B): the Arm toolchain, pico-sdk and
# picotool, at fixed versions, so nothing is installed on the host. firmware.sh builds and uses it.
FROM ubuntu:24.04

ARG PICO_SDK_VERSION=2.1.1
ARG PICOTOOL_VERSION=2.1.1

RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
        build-essential ca-certificates cmake gcc-arm-none-eabi git libnewlib-arm-none-eabi \
        libstdc++-arm-none-eabi-newlib libusb-1.0-0-dev ninja-build pkg-config python3 && \
    rm -rf /var/lib/apt/lists/*

# pico-sdk with tinyusb only (USB serial); the Wi-Fi, Bluetooth and TLS submodules aren't used.
RUN git clone --depth 1 --branch ${PICO_SDK_VERSION} https://github.com/raspberrypi/pico-sdk.git /opt/pico-sdk && \
    git -C /opt/pico-sdk submodule update --init --depth 1 lib/tinyusb
ENV PICO_SDK_PATH=/opt/pico-sdk

# picotool: pico-sdk uses it to make the .uf2, firmware.sh to flash over USB.
RUN git clone --depth 1 --branch ${PICOTOOL_VERSION} https://github.com/raspberrypi/picotool.git /tmp/picotool && \
    cmake -S /tmp/picotool -B /tmp/picotool/build -G Ninja -DCMAKE_BUILD_TYPE=Release && \
    cmake --build /tmp/picotool/build && cmake --install /tmp/picotool/build && \
    rm -rf /tmp/picotool

WORKDIR /fw
