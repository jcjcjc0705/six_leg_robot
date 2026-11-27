# The feature-layer image (docker/scripts/dev.sh, experiment.sh): the robot image plus what feature
# programs and analysis need beyond it. The robot image only reads and writes hardware (and runs
# the simulated motors: it has onnxruntime for those, which the policies use too)
# (docs/ARCHITECTURE.md 11). Rebuild after rebuilding the robot image:
#   docker/scripts/dev.sh build
ARG BASE_IMAGE=six_leg_robot:local
FROM ${BASE_IMAGE}

# experiment_compare's plots.
RUN apt-get update && apt-get install -y --no-install-recommends python3-matplotlib && \
    rm -rf /var/lib/apt/lists/*
