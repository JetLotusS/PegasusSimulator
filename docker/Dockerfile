# Dockerfile for testing the Pegasus Simulator on Isaac Sim 6.0.0
#
# This image extends the official NVIDIA Isaac Sim 6.0.0 container and installs the
# Pegasus Simulator extension (in editable mode) so it can be tested both as a standalone
# Python app and as an Isaac Sim extension.
#
# The repository itself is NOT copied into the image. Instead it is bind-mounted at runtime
# (see docker-compose.yml) at /root/PegasusSimulator, and the editable install is performed
# by the entrypoint against that mount. This keeps the image small and lets you iterate on
# the migration without rebuilding.
FROM nvcr.io/nvidia/isaac-sim:6.0.0

# The Isaac Sim 6.0 image runs as a non-root user by default, which breaks apt-get and writing
# to /root. Switch to root for both the build and the container runtime (this is a local test
# container, so running as root is acceptable and keeps the /root-based paths below valid).
USER root

# Isaac Sim lives at /isaac-sim inside the official image. The Pegasus setup.py expects the
# ISAACSIM_PATH environment variable to locate (and patch) the kit app file.
#
# OMNI_KIT_ALLOW_ROOT=1: Kit refuses to run as root unless this is set. We run as root (above)
# so apt and the /root-based paths work; runheadless.sh / kit launchers need this flag too
# (SimulationApp already passes --allow-root internally, which is why python.sh scripts worked).
ENV ISAACSIM_PATH=/isaac-sim \
    ISAACSIM_PYTHON=/isaac-sim/python.sh \
    PEGASUS_PATH=/root/PegasusSimulator \
    ACCEPT_EULA=Y \
    PRIVACY_CONSENT=Y \
    OMNI_KIT_ACCEPT_EULA=YES \
    OMNI_KIT_ALLOW_ROOT=1

# git is a convenience for debugging inside the container (the repo itself is bind-mounted,
# not cloned). Don't let a transient apt failure block the build.
RUN (apt-get update && apt-get install -y --no-install-recommends git \
        && rm -rf /var/lib/apt/lists/*) \
    || echo "WARN: apt-get failed; continuing without git"

# ---------------------------------------------------------------------
# PX4-Autopilot v1.14.4 SITL - built INTO the image so the PX4 examples /
# extension backend can auto-launch it and QGroundControl can connect.
#
# Built with gcc-12/g++-12: PX4 v1.14 does NOT compile with the image's default GCC 13
# (Ubuntu 24.04 stopped leaking <cstdint> transitively -> "'uint8_t' was not declared").
# libstdc++-12 still has the transitive include, so g++-12 builds v1.14.4 unchanged.
#
# Installed at /root/PX4-Autopilot to match configs.yaml's `px4_dir: ~/PX4-Autopilot`.
# NOTE: do not bind/volume-mount over /root/PX4-Autopilot in docker-compose, or this
# baked-in build gets shadowed.
# ---------------------------------------------------------------------
ARG PX4_REPO=https://github.com/PX4/PX4-Autopilot.git
ARG PX4_TAG=v1.14.4
ENV PX4_DIR=/root/PX4-Autopilot

RUN apt-get update && apt-get install -y --no-install-recommends \
        git make cmake ninja-build build-essential gcc-12 g++-12 \
        python3 python3-pip python3-dev libeigen3-dev ca-certificates \
    && rm -rf /var/lib/apt/lists/* \
    && (python3 -m pip install --no-cache-dir --break-system-packages \
            kconfiglib jinja2 empy==3.3.4 jsonschema pyros-genmsg packaging toml numpy future pyyaml \
        || python3 -m pip install --no-cache-dir \
            kconfiglib jinja2 empy==3.3.4 jsonschema pyros-genmsg packaging toml numpy future pyyaml) \
    && git clone --depth 1 --branch ${PX4_TAG} ${PX4_REPO} ${PX4_DIR} \
    && cd ${PX4_DIR} \
    && git submodule update --init --recursive \
    && CC=gcc-12 CXX=g++-12 DONT_RUN=1 make px4_sitl_default \
    && rm -rf ${PX4_DIR}/build/px4_sitl_default/external

# ---------------------------------------------------------------------
# isaac_run helper - launch Isaac Sim / run scripts with Isaac's bundled Python and the
# bundled ROS 2 bridge environment configured (mirrors the Pegasus docs' isaac_run).
# ---------------------------------------------------------------------
COPY isaac_run /usr/local/bin/isaac_run
RUN chmod +x /usr/local/bin/isaac_run

# The entrypoint performs the editable install (idempotently) and then runs whatever command
# is passed to the container.
COPY entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

WORKDIR /root/PegasusSimulator

ENTRYPOINT ["/entrypoint.sh"]
