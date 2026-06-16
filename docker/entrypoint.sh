#!/bin/bash
# Entrypoint for the Pegasus Simulator + Isaac Sim 6.0.0 test container.
#
# It installs the Pegasus extension (editable) against the bind-mounted repository the first
# time the container starts, then execs the requested command. The install is cheap (an
# egg-link) and the kit-app patch in setup.py is idempotent, so re-running is harmless.
set -e

# ---------------------------------------------------------------------------
# Make the bundled ROS 2 (jazzy) libraries discoverable so the Isaac Sim ROS2
# bridge loads and the Pegasus ROS2Backend becomes available. We APPEND to the
# existing LD_LIBRARY_PATH (set by the base image) rather than replacing it.
# ---------------------------------------------------------------------------
export ROS_DISTRO="${ROS_DISTRO:-jazzy}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
export LD_LIBRARY_PATH="${LD_LIBRARY_PATH}:${ISAACSIM_PATH}/exts/isaacsim.ros2.core/${ROS_DISTRO}/lib:${ISAACSIM_PATH}/exts/isaacsim.ros2.bridge/${ROS_DISTRO}/lib"

EXT_DIR="${PEGASUS_PATH}/extensions/pegasus.simulator"
MARKER="/root/.pegasus_installed"

if [ ! -d "${EXT_DIR}" ]; then
    echo "❌ Pegasus extension not found at ${EXT_DIR}."
    echo "   Did you bind-mount the repository to ${PEGASUS_PATH}? See docker-compose.yml."
    exit 1
fi

if [ ! -f "${MARKER}" ]; then
    echo "▶ Installing Pegasus Simulator extension (editable) into Isaac Sim's Python..."
    # ISAACSIM_PATH is consumed by setup.py to patch ${ISAACSIM_PATH}/apps/isaacsim.exp.base.kit
    "${ISAACSIM_PYTHON}" -m pip install --editable "${EXT_DIR}"
    touch "${MARKER}"
    echo "✔ Pegasus Simulator installed."
fi

# If launched as an interactive shell, print a short cheat-sheet of useful commands.
if [ "$1" = "bash" ] || [ "$1" = "/bin/bash" ] || [ "$1" = "sh" ]; then
    cat <<'EOF'

──────────────────────────────────────────────────────────────────────────────
 Pegasus Simulator x Isaac Sim 6.0 - interactive shell
 The extension is installed and ROS 2 (jazzy) env is set. Try:

   /isaac-sim/runheadless.sh                          # Isaac Sim's own WebRTC streaming app
   /isaac-sim/python.sh docker/run_streaming.py       # Pegasus flying demo + WebRTC stream
   /isaac-sim/python.sh docker/smoke_test.py          # migration smoke test (headless)
   isaac_run examples/4_python_single_vehicle.py     # via the isaac_run helper (ROS env set)

 PX4 SITL is pre-built at /root/PX4-Autopilot. To fly from QGroundControl, run a PX4 example
 and connect QGroundControl (on the host) to udp://:14550:
   isaac_run examples/1_px4_single_vehicle.py

 Headless WebRTC stream of a PX4 + ROS 2 drone (connect the WebRTC client to 127.0.0.1):
   isaac_run examples/12_px4_ros2_streaming.py

 (List Isaac Sim launch scripts:  ls /isaac-sim/*.sh )
──────────────────────────────────────────────────────────────────────────────

EOF
fi

exec "$@"
