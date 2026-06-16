#!/usr/bin/env python
"""
| File: 12_px4_ros2_streaming.py
| Author: Kevin Corvisier (kevincorvisier.contact@gmail.com)
| License: BSD-3-Clause. Copyright (c) 2026, Kevin Corvisier. All rights reserved.
| Description: Headless example that streams the simulation over WebRTC while running a single
| multirotor controlled by PX4 (MAVLink / QGroundControl) AND publishing sensor/state data to
| ROS 2 topics at the same time.
|
| This is meant to be run headless (e.g. inside the Isaac Sim container) and viewed from the
| Isaac Sim WebRTC Streaming Client:
|
|     isaac_run examples/12_px4_ros2_streaming.py
|
| The WebRTC livestream is enabled by this script (no need for runheadless.sh): connect the
| WebRTC Streaming Client to the host (127.0.0.1 locally) on signal port 49100 / stream port 47998.
"""

# Imports to start Isaac Sim from this script
import os
import carb
from isaacsim import SimulationApp

# NvStreamer (the WebRTC streaming SDK) writes .etli trace logs to the current working directory.
# Redirect the cwd to a (git-ignored) "logs" folder so they don't clutter the source tree.
_LOG_DIR = os.path.join(
    os.environ.get("PEGASUS_PATH", os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), "logs"
)
os.makedirs(_LOG_DIR, exist_ok=True)
os.chdir(_LOG_DIR)

# Start Isaac Sim using its STREAMING experience - the same kit that runheadless.sh /
# isaac-sim.streaming.sh launch (isaacsim.exp.full.streaming.kit). This experience wires up the
# full WebRTC capture/encode pipeline; enabling the livestream extension on the default base
# experience is NOT enough and leaves the client black.
# Note: this simulation app must be instantiated right after the SimulationApp import.
STREAMING_EXPERIENCE = "/isaac-sim/apps/isaacsim.exp.full.streaming.kit"

# Stream resolution. Lower = smoother (less GPU load per frame -> the sim keeps up with real time,
# so the stream is less laggy and the RTX image converges instead of staying blurry); higher =
# sharper but heavier. 1280x720 is a good balance on a laptop GPU; raise to 1920x1080 only if your
# GPU sustains it.
STREAM_WIDTH, STREAM_HEIGHT = 1280, 720
CONFIG = {"width": STREAM_WIDTH, "height": STREAM_HEIGHT, "headless": True}

if os.path.isfile(STREAMING_EXPERIENCE):
    simulation_app = SimulationApp(CONFIG, experience=STREAMING_EXPERIENCE)
else:
    print(f"[WARN] Streaming experience not found at {STREAMING_EXPERIENCE}; using default experience.", flush=True)
    simulation_app = SimulationApp(CONFIG)

# -----------------------------------------------------------------------------
# Configure the WebRTC stream ports (match the WebRTC Streaming Client tutorial) and enable the
# ROS 2 bridge. The streaming experience already enables WebRTC; enabling it here is an idempotent
# safety net (and covers the fallback to the default experience).
# -----------------------------------------------------------------------------
from isaacsim.core.utils.extensions import enable_extension

simulation_app.set_setting("/exts/omni.kit.livestream.app/primaryStream/signalPort", 49100)
simulation_app.set_setting("/exts/omni.kit.livestream.app/primaryStream/streamPort", 47998)
enable_extension("omni.kit.livestream.webrtc")
enable_extension("isaacsim.ros2.bridge")

# Give the streaming/ROS 2 stack a few frames to come up before building the scene.
for _ in range(60):
    simulation_app.update()

print("\n==== WebRTC livestream ready ====", flush=True)
print("Connect the Isaac Sim WebRTC Streaming Client to this host (e.g. 127.0.0.1).\n", flush=True)

# -----------------------------------
# The actual script should start here
# -----------------------------------
import omni.timeline
from isaacsim.core.api.world import World

# Import the Pegasus API for simulating drones
from pegasus.simulator.params import ROBOTS, SIMULATION_ENVIRONMENTS
from pegasus.simulator.logic.backends.px4_mavlink_backend import PX4MavlinkBackend, PX4MavlinkBackendConfig
from pegasus.simulator.logic.backends.ros2_backend import ROS2Backend
from pegasus.simulator.logic.graphical_sensors.monocular_camera import MonocularCamera
from pegasus.simulator.logic.vehicles.multirotor import Multirotor, MultirotorConfig
from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface

# Auxiliary scipy module
from scipy.spatial.transform import Rotation


class PegasusApp:
    """
    A class that serves as an example on how to stream a PX4 + ROS 2 multirotor simulation over WebRTC.
    """

    def __init__(self):
        """
        Method that initializes the PegasusApp and is used to setup the simulation environment.
        """

        # Acquire the timeline that will be used to start/stop the simulation
        self.timeline = omni.timeline.get_timeline_interface()

        # Start the Pegasus Interface
        self.pg = PegasusInterface()

        # Keep physics at the PX4 rate (250 Hz) but cap rendering at 30 Hz: a streamed frame then
        # only has to render within 1/30 s instead of 1/60 s, which keeps the simulation real-time
        # (and the PX4 lockstep smooth) on a modest GPU. Raise rendering_dt to 1/60 for smoother
        # video if your GPU can sustain it.
        self.pg.set_world_settings(physics_dt=1.0 / 250.0, rendering_dt=1.0 / 30.0)

        # Acquire the World, i.e., the singleton that controls the physics, spawning assets, etc.
        self.pg._world = World(**self.pg._world_settings)
        self.world = self.pg.world

        # Launch one of the worlds provided by NVIDIA
        self.pg.load_environment(SIMULATION_ENVIRONMENTS["Curved Gridroom"])

        # Create the multirotor configuration with BOTH a PX4 and a ROS 2 backend:
        #  - PX4MavlinkBackend: launches PX4 SITL and exposes MAVLink (controllable from QGroundControl)
        #  - ROS2Backend: publishes the vehicle sensors/state to ROS 2 topics
        config_multirotor = MultirotorConfig()
        config_multirotor.backends = [
            PX4MavlinkBackend(config=PX4MavlinkBackendConfig()),
            ROS2Backend(vehicle_id=0, config={
                "namespace": "drone",
                "pub_sensors": True,
                "pub_graphical_sensors": True,
                "pub_state": True,
                "pub_tf": False,
                "sub_control": False,
            }),
        ]
        config_multirotor.graphical_sensors = [MonocularCamera("camera", config={"update_rate": 60.0})]

        # Spawn the vehicle in the world
        Multirotor(
            "/World/quadrotor",
            ROBOTS["Iris"],
            0,
            [0.0, 0.0, 0.07],
            Rotation.from_euler("XYZ", [0.0, 0.0, 0.0], degrees=True).as_quat(),
            config=config_multirotor,
        )

        # Reset the simulation environment so that all articulations (aka robots) are initialized
        self.world.reset()

    def run(self):
        """
        Method that implements the application main loop, where the physics steps are executed.
        """

        # Start the simulation
        self.timeline.play()

        # The "infinite" loop
        while simulation_app.is_running():
            simulation_app.update()

        # Cleanup and stop
        carb.log_warn("PegasusApp Simulation App is closing.")
        self.timeline.stop()
        simulation_app.close()


def main():

    # Instantiate the template app
    pg_app = PegasusApp()

    # Run the application loop
    pg_app.run()


if __name__ == "__main__":
    main()
