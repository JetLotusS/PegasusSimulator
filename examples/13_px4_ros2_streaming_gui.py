#!/usr/bin/env python
"""
| File: 13_px4_ros2_streaming_gui.py
| Author: Kevin Corvisier (kevincorvisier.contact@gmail.com)
| License: BSD-3-Clause. Copyright (c) 2026, Kevin Corvisier. All rights reserved.
| Description: Same PX4 + ROS 2 scene as 12_px4_ros2_streaming.py, but meant to run INSIDE a full
| Isaac Sim streaming app so the **whole editor UI** is streamed (not just the viewport).
|
| Unlike a standalone example, this script does NOT create a SimulationApp and has NO run loop -
| the Isaac Sim app already provides both. It is launched with kit's --exec from the streaming app:
|
|     /isaac-sim/runheadless.sh --allow-root \
|         --ext-folder /root/PegasusSimulator/extensions --enable pegasus.simulator \
|         --exec /root/PegasusSimulator/examples/13_px4_ros2_streaming_gui.py \
|         --/exts/omni.kit.livestream.app/primaryStream/signalPort=49100 \
|         --/exts/omni.kit.livestream.app/primaryStream/streamPort=47998
|
| Then connect the Isaac Sim WebRTC Streaming Client to 127.0.0.1 - you get the full editor UI with
| the Pegasus scene already set up. Running this file standalone (python.sh / isaac_run) will fail,
| because it relies on an already-running Isaac Sim app.
"""

import asyncio

import carb
import omni.timeline

from isaacsim.core.utils.extensions import enable_extension

from pegasus.simulator.params import ROBOTS, SIMULATION_ENVIRONMENTS
from pegasus.simulator.logic.backends.px4_mavlink_backend import PX4MavlinkBackend, PX4MavlinkBackendConfig
from pegasus.simulator.logic.backends.ros2_backend import ROS2Backend
from pegasus.simulator.logic.graphical_sensors.monocular_camera import MonocularCamera
from pegasus.simulator.logic.vehicles.multirotor import Multirotor, MultirotorConfig
from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface

from scipy.spatial.transform import Rotation

# The ROS 2 bridge may not be part of the streaming experience by default; enable it.
enable_extension("isaacsim.ros2.bridge")


async def build_scene():
    """
    Method that builds the PX4 + ROS 2 multirotor scene inside the already-running Isaac Sim app.

    It mirrors the Pegasus extension widget's flow (which is the proven way to set things up in
    app/GUI mode): load the environment with force_clear=True (this creates the stage AND
    initializes the physics simulation context via initialize_simulation_context_async - a plain
    synchronous World()+reset() leaves the physics interface uninitialized in app mode), then spawn
    the vehicle and run the async reset/stop init cycle, and finally auto-start the timeline.
    """

    pg = PegasusInterface()

    # Keep physics at the PX4 rate (250 Hz); cap rendering at 60 Hz so the stream stays real-time
    # on a modest GPU (raise to 1/60 if your GPU sustains it).
    pg.set_world_settings(physics_dt=1.0 / 250.0, rendering_dt=1.0 / 60.0)

    # App-mode world setup: create a fresh stage, initialize the physics simulation context, and
    # load one of the worlds provided by NVIDIA. force_clear=True is what makes this work in an app.
    await pg.load_environment_async(SIMULATION_ENVIRONMENTS["Curved Gridroom"], force_clear=True)
    world = pg.world

    # PX4 (control via QGroundControl) + ROS 2 (sensor/state topics) backends on the same vehicle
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

    spawned_vehicle = Multirotor(
        "/World/quadrotor",
        ROBOTS["Iris"],
        0,
        [0.0, 0.0, 0.07],
        Rotation.from_euler("XYZ", [0.0, 0.0, 0.0], degrees=True).as_quat(),
        config=config_multirotor,
    )

    # Initialize the articulations through the async reset/stop cycle (same as the widget). The
    # _initializing flag prevents the brief 'playing' event during reset_async from launching PX4
    # before we are ready.
    spawned_vehicle._initializing = True
    await world.reset_async()
    await world.stop_async()
    spawned_vehicle._initializing = False

    # Auto-start the simulation (there is no user to press Play in this scripted flow). This fires a
    # fresh 'playing' event that starts the backends (PX4 launches, ROS 2 publishers come up).
    omni.timeline.get_timeline_interface().play()
    carb.log_warn("Pegasus PX4 + ROS 2 scene ready - full GUI is being streamed over WebRTC.")


# Schedule the build on the app's asyncio loop (kit's --exec runs this at startup; the app then
# drives both the event loop and the render/stream loop).
asyncio.ensure_future(build_scene())
