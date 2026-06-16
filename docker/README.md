# Testing Pegasus Simulator on Isaac Sim 6.0.0 with Docker

This folder provides a containerized environment for testing the Isaac Sim 6.0.0 migration of the
Pegasus Simulator, built on top of the official `nvcr.io/nvidia/isaac-sim:6.0.0` image.

It exposes a single service, **`pegasus-shell`** — an interactive container with the Pegasus
extension installed, PX4 SITL pre-built, the ROS 2 bridge configured, and an `isaac_run` helper.
You launch everything (examples, PX4, WebRTC streaming) manually from its shell.

## Prerequisites

- NVIDIA GPU + driver on the host
- [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html)
- Docker with the Compose plugin
- The base image available locally:
  ```bash
  docker pull nvcr.io/nvidia/isaac-sim:6.0.0   # requires `docker login nvcr.io`
  ```

## What's in the image

- Extends the Isaac Sim 6.0.0 image and runs as root with `OMNI_KIT_ALLOW_ROOT=1`.
- Bind-mounts this repository (the parent of `docker/`) at `/root/PegasusSimulator`, so your local
  edits are used directly — no rebuild needed when you change the migration code.
- On first start, the entrypoint runs `python.sh -m pip install --editable` on the extension (and
  patches the kit app to enable `isaacsim.replicator.agent.core`, used by the people subsystem),
  and sets the bundled ROS 2 (jazzy) environment so the Pegasus `ROS2Backend` works.
- **PX4-Autopilot v1.14.4** is pre-built at `/root/PX4-Autopilot` (built with gcc-12 to work around
  the GCC-13/Ubuntu-24.04 incompatibility). Build a different version with
  `docker compose build --build-arg PX4_TAG=vX.Y.Z`.
- An `isaac_run` helper on `PATH`.

## Build

```bash
cd docker
docker compose build        
```

## Open the shell

```bash
cd docker
docker compose run --rm pegasus-shell
```

The entrypoint installs the extension and sets the ROS 2 env, then drops you at a bash prompt with
a short cheat-sheet. Run everything from there.

## Running things from the shell

### Standalone examples

```bash
isaac_run examples/4_python_single_vehicle.py      
```

### PX4 + QGroundControl

PX4 is pre-built and auto-launches via the default `PX4MavlinkBackend`:

```bash
isaac_run examples/1_px4_single_vehicle.py
```

Pegasus opens a MAVLink server on `tcpin:localhost:4560` (+ vehicle id), launches PX4, and PX4 in
turn broadcasts a ground-station MAVLink link on **UDP 14550**. Run QGroundControl **on the host** —
because the container uses host networking it auto-connects to `udp://:14550`, and you can arm/fly.

### Headless WebRTC stream (PX4 + ROS 2)

```bash
isaac_run examples/12_px4_ros2_streaming.py
```

This example enables the WebRTC stream itself (using the same `isaacsim.exp.full.streaming.kit`
experience that `runheadless.sh` uses), so plain `isaac_run` is enough. Connect the **Isaac Sim
WebRTC Streaming Client** to `127.0.0.1` (signal 49100 / stream 47998) to watch; QGroundControl
auto-connects on UDP 14550, and ROS 2 topics publish under `/drone…`.

> **Local vs remote IP** (common black-screen / "Got stop event while waiting for client
> connection" cause): when the client runs on the *same machine*, connect to `127.0.0.1` and do
> **not** set a public IP. Setting `publicIp` to your external (ifconfig.me) address while
> connecting locally makes the WebRTC media candidate unroutable, so the session tears down. Only
> set `publicIp` for a *remote* client, and then open UDP 47998 + TCP 49100 to that address.

### Full Isaac Sim GUI over WebRTC (extension mode)

Standalone scripts (`SimulationApp`) stream only the viewport. To get the **full editor UI**, run
Isaac Sim in app mode (`runheadless.sh`) with the Pegasus extension enabled.

**Driven manually via the widget** — spawn the vehicle from the Pegasus widget, set the PX4 path,
press Play:

```bash
/isaac-sim/runheadless.sh --allow-root \
  --ext-folder /root/PegasusSimulator/extensions \
  --enable pegasus.simulator \
  --/exts/omni.kit.livestream.app/primaryStream/signalPort=49100 \
  --/exts/omni.kit.livestream.app/primaryStream/streamPort=47998
```

**Driven by a script** — auto-build the PX4 + ROS 2 scene with kit's `--exec` (the script must be
written for app mode: no `SimulationApp`, async build — see `examples/13_px4_ros2_streaming_gui.py`).
The extra render-resolution / rate-limit flags keep it real-time, since rendering the whole editor
UI + RTX viewport is GPU-heavy:

```bash
/isaac-sim/runheadless.sh --allow-root \
  --ext-folder /root/PegasusSimulator/extensions --enable pegasus.simulator \
  --exec /root/PegasusSimulator/examples/13_px4_ros2_streaming_gui.py \
  --/app/renderer/resolution/width=1280 --/app/renderer/resolution/height=720 \
  --/app/runLoops/main/rateLimitEnabled=true --/app/runLoops/main/rateLimitFrequency=30 \
  --/exts/omni.kit.livestream.app/primaryStream/signalPort=49100 \
  --/exts/omni.kit.livestream.app/primaryStream/streamPort=47998
```

A bare Isaac Sim stream with no Pegasus scene is just `/isaac-sim/runheadless.sh --allow-root`.

> Full-GUI streaming renders the entire editor and is much heavier than the viewport-only
> standalone stream (`examples/12_px4_ros2_streaming.py`). On a modest/laptop GPU, prefer the
> standalone example unless you specifically need the editor panels.

## `isaac_run` helper

Configures the bundled ROS 2 environment and runs a script with Isaac Sim's Python:

```bash
isaac_run <script>.py [args]   # run a standalone script
isaac_run --<flags>            # pass flags to the Isaac Sim launcher
isaac_run                      # launch the headless WebRTC streaming app
```

## Notes

- **ROS 2 bridge**: the entrypoint appends the bundled ROS 2 (jazzy) libraries to
  `LD_LIBRARY_PATH` and sets `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`, so the Isaac Sim ROS2 bridge
  loads and `ROS2Backend` is available (this fixes the `librmw_implementation.so` /
  `ROS2 Bridge startup failed` errors). Override `ROS_DISTRO` / `RMW_IMPLEMENTATION` in the service
  environment if your setup differs.
- Isaac Sim caches are kept in named volumes, so the first run is slow (shader/asset warmup) and
  later runs are much faster.
- Asset-heavy steps (loading NVIDIA environments, default ground plane) need network access to the
  Nucleus asset server.
- NvStreamer writes `.etli` trace logs to the working directory during streaming; the streaming
  example `chdir`s into a git-ignored `logs/` folder so they don't clutter the source tree.
