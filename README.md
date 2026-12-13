[![ROS2 CI/CD](https://github.com/Team-Isaac-Polito/reseq_ros2/actions/workflows/ros-ci.yaml/badge.svg)](https://github.com/Team-Isaac-Polito/reseq_ros2/actions/workflows/ros-ci.yaml)

# reseq_ros2

ROS2 code to control the Rese.Q robot.

## ROS Workspace Setup

Inside the folder where you want to keep your ROS workspace, run the following commands to create the workspace and clone this repository:

```bash
mkdir ros2_ws
cd ros2_ws
git clone --recursive https://github.com/Team-Isaac-Polito/reseq_ros2.git src
```

This will copy the contents of this repository inside the `ros2_ws/src` folder.

To ensure the submodules (`reseq_interfaces`, `computer_vision`) are on the latest version, run the following command inside `ros2_ws`:

```bash
cd src && git submodule update --recursive --remote && cd ..
```

In VSCode (or your editor of choice) open `ros2_ws`.

## Install Dependencies with ROSDEP

In the directory `ros2_ws` with the apt cache updated run:

On Humble:
```bash
rosdep install -iy --from-path src --rosdistro humble
```
On Jazzy (fix buggy version of rplidar):
```bash
vcs import src < src/rplidar.repos
rosdep install -iy --from-path src --rosdistro jazzy
```

## Development dependencies

Install dependencies to manually inspect and test the environment:

```bash
sudo apt install -y can-utils ros-humble-rviz2 python3-flake8 python3-flake8-blind-except python3-flake8-builtins python3-flake8-class-newline python3-flake8-comprehensions python3-flake8-deprecated python3-flake8-docstrings python3-flake8-import-order python3-flake8-quotes curl lsb-release gnupg
```

## VSCode Development Configuration

### 1. Install Recommended Extensions

Install the following extensions:

```
code --install-extension ms-python.flake8
code --install-extension ms-python.isort
code --install-extension charliermarsh.ruff
```

### 2. Configure Workspace Settings

Add the following to `.vscode/settings.json` in your workspace root (`ros2_ws/`):

```json
{
    "flake8.args": ["--config", "src/reseq_ros2/test/flake8.cfg"],
    "[python]": {
        "editor.defaultFormatter": "charliermarsh.ruff",
        "editor.formatOnSave": true,
        "editor.codeActionsOnSave": {
            "source.organizeImports": "explicit",
            "python.sortImports": "explicit"
        }
    },
    "ruff.configuration": "${workspaceFolder}/src/ruff.toml",
    "ruff.organizeImports": false,
    "C_Cpp.intelliSenseEngine": "disabled",
    "clangd.arguments": [
        "--background-index",
        "--clang-tidy",
        "--completion-style=detailed",
        "--header-insertion=iwyu"
    ],
    "files.associations": {
        "*.h": "cpp",
        "*.hpp": "cpp"
    }
}
```

The files should format correctly on save

## Testing

To execute ROS2 tests, run the following command which generates a more detailed output:

```bash
colcon test --event-handlers=console_direct+
```

---

## Jetson Orin Docker Workflow

The robot runtime on Jetson Orin Nano is managed via [reseq.sh](reseq.sh) and [docker-compose.yml](docker-compose.yml) using the `reseq:orin` image ([docker/Dockerfile.orin](docker/Dockerfile.orin)).

### Quick Start

```bash
./reseq.sh dev core    # Local workspace bind mount + incremental build, movement only
./reseq.sh dev full    # Local workspace bind mount + incremental build, core + sensors + CV + SLAM
./reseq.sh prod core   # Isolated production workspace (no fetch/build on start), movement only
./reseq.sh prod full   # Isolated production workspace (no fetch/build on start), core + sensors + CV + SLAM
```

All four commands persist the selected mode in `.env` and start the container in detached mode (`docker compose up -d`). Only one `reseq` container can run at a time, preventing concurrent access to CAN/RealSense/LIDAR hardware.

### Environments & Launch Configurations

- **`dev` (Development)**: Bind-mounts the local repository into `/ros2_ws/src` with persistent `reseq_dev_build`, `reseq_dev_install`, and `reseq_dev_log` volumes. On startup, [docker/utils/deployment/reseq_entrypoint.sh](docker/utils/deployment/reseq_entrypoint.sh) detects modified, added, deleted, or renamed source files and package/dependency changes, and incrementally rebuilds affected packages and their dependents (`colcon build --packages-above ...`) without rebuilding the Docker image.
- **`prod` (Production)**: Uses an isolated workspace in persistent Docker volumes (`reseq_prod_src`, `reseq_prod_build`, `reseq_prod_install`, `reseq_prod_log`). Startup never fetches from Git or runs `colcon build`, so the validated deployment can start without internet access.
- **`core`**: Launches `ros2 launch reseq_ros2 reseq_launch.py config_file:=reseq_mk2_can.yaml sensors:=false cv:=false`.
- **`full`**: Launches `ros2 launch reseq_ros2 reseq_launch.py config_file:=reseq_mk2_can.yaml slam:=true cv_mode:=3`.

### Management & Production Updates

```bash
./reseq.sh prod update   # Fetch origin/main + pinned submodules and incrementally build prod (rolls back on failure)
./reseq.sh build         # Rebuild the reseq:orin Docker image
./reseq.sh start         # Start the mode persisted in .env
./reseq.sh stop          # Gracefully stop the container (SIGTERM -> ROS 2 shutdown)
./reseq.sh restart       # Restart the container
./reseq.sh status        # Show persisted configuration and container status
./reseq.sh health        # Report STARTING (exit 1), READY (exit 0) or FAILED (exit 2)
./reseq.sh logs          # Follow container logs
./reseq.sh shell         # Open an interactive bash shell inside the running container
```

You can also run `docker compose up -d` directly once `.env` is configured (see [.env.example](.env.example)), or override via environment variables:

```bash
COMPOSE_PROFILES=prod RESEQ_MODE=full docker compose up -d
```

The image is built from the current checkout (`COPY . /ros2_ws/src/` in [docker/Dockerfile.orin](docker/Dockerfile.orin)), not by cloning inside the build. The `.git` directory is kept in the image so the production update can still fetch `origin/main` and restore pinned submodules in the persistent `reseq_prod_src` volume. On the first production start, Docker seeds the empty named volumes from that image content.

### Health & Readiness

`./reseq.sh health` asks the running container's `controller_manager` and reports one of:

- **STARTING** (exit 1): the container is running but `ros2_control` or expected controllers are still converging. The state becomes FAILED after `RESEQ_HEALTH_TIMEOUT` (default 120 s).
- **READY** (exit 0): the hardware component is active and all controllers expected from the selected robot configuration are active.
- **FAILED** (exit 2): the container exited, is crash-looping, a controller/hardware component is in `error`/`finalized`, or the readiness timeout elapsed.

The same check is exposed as the container healthcheck.

### Production Backups & Rollback

Before touching `src`, `build` or `install`, `prod update` writes a snapshot (source commit, package list, build and install trees) to the persistent `reseq_prod_backups` volume. After a successful update the snapshot is kept as a verified backup and older snapshots are pruned (`RESEQ_BACKUP_RETAIN`, default 3).

If an update fails, the previous deployment is restored and verified by sourcing the restored workspace and resolving `reseq_ros2`. If the updater is killed during compilation, the next `prod update` detects the incomplete snapshot and restores it before doing anything else. Recovery is only marked complete after the restored workspace passes the same verification.

### Concurrent Operation Locking

`./reseq.sh` serializes management commands with `flock` on the host. Inside the containers, the entrypoint holds a shared lock on a volume shared with the updater, and `prod update` takes an exclusive lock. Starting or restarting the robot while an update is modifying `src`, `build` or `install` therefore fails with a clear message instead of racing the updater.

### Incremental Builds & Image Rebuilds

The dev entrypoint and production updater detect modified/added/deleted/renamed files, new packages, removed or renamed packages, and `package.xml` dependency changes. Removed/renamed packages also have their stale `build/<pkg>` and `install/<pkg>` artifacts deleted.

Code, launch, configuration and package-source changes can be applied with `./reseq.sh prod update`. An **image rebuild is required** when:

- `docker/Dockerfile.orin` or its base image changes,
- `docker-compose.yml` or the deployment scripts change (they are baked into the image),
- new system/ROS dependencies are introduced that are not already installed in the runtime image.

The updater checks changed dependencies with `rosdep check`. If they are already satisfied it continues incrementally; otherwise it aborts with exit code 42, rolls back, and asks you to run `./reseq.sh build` followed by `./reseq.sh prod update`. Dependencies are never installed only inside the temporary updater container, because that would not make them available at runtime.

### Launch Parameter Overrides

`reseq_launch.py` arguments can be overridden from `.env` without editing scripts or rebuilding the image. Use `RESEQ_<UPPER_CASE_ARGUMENT>=<value>`, for example:

```bash
RESEQ_PASSIVE_YAW=true
RESEQ_ARM=false
RESEQ_MAP_FILE=/ros2_ws/maps/map.yaml
RESEQ_ARM_MAX_CARTESIAN_VEL=0.5
```

The entrypoint converts these to `passive_yaw:=true`, `arm:=false`, and so on. Empty values keep the launch-file defaults; `core`/`full` still provide their usual base values. Supported names are the arguments declared by [reseq_launch.py](reseq_ros2/launch/reseq_launch.py) (for example `arm`, `sensors`, `cv`, `cv_mode`, `slam`, `slam_mode`, `map_file`, `passive_yaw`, `use_moveit`, `launch_yaw_controllers`, `launch_pitch_controllers`).

---

## Gazebo Simulation

We use **Gazebo Harmonic (gz-sim)** with **ROS 2 Jazzy** via `ros_gz_sim`. The simulation runs in a separate Docker container so it doesn't conflict with the Humble robot workspace.

### Quick Start (Docker)

From the `ros2_ws` folder, run the following commands to build and run the Gazebo simulation:

```bash
docker build -t reseq-gazebo -f src/docker/Dockerfile.gazebo src
```

Run the simulation for native Linux with:

```bash
xhost +local:docker
docker run --rm --net=host --privileged \
  -e DISPLAY=$DISPLAY -e QT_X11_NO_MITSHM=1 \
  -e GAZEBO_WORLD=simple_course.world \
  -e LAUNCH_SIM=true -e LAUNCH_RVIZ=false \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  -it reseq-gazebo
```

or WSL with:

```bash
docker run --rm --net=host --privileged \
  -e DISPLAY=$DISPLAY -e QT_X11_NO_MITSHM=1 \
  -e GAZEBO_WORLD=simple_course.world \
  -e LAUNCH_SIM=true -e LAUNCH_RVIZ=false \
  -v /mnt/wslg/.X11-unix/X0:/tmp/.X11-unix/X0 \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  -it reseq-gazebo
```

---

## Project Structure

```
src/
├── reseq_ros2/           # Core Python nodes (ftl_controller, scaler, autonomy_coordinator, detector, ...)
├── reseq_description/    # URDF/xacro, configs, ros2_control descriptions
├── reseq_hardware/       # C++ ros2_control hardware interface (CAN bus)
├── reseq_arm_mk2/        # Cartesian arm control for MK2
├── reseq_sim/            # Gazebo simulation (worlds, launch, arena models)
├── reseq_interfaces/     # Custom ROS 2 messages/services (submodule)
├── computer_vision/      # CV pipeline (submodule)
├── is_slam/              # SLAM utilities (is_geotiff, is_map_tools, is_nav_msgs)
└── docker/               # Dockerfiles (gazebo, orin)
```
