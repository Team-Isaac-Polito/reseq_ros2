[![ROS2 CI/CD](https://github.com/Team-Isaac-Polito/reseq_ros2/actions/workflows/ros-ci.yaml/badge.svg)](https://github.com/Team-Isaac-Polito/reseq_ros2/actions/workflows/ros-ci.yaml)
[![CI](https://github.com/Team-Isaac-Polito/reseq_ros2/actions/workflows/ci.yaml/badge.svg)](https://github.com/Team-Isaac-Polito/reseq_ros2/actions/workflows/ci.yaml)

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

Install the tools to inspect the robot and to run the same lint and format checks as CI:

```bash
sudo apt install -y can-utils ros-humble-rviz2 curl lsb-release gnupg \
  ros-humble-ament-uncrustify ros-humble-ament-lint-cmake \
  ros-humble-ament-xmllint ros-humble-ament-cppcheck
pip3 install --user "ruff==0.17.6"
```

Keep the ruff version equal to `RUFF_VERSION` in `.github/workflows/ci.yaml`: a different version can format or lint differently from CI.

## Linting and formatting

CI (`.github/workflows/ci.yaml`) runs a **Format** and a **Lint** job on every pull request, and the **CI Gate** check fails if either of them fails. To run the same checks locally, from `ros2_ws/src`:

```bash
source /opt/ros/humble/setup.bash

# Format (fix with: ruff format . && ament_uncrustify --reformat reseq_hardware)
ruff format --check --diff .
ament_uncrustify reseq_hardware

# Lint (fix most Python issues with: ruff check --fix .)
ruff check .
ament_xmllint reseq_description reseq_hardware reseq_ros2 reseq_arm_mk2 reseq_sim
ament_lint_cmake reseq_description reseq_hardware reseq_ros2 reseq_arm_mk2 reseq_sim
ament_cppcheck reseq_hardware
```

| Language | Tool | Configuration |
|----------|------|---------------|
| Python | `ruff format`, `ruff check` (pycodestyle errors, pyflakes, import sorting) | `ruff.toml` |
| C++ | `ament_uncrustify`, `ament_cppcheck` | ROS 2 code style (`ament_code_style.cfg`) |
| CMake | `ament_lint_cmake` | ROS 2 defaults |
| XML | `ament_xmllint` | ROS 2 defaults |

Git submodules (`computer_vision`, `is_slam`, `reseq_interfaces`) are excluded: they are linted in their own repositories.

## VSCode Development Configuration

The configuration below makes the editor apply the same tools as CI: Python files are formatted and their imports sorted by ruff on save, ruff lint errors are shown inline, and C++ files are formatted with the same uncrustify configuration used by `ament_uncrustify`.

### 1. Install Recommended Extensions

```bash
code --install-extension charliermarsh.ruff
code --install-extension llvm-vs-code-extensions.vscode-clangd
code --install-extension zachflower.uncrustify
```

The ruff extension replaces the former flake8 and isort extensions: uninstall `ms-python.flake8` and `ms-python.isort` if you have them, or they will report errors that CI does not enforce.

### 2. Configure Workspace Settings

Add the following to `.vscode/settings.json` in your workspace root (`ros2_ws/`):

```json
{
    "[python]": {
        "editor.defaultFormatter": "charliermarsh.ruff",
        "editor.formatOnSave": true,
        "editor.codeActionsOnSave": {
            "source.organizeImports.ruff": "explicit"
        }
    },
    "ruff.configuration": "${workspaceFolder}/src/ruff.toml",
    "ruff.organizeImports": true,
    "[cpp]": {
        "editor.defaultFormatter": "zachflower.uncrustify",
        "editor.formatOnSave": true
    },
    "uncrustify.executablePath.linux": "/usr/bin/uncrustify",
    "uncrustify.configPath.linux": "/opt/ros/humble/lib/python3.10/site-packages/ament_uncrustify/configuration/ament_code_style.cfg",
    "C_Cpp.intelliSenseEngine": "disabled",
    "clangd.arguments": [
        "--background-index",
        "--clang-tidy",
        "--completion-style=detailed",
        "--header-insertion=iwyu",
        "--compile-commands-dir=${workspaceFolder}/build/reseq_hardware"
    ],
    "files.associations": {
        "*.h": "cpp",
        "*.hpp": "cpp"
    }
}
```

clangd needs a compilation database: build the C++ package once with

```bash
colcon build --packages-select reseq_hardware --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
```

Files are now formatted on save, and the checks of the previous section should pass without changes.

## Testing

| Package | Tests | Framework |
|---------|-------|-----------|
| `reseq_ros2` | Unit, integration and launch tests of the nodes, see [`reseq_ros2/test/README.md`](reseq_ros2/test/README.md) | pytest, `launch_testing` |
| `reseq_hardware` | CAN payload encoding, and the hardware interface against a fake module firmware on `vcan0` | gtest |
| `reseq_arm_mk2` | Cartesian controller math (IK, Jacobian, limits, modes) | pytest |

Tests are tagged by category: pytest markers in `reseq_ros2`, ctest labels in the CMake packages. CI runs each category in its own job:

| Category | Selected with | CI job |
|----------|---------------|--------|
| unit | `-m unit` / every ctest test except the `linter` and `vcan` labels | Build & Unit Tests |
| integration, launch | `-m "integration or launch"` | ROS Integration |
| simulation | `-m simulation` / `-L simulation` (Jazzy + Gazebo) | Gazebo Simulation |
| vcan | `-L vcan` (needs a `vcan0` interface) | CAN Bus (vcan) |

To run them locally, from `ros2_ws`:

```bash
colcon build --packages-select reseq_interfaces reseq_description reseq_hardware reseq_ros2 reseq_arm_mk2
source install/setup.bash

# Unit tests of every package (C++ gtests and arm tests included, linters excluded)
colcon test --packages-select reseq_ros2 reseq_hardware reseq_arm_mk2 \
  --pytest-args -m unit --ctest-args -LE "linter|vcan"

# Integration and launch tests (start real nodes, run them one package at a time)
ROS_LOCALHOST_ONLY=1 colcon test --packages-select reseq_ros2 --executor sequential \
  --pytest-args -m "integration or launch"

colcon test-result --verbose
```

The `vcan` tests drive the hardware interface over a virtual CAN FD bus, with the test playing the module firmware. They need a `vcan0` interface with a CAN FD MTU, and are skipped without it:

```bash
sudo modprobe vcan
sudo ip link add dev vcan0 type vcan
sudo ip link set vcan0 mtu 72
sudo ip link set up vcan0
colcon test --packages-select reseq_hardware --ctest-args -L vcan
```

Without `sudo`, you can run them in a private network namespace instead, where the interface exists only for that command (needs the `vcan` module and unprivileged user namespaces, e.g. WSL2):

```bash
unshare -rn bash -c 'ip link add dev vcan0 type vcan && ip link set vcan0 mtu 72 && ip link set up vcan0 &&
  colcon test --packages-select reseq_hardware --ctest-args -L vcan'
```

Set `RESEQ_REQUIRE_VCAN=1` to make them fail instead of skipping when `vcan0` is missing, as CI does.

`colcon test-result --verbose` lists each failing case with its assertion message. The full output of a package's tests is in `log/latest_test/<package>/stdout_stderr.log`.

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
