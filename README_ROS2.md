# RAST corridor planning — ROS 2 Humble

This branch ports the original ROS 1 RAST corridor planning implementation to ROS 2 Humble. The original implementation is maintained on `main`. The DSP mapping algorithm is retained at the original RAST-specific submodule revision.

## Requirements and dependency revisions

- Ubuntu 22.04, ROS 2 Humble, a C++17 compiler, CMake, Git, colcon and rosdep.
- ROS 2 message interfaces and system libraries declared in `package.xml`.

| Dependency | Repository | Tested source revision |
| --- | --- | --- |
| DSP-map | [g-ch/DSP-map](https://github.com/g-ch/DSP-map) | `47c9abf2c239119e21e4b9c73d1ecbbff4b79f74` (RAST submodule) |
| OSQP | [osqp/osqp](https://github.com/osqp/osqp) | `0dd00a578cf1c2691c5c379965d504c75bf6cfad` (`v0.6.3`) |
| Munkres | [saebyn/munkres-cpp](https://github.com/saebyn/munkres-cpp) | `61086fcf5b3a8ad4bda578cdc2d1dca57b548786` |
| decomp_ros_msgs | [pastaKarvouna99/decomp_ros_msgs](https://github.com/pastaKarvouna99/decomp_ros_msgs) | `749cfc967cb073e1eefd2597d486407a7bc46438` |

**Important:** RAST uses the legacy OSQP 0.6.x C API. OSQP 1.x is incompatible. Do not overwrite another OSQP installation; explicitly select the 0.6.3 build directory when building RAST.

## 1. Prepare a workspace

The commands below use Bash in an environment where ROS 2 Humble is installed. Start a fresh shell without sourcing other ROS workspaces. In a container, adjust `sudo` as appropriate.

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install -y build-essential cmake git python3-colcon-common-extensions python3-rosdep

mkdir -p ~/rast_ws/src ~/rast_ws/deps
cd ~/rast_ws/src

git clone -b ros2-humble https://github.com/pastaKarvouna99/RAST_corridor_planning.git
# The original DSP submodule URL uses SSH. Use HTTPS for this command.
git -C RAST_corridor_planning \
    -c url.https://github.com/.insteadOf=git@github.com: \
    submodule update --init --recursive

git clone https://github.com/pastaKarvouna99/decomp_ros_msgs.git
git -C decomp_ros_msgs checkout 749cfc967cb073e1eefd2597d486407a7bc46438
```

If a repository is private, authenticate with an account that has access. Confirm the DSP submodule revision using `git -C RAST_corridor_planning submodule status`.

## 2. Build OSQP 0.6.3

Build OSQP separately from the ROS workspace packages. Use its build-tree CMake configuration rather than installing it globally.

```bash
cd ~/rast_ws/deps
git clone https://github.com/osqp/osqp.git
git -C osqp checkout 0dd00a578cf1c2691c5c379965d504c75bf6cfad
git -C osqp submodule update --init --recursive

cmake -S osqp -B osqp/build \
    -DDFLOAT=OFF -DDLONG=ON \
    -DENABLE_MKL_PARDISO=ON -DUNITTESTS=OFF \
    -DPRINTING=ON -DPROFILING=ON -DCTRLC=ON
cmake --build osqp/build --parallel 4

test -f osqp/build/osqp-config.cmake
```

The flags reproduce the recorded OSQP configuration on the development machine. Leave `EMBEDDED` undefined. The legacy build exports `osqp::osqp` from `osqp/build/osqp-config.cmake`. Keep the OSQP source and build directories available for subsequent RAST builds and execution.

## 3. Build and install Munkres locally

```bash
cd ~/rast_ws/deps
git clone https://github.com/saebyn/munkres-cpp.git
git -C munkres-cpp checkout 61086fcf5b3a8ad4bda578cdc2d1dca57b548786

cmake -S munkres-cpp -B munkres-cpp/build \
    -DCMAKE_INSTALL_PREFIX="$HOME/rast_ws/deps/munkres-install" \
    -DMUNKRESCPP_DEVEL_MODE=OFF
cmake --build munkres-cpp/build --parallel 4
cmake --install munkres-cpp/build
```

This produces `include/munkres/munkres.h` and `lib/libmunkres.a` under the local installation prefix. No system-wide installation is necessary.

## 4. Install ROS dependencies and build

Initialize rosdep once if it has not already been initialized:

```bash
sudo rosdep init
```

Then:

```bash
cd ~/rast_ws
source /opt/ros/humble/setup.bash
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro humble -y

colcon build --packages-select decomp_ros_msgs --symlink-install
source install/local_setup.bash

colcon build --packages-select rast_corridor_planning \
    --symlink-install \
    --cmake-args \
    -Dosqp_DIR="$HOME/rast_ws/deps/osqp/build" \
    -DMUNKRES_INCLUDE_DIR="$HOME/rast_ws/deps/munkres-install/include/munkres" \
    -DMunkresLIB="$HOME/rast_ws/deps/munkres-install/lib/libmunkres.a"

source install/setup.bash
```

For Zsh, use the corresponding `setup.zsh` and `local_setup.zsh` scripts. If the CMake cache previously selected a different OSQP, repeat the RAST build with `--cmake-clean-cache` and the same CMake arguments.

## 5. Verify the installation

```bash
ros2 pkg executables rast_corridor_planning

grep -E 'osqp_DIR|MUNKRES_INCLUDE_DIR|MunkresLIB' \
    build/rast_corridor_planning/CMakeCache.txt

ldd install/rast_corridor_planning/lib/rast_corridor_planning/planning_node \
    | grep osqp
```

The package should expose `map_sim_example` and `planning_node`. The OSQP shared library should resolve to the 0.6.3 build directory rather than an incompatible system installation. The CMake compatibility test should report `OSQP_LEGACY_API_COMPATIBLE - Success` when configuring.

## 6. Run the existing demonstration launch file

```bash
ros2 launch rast_corridor_planning quick_test_launch.xml
```

This launches the DSP mapping node, the RAST planning node, and RViz2. A compatible source of point clouds and poses (a simulator or ROS 2 bag) must be running separately. The converted demonstration bag is not included in this repository. For bag playback, coordinate ROS time, topic names and message types with the node configuration.

To start the DSP mapping node alone with the existing parameter file:

```bash
ros2 run rast_corridor_planning map_sim_example --ros-args \
    --params-file "$(ros2 pkg prefix --share rast_corridor_planning)/cfg/cfg.yaml"
```

For mapping-only simulation experiments, keep the drone fixed or hovering using the simulator/controller and supply live sensor observations and ego poses. Not starting the planner does not itself hold a physical or simulated drone in place.

## Status and attribution

The ROS 2 Humble port has been compilation-tested in the development container, including the OSQP API check and runtime library resolution. The clean-workspace instructions above still require end-to-end verification; simulator integration and demonstration playback are not claimed as validated here.

Original RAST project: https://github.com/tud-amr/RAST_corridor_planning. Refer to the original README for the authors, paper citations and project license. DSP-map is retained as a separate dependency under its own license. The separate ROS 2 interface package must retain applicable upstream license notices and attribution.
