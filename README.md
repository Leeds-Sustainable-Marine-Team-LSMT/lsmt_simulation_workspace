# LSMT Marine Autonomy - ROS 2 & VRX Simulation Workspace

A hardware-agnostic, containerised **ROS 2 Humble** and **Gazebo Garden (VRX)** development environment for the Leeds Sustainable Marine Team (LSMT) Njord autonomous surface vessel (ASV) project.

---

## Table of Contents
1. [Environment & Docker / Apptainer Setup](#1-environment--docker--apptainer-setup)
2. [Container & Workspace Architecture](#2-container--workspace-architecture)
3. [Simulation Architecture](#3-simulation-architecture)
4. [Launching & Controlling the Simulation](#4-launching--controlling-the-simulation)
5. [Development Process & Instructions](#5-development-process--instructions)
6. [Roadmap & Future Work](#6-roadmap--future-work)

---

## 1. Environment & Docker / Apptainer Setup

### Prerequisites & Hardware Support
- **Personal Linux PCs (with root/sudo access):** **Git**, **Docker**, and **Docker Compose** (`docker compose` plugin).
- **University PCs (without root access):** **Git** and **Apptainer** (or **Singularity**). No `sudo` or Docker daemon access is needed.

#### GPU Acceleration Support
Both launch scripts automatically detect your hardware:
- **NVIDIA GPUs:** Full hardware acceleration via `docker-compose.nvidia.yml` on Docker (requires **[NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html)**) or `--nv` on Apptainer/Singularity.
- **AMD & Intel GPUs:** Full hardware acceleration out of the box via Linux Direct Rendering Infrastructure (`/dev/dri`) and Mesa, with no extra toolkit required.
- **No GPU (CPU-only):** Automatically falls back to Mesa CPU software rendering (`llvmpipe`).

### First-Time Setup

#### Option A: Personal Linux Machine (Docker)

1. **Clone the repository:**
   ```bash
   git clone git@github.com:Leeds-Sustainable-Marine-Team-LSMT/lsmt_simulation_workspace.git
   cd lsmt_simulation_workspace
   ```
   *(Or using HTTPS: `git clone https://github.com/Leeds-Sustainable-Marine-Team-LSMT/lsmt_simulation_workspace.git`)*

2. **Build the Docker image (run once):**
   This downloads Ubuntu 22.04, ROS 2 Humble, Gazebo Garden, `ros_gz` bridges, and all VRX dependencies defined in `Dockerfile`:
   ```bash
   sudo docker compose build
   ```

3. **Launch the container:**
   ```bash
   ./launch_lsmt.sh
   ```

4. **Compile the ROS 2 workspace (first time only):**
   Once inside the container (`root@<hostname>:/ros2_ws#`), compile the workspace and source the overlay:
   ```bash
   colcon build --merge-install
   source install/setup.bash
   ```

> **Note:** After completing the first-time setup above, both `/opt/ros/humble/setup.bash` and `/ros2_ws/install/setup.bash` are **automatically sourced** every time the container starts. You do not need to run `colcon build` again unless you edit or add packages in `src/`.

#### Option B: University PCs without Root Access (Apptainer / Singularity)

University lab workstations typically block `docker` and `sudo`, so `launch_lsmt.sh` and `docker compose` cannot be used there. Instead, use `launch_lsmt_uni.sh`, which runs the exact same environment rootlessly using a `.sif` container image via **Apptainer** or **Singularity**.

1. **Clone the repository on the university PC:**
   ```bash
   git clone git@github.com:Leeds-Sustainable-Marine-Team-LSMT/lsmt_simulation_workspace.git
   cd lsmt_simulation_workspace
   ```

2. **Obtain the `.sif` image (`lsmt.sif`) without root access:**
   *(If your lab already has a shared `.sif` file, skip this step and pass its path directly to `./launch_lsmt_uni.sh /path/to/lsmt.sif`. If the lab uses `singularity` instead of `apptainer`, substitute `singularity` in the commands below.)*
   - **Method 1 (Pull from a container registry):**
     ```bash
     apptainer pull lsmt.sif docker://<registry>/<image>:<tag>
     ```
   - **Method 2 (Export from a Docker machine and convert):**
     On a personal machine where `sudo docker compose build` has already been run, export the image as a `.tar` archive:
     ```bash
     sudo docker save lsmt_simulation_workspace-ros-dev:latest -o lsmt.tar
     ```
     Transfer `lsmt.tar` to the university PC (USB or `scp`), then build the `.sif` image inside `lsmt_simulation_workspace`:
     ```bash
     apptainer build lsmt.sif docker-archive://lsmt.tar
     ```

3. **Launch the container:**
   ```bash
   ./launch_lsmt_uni.sh
   ```
   *(Or pass a custom/shared image path: `./launch_lsmt_uni.sh /path/to/lsmt.sif`, or set `LSMT_SIF=/path/to/lsmt.sif`.)*

4. **Compile the ROS 2 workspace (first time only):**
   ```bash
   colcon build --merge-install
   source install/setup.bash
   ```

---

## 2. Container & Workspace Architecture

The project separates the **container infrastructure** (at the repository root) from the **ROS 2 source packages** (inside `src/`). Because Apptainer `.sif` images are read-only, `build/`, `install/`, and `log/` are bind-mounted to local host folders (ignored by `.gitignore`) instead of Docker named volumes:

| Container Path | Host Location (Docker) | Host Location (Uni PC / Apptainer) | Purpose |
| :--- | :--- | :--- | :--- |
| `/ros2_ws/src` | `./src` | `./src` | **Live-synced source code.** Edit ROS 2 C++/Python packages in VS Code on the host; changes appear immediately inside the container. |
| `/ros2_ws/build` | Docker volume (`ros2_build`) | `./build` (git-ignored) | Persistent CMake/Colcon intermediate build files. |
| `/ros2_ws/install` | Docker volume (`ros2_install`) | `./install` (git-ignored) | Persistent compiled ROS 2 binaries and environment hooks. |
| `/ros2_ws/log` | Docker volume (`ros2_log`) | `./log` (git-ignored) | Persistent `colcon` build and runtime logs. |

- **`Dockerfile`:** Defines the Ubuntu 22.04 + ROS 2 Humble + Gazebo Garden image and pre-installs `ros_gz` bridges, VRX dependencies, `robot_localization`, `navigation2`, `nav2_bringup`, `nav2_mppi_controller`, and `rmw_cyclonedds_cpp` (`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`).
- **`docker-compose.yml` & `docker-compose.nvidia.yml`:** Passes X11 display sockets, `/dev/dri` GPU devices, `shm_size: '2gb'`, and NVIDIA PRIME render offload into the Docker container so Gazebo and RViz2 windows open natively on the host desktop with reliable DDS comms.
- **`launch_lsmt.sh`:** Docker launch script for personal machines; grants local X11 display access (`xhost +local:root`), checks for an active NVIDIA GPU via `nvidia-smi`, and starts the container.
- **`launch_lsmt_uni.sh`:** Rootless Apptainer/Singularity launch script for university PCs; auto-detects `apptainer` or `singularity`, adds `--nv` when an NVIDIA GPU is present, sets `GZ_VERSION=garden` and `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, bind-mounts `./src`, `./build`, `./install`, and `./log`, and runs as your normal user account (so files stay owned by you with no `xhost` or `chmod 777` needed). It also explicitly sources `/opt/ros/humble/setup.bash` and `/ros2_ws/install/setup.bash` using `--norc` so your host `~/.bashrc` does not override the container environment.

---

## 3. Simulation Architecture

### Repository & Package Structure

- `Dockerfile` - Container OS, ROS 2 Humble & Gazebo Garden image definition
- `docker-compose.yml` - Base Docker configuration & persistent volumes
- `docker-compose.nvidia.yml` - NVIDIA GPU hardware acceleration override for Docker
- `launch_lsmt.sh` - Hardware-detecting Docker launch script (personal PCs)
- `launch_lsmt_uni.sh` - Rootless Apptainer/Singularity launch script (university PCs)
- `src/` - ROS 2 Workspace Source Directory
  - **`vrx/`** - Upstream VRX simulation packages (treat as read-only)
    - `vrx_urdf/` - Default WAM-V catamaran description (`wamv_description`, `wamv_gazebo`)
    - `vrx_gz/` - Gazebo Garden ocean worlds, launch files, and `ros_gz` bridges
    - `vrx_ros/` - Base VRX ROS 2 interface packages
  - **`lsmt_control/`** - C++ (`ament_cmake`) low-level velocity control, thruster allocation, teleop, and tuning package
    - `src/keyboard_teleop.cpp` - X11 simultaneous-key tank teleop (Numpad `7`/`4`, `9`/`6`, `s`/`d` pod steering)
    - `src/veltarget_toforce.cpp` - 50 Hz C++ Surge + Yaw PID controller with yaw-priority thruster desaturation, `cmd_timeout` watchdog, and live dynamic parameters
    - `config/wamv_params.yaml` - WAM-V thruster offsets, force limits, tuned PID gains, watchdog timeout, and topic names
    - `launch/control.launch.py` - Launches `veltarget_toforce`, optional `pid_tuner_gui.py` (`gui:=true`), and optional `pose_to_odom.py` (`use_pose_odom:=true/false`)
    - `scripts/pid_tuner_gui.py` - PyQt5 live telemetry & PID tuning GUI with scrolling target-vs-actual plots, live parameter updates, **Save to YAML**, and passive Nav2 `/cmd_vel` monitoring
    - `scripts/pose_to_odom.py` - Standalone GPS + IMU `/odom` helper for running/tuning `lsmt_control` without the EKF
    - `CMakeLists.txt` & `package.xml`
  - **`lsmt_navigation/`** - C++ EKF localisation and mapless rolling-window Nav2 package
    - `config/ekf.yaml` - `robot_localization` (`ekf_node` + `navsat_transform_node`) fusing GPS + IMU into `/odom` and `odom -> wamv/wamv/base_link` TF
    - `config/nav2_params.yaml` - Mapless rolling-window Nav2 configuration (`SmacPlanner2D`, `MPPIController`, `velocity_smoother`, and `behavior_server`, all locked to `use_sim_time: True`)
    - `launch/localization.launch.py` - Launches `ekf_filter_node`, `navsat_transform_node`, and static `map -> odom` TF
    - `launch/navigation.launch.py` - Launches the Nav2 navigation stack via `nav2_bringup`
    - `CMakeLists.txt` & `package.xml`
  - **Future LSMT packages** (placed directly inside `src/` alongside `vrx/`, `lsmt_control/`, and `lsmt_navigation/`, e.g. `lsmt_perception/`, `lsmt_dashboard/`)

### How ROS 2 Packages Work (`package.xml` & `CMakeLists.txt` / `setup.py`)
Every ROS 2 package inside `src/` contains configuration files so `colcon build` knows how to find, build, and install it:
1. **`package.xml` (Package Manifest & Dependency List):**
   - Identifies the directory as a ROS 2 package (`<name>...</name>`) and declares which ROS 2 libraries (`<depend>rclcpp</depend>`, `<depend>rclpy</depend>`, etc.) it requires. Without `package.xml`, `colcon build` ignores the directory.
2. **Build Recipe (`CMakeLists.txt` for C++ / `setup.py` for Python):**
   - **C++ (`ament_cmake`):** Uses `add_executable(...)` and `ament_target_dependencies(...)` in `CMakeLists.txt` to compile `.cpp` files in `src/` into native binaries and install them into `/ros2_ws/install/lib/` for `ros2 run`. Launch/config/URDF folders are installed with `install(DIRECTORY ... DESTINATION share/${PROJECT_NAME})`.
   - **Python (`ament_python`):** Uses `setup.py` (`entry_points` console scripts and `data_files`) to register Python nodes and install launch/config files into `/ros2_ws/install/`.

### Autonomy & Hardware Isolation Pipeline
Because LSMT's final hull and custom thruster placement are still being finalised, the autonomy stack is split behind a clean vessel-agnostic interface on the default WAM-V catamaran:

1. **Localisation (`lsmt_navigation` — `localization.launch.py`):** C++ `robot_localization` (`ekf_node` + `navsat_transform_node`) fuses GPS + IMU into `/odom` and broadcasts `odom -> wamv/wamv/base_link` TF (paired with a static `map -> odom` transform).
2. **Global Planning & Local Control (`lsmt_navigation` — `navigation.launch.py`):** Mapless rolling-window Nav2 (`SmacPlanner2D` + `MPPIController` + `velocity_smoother`) tracks goal poses on `/map` and publishes vessel-agnostic velocity commands on `/cmd_vel` (`geometry_msgs/msg/Twist`).
3. **Low-Level Velocity Control & Thruster Allocation (`lsmt_control` — `veltarget_toforce`):** Subscribes to `/cmd_vel` and `/odom`, runs closed-loop Surge + Yaw PIDs with yaw-priority desaturation and a safety watchdog, and outputs thruster forces to `/wamv/thrusters/left/thrust` and `/wamv/thrusters/right/thrust` (plus `0.0` rad on both `pos` topics, `std_msgs/msg/Float64`).
4. **VRX Simulation (`vrx_gz`):** Bridges thruster commands and vessel sensors between ROS 2 and Gazebo Garden. Key WAM-V sensor topics include:
   - `/wamv/sensors/gps/gps/fix` (`sensor_msgs/msg/NavSatFix`)
   - `/wamv/sensors/imu/imu/data` (`sensor_msgs/msg/Imu`)
   - `/wamv/sensors/lidars/...` (`sensor_msgs/msg/LaserScan` / `PointCloud2`)
   - `/wamv/sensors/cameras/...` (`sensor_msgs/msg/Image`)

See [Section 6: Roadmap & Future Work](#6-roadmap--future-work) for the prioritized development plan.

When LSMT's custom Njord hull and thruster layout are finalised, only the robot URDF, a `njord_params.yaml` config file, and a low-level thrust-to-ESC driver node need adding/updating; the EKF, Nav2, and perception nodes remain untouched.

---

## 4. Launching & Controlling the Simulation

### Step 1: Launch VRX Simulation
Start the container (`./launch_lsmt.sh` on Docker, or `./launch_lsmt_uni.sh` on a uni PC) and launch the default Sydney Regatta world:
```bash
ros2 launch vrx_gz competition.launch.py world:=sydney_regatta
```
Other available task worlds include `follow_path_task`, `navigation_task`, `wayfinding_task`, and `stationkeeping_task`.

For lower-memory laptops (e.g. 8 GB RAM or integrated graphics), run VRX headless (full physics, sensors, and ROS 2 bridges without the heavy 3D Gazebo GUI) and visualise topics in `rviz2`:
```bash
ros2 launch vrx_gz competition.launch.py world:=sydney_regatta headless:=True
```

### Step 2: Open a Second Terminal Inside the Running Container
- **On Docker (personal PC):** Open a new terminal tab (`Ctrl+Shift+T`) on your host machine and attach to the running container:
  ```bash
  sudo docker exec -it $(sudo docker ps -q) bash
  ```
- **On Uni PCs (Apptainer / Singularity):** Simply open a new terminal tab and run `./launch_lsmt_uni.sh` again. Apptainer instances run directly under your user session, sharing the host network and the bind-mounted `/ros2_ws` directories without needing `docker exec`.

### Step 3: Inspect WAM-V Topics & Test Thrusters Manually
List the active WAM-V sensor and thruster topics:
```bash
ros2 topic list | grep wamv
```
To manually test the WAM-V's left and right thrusters from the terminal (use `-1` to publish a single message after connecting to the bridge):
```bash
# Apply forward thrust to both rear thrusters
ros2 topic pub -1 /wamv/thrusters/left/thrust std_msgs/msg/Float64 "{data: 200.0}"
ros2 topic pub -1 /wamv/thrusters/right/thrust std_msgs/msg/Float64 "{data: 200.0}"

# Stop both thrusters
ros2 topic pub -1 /wamv/thrusters/left/thrust std_msgs/msg/Float64 "{data: 0.0}"
ros2 topic pub -1 /wamv/thrusters/right/thrust std_msgs/msg/Float64 "{data: 0.0}"
```

### Step 4: Manual Tank Teleop (`keyboard_teleop`)
With VRX running, drive the WAM-V directly using simultaneous X11 key polling:
```bash
ros2 run lsmt_control keyboard_teleop
```
- **Numpad `7` / `4`:** Left thruster forward / reverse (works with NumLock on or off)
- **Numpad `9` / `6`:** Right thruster forward / reverse
- **`s` / `d`:** Steer both thruster pods left / right
- **`Ctrl+C`:** Zero thrusters and exit

### Step 5: Closed-Loop PID Tuning Mode (No Nav2)
To tune `veltarget_toforce` directly using the standalone GPS + IMU `/odom` helper and the PyQt5 GUI:
```bash
ros2 launch lsmt_control control.launch.py gui:=true
```
Use the **Step vx=1.0** / **Step wz=0.5** buttons and live plots to tune gains, click **Apply Gains** to test live, and click **Save to YAML** to update `src/lsmt_control/config/wamv_params.yaml`.

### Step 6: Full Autonomous Navigation (EKF + Mapless Nav2 + RViz2)
Open 5 container terminals (attach extra Docker tabs with `sudo docker exec -it $(sudo docker ps -q) bash`):

1. **Terminal 1 — VRX Gazebo Simulation:**
   ```bash
   ros2 launch vrx_gz competition.launch.py world:=sydney_regatta
   ```
2. **Terminal 2 — C++ EKF Localisation + TF:**
   ```bash
   ros2 launch lsmt_navigation localization.launch.py
   ```
3. **Terminal 3 — Low-Level Velocity Controller (using EKF `/odom`):**
   ```bash
   ros2 launch lsmt_control control.launch.py use_pose_odom:=false
   ```
4. **Terminal 4 — Mapless Rolling-Window Nav2 (wait for `Managed nodes are active`):**
   ```bash
   ros2 launch lsmt_navigation navigation.launch.py
   ```
5. **Terminal 5 — RViz2 (with simulation time):**
   ```bash
   rviz2 --ros-args -p use_sim_time:=true
   ```
   **RViz2 Display Setup:**
   - **Global Options → Fixed Frame:** `map`
   - **RobotModel:** Description Topic `/wamv/robot_description`, **TF Prefix** `wamv`
   - **Map:** Topic `/global_costmap/costmap`, **Durability Policy** `Transient Local`
   - **Path:** Topic `/plan`
   - **Toolbar / Panel:** Add the **`Nav2 Goal`** tool (`+` → `nav2_rviz_plugins` → `Nav2 Goal`) and optionally **`Panels → Add New Panel → Nav2Panel`** to monitor or cancel active goals.

*(Optional)* **Terminal 6 — Live PID & `/cmd_vel` Telemetry Monitor:**
```bash
ros2 run lsmt_control pid_tuner_gui.py --ros-args -p use_sim_time:=true
```
Leave the manual Send/Step buttons idle while Nav2 is running so they don't conflict on `/cmd_vel`.

---

## 5. Development Process & Instructions

### Rebuilding After Editing Code in `src/`
Whenever you modify source files, launch files, URDF/Xacro models, or build configs inside `src/`, re-run inside the container:
```bash
cd /ros2_ws
colcon build --merge-install
source install/setup.bash
```

#### Fast Single-Package Rebuild (`--symlink-install`)
Because `src/vrx/` is large, once VRX has been built at least once you can rebuild only your custom LSMT packages using `--packages-select`. Passing `--symlink-install` links YAML configs, launch files, and Python scripts directly from `src/` into `install/`, so edits to those files take effect immediately without rebuilding:
```bash
cd /ros2_ws
colcon build --merge-install --symlink-install --packages-select lsmt_control lsmt_navigation
source install/setup.bash
```

### Creating a New LSMT ROS 2 Package
Create custom packages inside `/ros2_ws/src` alongside `vrx/` (never inside `vrx/`):

- **For a C++ package (`ament_cmake`):**
  ```bash
  cd /ros2_ws/src
  ros2 pkg create <package_name> --build-type ament_cmake --dependencies rclcpp std_msgs geometry_msgs
  ```
- **For a Python package (`ament_python`):**
  ```bash
  cd /ros2_ws/src
  ros2 pkg create <package_name> --build-type ament_python --dependencies rclpy std_msgs geometry_msgs
  ```
*(When using Docker as `root`, also run `chmod -R 777 <package_name>` inside the container so VS Code on the host machine has write permissions to edit the new files. On Apptainer/Singularity, files are already owned by your user so `chmod` is not needed.)*

### Resetting / Cleaning the Build Cache
If you ever want to perform a completely clean rebuild (wiping `build/`, `install/`, and `log/` without touching `src/`), run on your **host machine**:
- **Docker:**
  ```bash
  sudo docker compose down -v
  ```
- **Uni PC (Apptainer / Singularity):**
  ```bash
  rm -rf build/ install/ log/
  ```

---

## 6. Roadmap & Future Work

The remaining work for the Njord Autonomous Ship Challenge is organized into four tracks so the core competition stack stays reliable and testable while longer-term innovations develop in parallel.

### 1. Navigation & Obstacle Avoidance (`lsmt_navigation`)
- **Live 3D-to-2D LiDAR Obstacle Avoidance:** Add an `obstacle_layer` to both rolling costmaps in `nav2_params.yaml` subscribing to VRX's 3D LiDAR `PointCloud2` (height-filtered above water level to ignore wave reflections), and enable `use_collision_detection: true` in MPPI for real-time buoy, dock, shoreline, and vessel avoidance.
- **Final Heading & Reverse Tuning:** Tighten `yaw_goal_tolerance` and strengthen `GoalAngleCritic` so final arrival headings align closely with goal poses; raise `vx_min` and relax `PreferForwardCritic` (or evaluate `SmacPlannerHybrid`) for smoother reversing and tight manoeuvres.
- **Workflow & Tooling:** Save the pre-configured RViz2 layout (e.g. `src/lsmt_navigation/config/nav2.rviz`) and add a single top-level bringup launch file to replace opening 5 separate terminals.

### 2. Perception, Custom Njord Worlds & Mission Logic (`lsmt_perception`, `lsmt_mission`, `lsmt_sim`)
- **Perception (`lsmt_perception`):** Camera + LiDAR detection for coloured channel buoys, maritime cardinal marks, moving obstacles, and docking AR tags (ArUco), projecting detections onto 2D `(x, y)` coordinates on the water plane.
- **Njord Task State Machine (`lsmt_mission`):** High-level mission logic dispatching goals to Nav2 for Maneuvering & Path Finding, COLREGs-compliant Collision Avoidance, and adaptable Surprise Task handling.
- **Two-Phase Autonomous Docking:** Use Nav2 to transit to a staging pose 5–8 m outside the dock entrance, then hand `/cmd_vel` to a dedicated low-speed visual-servoing docking controller for final bay alignment.
- **Custom Njord Simulation Worlds (`lsmt_sim`):** Keep `src/vrx/` untouched and add small custom SDF worlds/props (cardinal marks, moving target vessel, AR-tag dock bay) to test all Njord tasks in simulation.

### 3. Real Hardware Transfer & Competition Dashboard (`lsmt_hardware`, `lsmt_dashboard`)
- **Custom Njord Description & Params:** Replace the WAM-V URDF with the finalised Njord hull/sensor layout and create `njord_params.yaml` (thruster offsets, force limits, and water-tuned PID gains — gently reducing `yaw_kp` from sim levels if needed to prevent ESC buzz from IMU wave noise).
- **Thrust-to-ESC Driver & Safety:** Add a low-level driver mapping commanded Newtons from `veltarget_toforce` to PWM (via datasheet / bollard-pull curve) or closed-loop RPM on smart ESCs, integrated with hardware kill-switch monitoring.
- **Competition Telemetry Dashboard (`lsmt_dashboard`):** Build a dedicated **read-only** Ground Control Station display (kept separate from `pid_tuner_gui.py`) showing GPS track, perception detections, Nav2 status, battery voltage, and safety state — satisfying Njord's judged data-display criterion and "no manual intervention" rules.

### 4. R&D / Innovation Track — Sim-to-Real Residual Dynamics NN (Optional Add-On)
Keep Nav2 and the C++ PID controller as the guaranteed competition baseline; develop a lightweight neural network as a **clamped additive feedforward residual** (`F_total = F_PID + F_NN`, toggleable via `enable_nn:=false`) rather than replacing Nav2 or the PID.
- **Inputs (strictly body-frame, venue-agnostic):** Velocities (`u, v, r`), IMU roll/pitch and 3-axis accelerations, and a short history window of normalized thruster commands (`-1.0` to `1.0`). Deliberately **exclude** raw global `(x, y)` coordinates, waypoints, and compass heading (`sin ψ, cos ψ`) so the model learns hull drag, thruster lag/asymmetry, and wave-noise filtering rather than memorizing one pond or wind direction.
- **Data & Sim-to-Real Pipeline:**
  1. Enforce one identical ROS 2 topic schema, units, and fixed resampling rate (20–50 Hz) between VRX and the real Njord boat.
  2. Build a `bag_to_dataset.py` exporter converting `ros2 bag` recordings into tightly timestamp-aligned training windows.
  3. **Pre-train in VRX** across multiple sea states with domain randomization (varying hull mass, drag, and thruster lag).
  4. **15-minute lake system-ID run** on the physical boat (step thrusts, zig-zags, tight turns, dead-in-water wave bobbing) to fine-tune the pre-trained weights and export to `.onnx` for fast onboard inference.
  5. **Report & Validation:** Compare tracking error and thruster effort with `enable_nn:=false` vs. `true` for the Njord Technical Report and Innovation Award.
