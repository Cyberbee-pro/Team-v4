![AirMouse Sim Banner](Frame%209.png)

# AirMouse Sim (`airmouse_sim`)

ROS 2 Humble and Ignition Gazebo 6 (Fortress) simulation workspace for the **NIDAR** autonomous indoor search-and-rescue drone challenge. It includes an ASCII-driven $15\text{ m} \times 15\text{ m}$ indoor maze compiler, a 6-sensor quadcopter model (`airmouse_drone`), a split server/GUI launch pipeline with `ros_gz_bridge`, and tuned `slam_toolbox` mapping for $1\text{ m}$ corridors.

---

## Workspace Layout

```text
nidar_ws/
├── .github/
│   └── workflows/
│       ├── ci.yml                         # PR checks (XML/YAML/Python + ROS 2 Humble build/test)
│       ├── staging-verify.yml             # Post-merge staging build & artifact verification
│       └── main-guard.yml                 # Enforces staging -> main PR promotion rule
├── .coderabbit.yaml                       # Automated PR review configuration
├── CONTRIBUTING.md                        # Branching strategy, linting, and CI/CD workflow
├── Frame 9.png                            # Repository banner image
├── README.md
└── src/
    └── airmouse_sim/
        ├── config/
        │   └── slam_params.yaml           # 5 cm resolution slam_toolbox config (/lidar/scan, base_link)
        ├── launch/
        │   └── sim.launch.py              # Gazebo server + 2s delayed GUI + ros_gz_bridge + static TFs
        ├── models/
        │   └── airmouse_drone/
        │       ├── model.config           # Ignition Gazebo model metadata (model://airmouse_drone)
        │       └── model.sdf              # 0.38 m quadcopter, 6 sensors, OdometryPublisher, VelocityControl
        ├── scripts/
        │   └── generate_nidar_arena.py    # ASCII-to-SDF maze compiler (31x61 grid -> merged 3D boxes)
        ├── test/                          # ament linter tests (flake8, pep257, copyright)
        ├── worlds/
        │   └── nidar_airmouse_arena.sdf   # Compiled 15 m x 15 m world with system plugins & drone spawn
        ├── package.xml                    # ament_python package manifest
        └── setup.py                       # Installs launch/, models/airmouse_drone/, and worlds/
```

---

## Installation (Ubuntu 22.04 Jammy)

This project targets **Ubuntu 22.04 LTS** with **ROS 2 Humble** and **Ignition Gazebo 6 (Fortress)**.

### 1. Install ROS 2 Humble
```bash
sudo apt update && sudo apt install -y locales curl gnupg lsb-release
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg

echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
  http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

sudo apt update
sudo apt install -y ros-humble-desktop python3-colcon-common-extensions python3-rosdep
```

### 2. Install Ignition Gazebo 6, SLAM, Bridge & Teleop Packages
```bash
sudo apt install -y \
  ros-humble-ros-gz \
  ros-humble-slam-toolbox \
  ros-humble-nav2-map-server \
  ros-humble-teleop-twist-keyboard \
  ros-humble-tf2-ros \
  ros-humble-rviz2 \
  python3-yaml
```

### 3. Clone & Build the Workspace
```bash
git clone https://github.com/Cyberbee-pro/Team-v4.git nidar_ws
cd nidar_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select airmouse_sim
source install/setup.bash
```

*(Note: If you are using a Micromamba/RoboStack ROS 2 Humble environment on Arch Linux instead of Ubuntu, activate it with `ros2env` and source `install/setup.zsh` in place of the `source /opt/ros/humble/setup.bash` and `source install/setup.bash` lines.)*

---

## Arena Specifications (`nidar_airmouse_arena.sdf`)

| Parameter | Value | Notes |
| :--- | :--- | :--- |
| **Outer Footprint** | $15.0\text{ m} \times 15.0\text{ m}$ | Centered at `(0, 0)` via `<pose>-7.5 -7.5 0 0 0 0</pose>` |
| **Grid Cell Size** | $1.0\text{ m} \times 1.0\text{ m}$ | $15 \times 15$ cell grid |
| **Wall Dimensions** | $0.08\text{ m}$ thick $\times 2.4384\text{ m}$ ($8\text{ ft}$) high | Leaves **$0.92\text{ m}$** clear inner corridor width |
| **Survivor Rooms (`S1`–`S6`)** | $2.0\text{ m} \times 2.0\text{ m}$ ($4\text{ m}^2$) | $2 \times 2$ cells with interior walls removed ($1.92\text{ m}$ clear span) |
| **Survivor Markers** | Radius $0.18\text{ m}$, Height $0.80\text{ m}$ | Six red cylinders (`survivor_S1` through `survivor_S6`) |
| **Launch Pad** | $0.61\text{ m} \times 0.61\text{ m}$ ($2\text{ ft} \times 2\text{ ft}$) | Green square at `(-7.0, -8.0)` outside bottom-left entrance |

---

## How `generate_nidar_arena.py` Works

`src/airmouse_sim/scripts/generate_nidar_arena.py` compiles a top-down ASCII floorplan (`MAZE_ASCII`) directly into an optimized Ignition Gazebo `.sdf` world:

1. **Grid Encoding (`31` lines $\times$ `61` characters):**
   - Each $1\text{ m} \times 1\text{ m}$ cell spans **4 characters wide** (`+---+`) and **2 lines tall**.
   - **Even rows (`0, 2, ..., 30`)** define horizontal walls from $y = 15\text{ m}$ (North) to $y = 0\text{ m}$ (South), where `---` is a wall and `   ` is an open doorway/corridor.
   - **Odd rows (`1, 3, ..., 29`)** define vertical walls from $x = 0\text{ m}$ (West) to $x = 15\text{ m}$ (East), where `|` at every 4th column (`c * 4`) is a wall.

2. **Run-Length Wall Merging:**
   - Contiguous horizontal `---` segments and vertical `|` segments are merged into single stretched `<box>` links (`h_0`, `v_1`, etc.) rather than spawning individual $1\text{ m}$ blocks.
   - For a horizontal wall spanning columns `start` to `c`:
     $$\text{center}_x = \frac{\text{start} + c}{2.0}, \quad \text{length}_x = (c - \text{start}) + 0.08\text{ m}$$
   - Adding the $0.08\text{ m}$ wall thickness to each span seals corner joints cleanly and reduces physics collision checks.

3. **Survivor Marker Extraction (`S1`–`S6`):**
   - Scanning odd rows with regex `S\d+` locates each survivor label inside its $2\text{ m} \times 2\text{ m}$ room, maps it to `(c + 0.5, (14 - r) + 0.5)`, and spawns a red cylinder link (`survivor_S1`–`survivor_S6`).

4. **World Plugins & Drone Spawn:**
   - Wraps all maze links inside `<model name="nidar_maze">` offset by `(-7.5, -7.5, 0)`, registers Ignition Gazebo 6's world systems (`Physics`, `UserCommands`, `SceneBroadcaster`, `Sensors` with `ogre2`, `Imu`, `AirPressure`, `Magnetometer`), and spawns `model://airmouse_drone` at `(-7.0, -8.0, 0.25)` facing North (`yaw = 1.5708 rad`).

### Editing the Maze

From the `nidar_ws/` workspace root, edit `MAZE_ASCII` using Replace mode in your editor so column alignment stays fixed, then regenerate the world and rebuild:

```bash
python3 src/airmouse_sim/scripts/generate_nidar_arena.py
source /opt/ros/humble/setup.bash
colcon build --packages-select airmouse_sim
```

---

## Drone & Sensor Specifications (`airmouse_drone`)

### Airframe & Plugins (`models/airmouse_drone/model.sdf`)

- **Collision Envelope:** $0.38\text{ m} \times 0.38\text{ m} \times 0.12\text{ m}$ ($0.27\text{ m}$ clearance per side inside $0.92\text{ m}$ clear corridors).
- **Inertial Properties:** $1.0\text{ kg}$ mass ($I_{xx}=I_{yy}=0.008$, $I_{zz}=0.014\text{ kg}\cdot\text{m}^2$) with `<gravity>false</gravity>` for stable hover during perception and SLAM testing.
- **Visual Orientation:** Front rotors (`+X`) are **green**, rear rotors (`-X`) are **grey**, top LiDAR puck is **blue**, and front RGB-D bar is **orange**.
- **Velocity Control (`VelocityControl`):** Subscribes to `/cmd_vel` (`geometry_msgs/msg/Twist`) for 3D linear (`x, y, z`) and yaw velocity commands.
- **Odometry (`OdometryPublisher`):** Publishes 3D odometry on `/odom` (`nav_msgs/msg/Odometry`) and broadcasts the `odom -> base_link` transform on `/tf` at $50\text{ Hz}$.

### Active Sensor Suite

| Sensor | Subsystem | Mount Pose (`x, y, z, r, p, y`) | Rate | Key Specifications | ROS 2 Topic & TF Frame |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **2D LiDAR** (`gpu_lidar`) | Companion | `0, 0, +0.05 m` | $15\text{ Hz}$ | $360^\circ$ FOV ($-\pi$ to $+\pi$), $360$ samples ($1^\circ$ res), range $0.12\text{–}12.0\text{ m}$ ($0.01\text{ m}$ res) | `/lidar/scan` (`sensor_msgs/msg/LaserScan`)<br>`airmouse_drone/base_link/lidar_2d` |
| **RGB-D Camera** (`rgbd_camera`) | Companion | `+0.09, 0, +0.01 m`, pitch $+8.6^\circ$ (`0.15 rad`) | $15\text{ Hz}$ | $640\times480$ `R8G8B8`, $80^\circ$ HFOV, clip $0.1\text{–}10.0\text{ m}$; survivor detection & 3D localization | `/camera/image`, `/camera/depth_image`, `/camera/camera_info`<br>`airmouse_drone/base_link/front_rgbd` |
| **Optical Flow** (`camera`) | Companion / FC | `0, 0, -0.03 m`, pitch $+90^\circ$ (`1.5708 rad`) | $30\text{ Hz}$ | $160\times120$ `L8` grayscale, $60^\circ$ HFOV, clip $0.05\text{–}5.0\text{ m}$; longitudinal velocity tracking in straight corridors | `/optical_flow/image` (`sensor_msgs/msg/Image`)<br>`airmouse_drone/base_link/down_flow_cam` |
| **IMU** (`imu`) | Flight Controller | `0, 0, 0` (CoM) | $200\text{ Hz}$ | 3-axis accelerometer + 3-axis gyroscope | `/imu` (`sensor_msgs/msg/Imu`) |
| **Barometer** (`air_pressure`) | Flight Controller | `0, 0, 0` (CoM) | $50\text{ Hz}$ | Ambient air pressure altitude fallback | `/barometer` (`sensor_msgs/msg/FluidPressure`) |
| **Magnetometer** (`magnetometer`) | Flight Controller | `0, 0, 0` (CoM) | $50\text{ Hz}$ | 3-axis magnetic field vector | `/magnetometer` (`sensor_msgs/msg/MagneticField`) |

---

## Running the Simulation & 2D SLAM (Ubuntu)

Open separate terminals inside `nidar_ws/` for each step below.

### 1. Build and Launch Simulation (`sim.launch.py`)

`sim.launch.py` starts `ign gazebo -s` (headless server) first, attaches `ign gazebo -g` (GUI) after a `2.0 s` delay to avoid rendering startup races, and launches `ros_gz_bridge` plus static sensor TFs:

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select airmouse_sim
source install/setup.bash
ros2 launch airmouse_sim sim.launch.py
```

### 2. Start `slam_toolbox` Online Mapping

In a second terminal from `nidar_ws/`, run async SLAM using `config/slam_params.yaml` (`5 cm` resolution, `/lidar/scan`, `base_link`):

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch slam_toolbox online_async_launch.py \
  slam_params_file:=$PWD/src/airmouse_sim/config/slam_params.yaml \
  use_sim_time:=true
```

### 3. Visualize in RViz2

In a third terminal:

```bash
source /opt/ros/humble/setup.bash
rviz2
```

- Set **Global Options → Fixed Frame** to `map`.
- Add **By topic**: `/map` (`Map`) and `/lidar/scan` (`LaserScan`, `Size (m): 0.05`), plus **By display type**: `TF`.
- Set **Views → Type** to `TopDownOrtho` for a 2D overhead floorplan.

### 4. Fly the Maze via Keyboard Teleop

In a fourth terminal (`i` forward, `,` backward, `j`/`l` yaw, `t`/`b` altitude, `k` stop/hover):

```bash
source /opt/ros/humble/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.4 -p turn:=0.8
```

### 5. Clean Shutdown

Target `"ign gazebo"` and `"parameter_bridge"` specifically when stopping simulation processes:

```bash
pkill -9 -f "ign gazebo" 2>/dev/null; pkill -9 -f "parameter_bridge" 2>/dev/null
```

---

## Contributing & CI/CD

Please see [CONTRIBUTING.md](CONTRIBUTING.md) for our branching strategy (`feat/*` → `staging` → `main`), code style checks (`ament_flake8`, `ament_pep257`), and automated GitHub Actions + CodeRabbit pipeline.