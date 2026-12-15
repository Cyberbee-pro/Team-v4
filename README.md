# AirMouse Sim (`airmouse_sim`)

ROS 2 Humble and Ignition Gazebo 6 (Fortress) simulation package for the **NIDAR** autonomous indoor search-and-rescue drone challenge. It provides a programmatic $15\text{ m} \times 15\text{ m}$ indoor maze generator and a modular quadcopter model (`airmouse_drone`) tailored for $1\text{ m}$ corridor navigation and survivor localization.

---

## Repository & Workspace Layout

Located inside `nidar_ws/src/airmouse_sim/`:

```text
airmouse_sim/
├── launch/                        # ROS 2 Python launch files for Gazebo & ros_gz_bridge
├── models/
│   └── airmouse_drone/
│       ├── model.config           # Ignition Gazebo model metadata (URI: model://airmouse_drone)
│       └── model.sdf              # Quadcopter airframe, collision box, sensors & VelocityControl
├── scripts/
│   ├── build_from_ascii.py        # ASCII-to-SDF maze compiler (31x61 grid -> merged 3D boxes)
│   └── generate_nidar_arena.py    # Arena layout script containing the MAZE_ASCII grid
├── worlds/
│   └── nidar_airmouse_arena.sdf   # Compiled 15m x 15m centered world with plugins & drone spawn
├── package.xml                    # ament_python package manifest
├── setup.py                       # Registers worlds/, models/, and launch/ into install/share
└── README.md
```

---

## Arena Specifications (`nidar_airmouse_arena.sdf`)

| Parameter | Value | Notes |
| :--- | :--- | :--- |
| **Outer Footprint** | $15.0\text{ m} \times 15.0\text{ m}$ | Centered on world origin `(0, 0)` via `<pose>-7.5 -7.5 0 0 0 0</pose>` |
| **Grid Cell Size** | $1.0\text{ m} \times 1.0\text{ m}$ | Center-to-center spacing ($15 \times 15$ cells) |
| **Wall Dimensions** | $0.08\text{ m}$ thick $\times 2.4384\text{ m}$ ($8\text{ ft}$) high | Leaves **$0.92\text{ m}$** clear inner corridor width |
| **Survivor Rooms (`S1`–`S6`)** | $2.0\text{ m} \times 2.0\text{ m}$ ($4\text{ m}^2$) | $2 \times 2$ cells with interior dividers removed ($1.92\text{ m}$ clear span) |
| **Survivor Markers** | Radius $0.18\text{ m}$, Height $0.80\text{ m}$ | Six red cylinders (`survivor_S1` through `survivor_S6`) |
| **Launch Pad** | $0.61\text{ m} \times 0.61\text{ m}$ ($2\text{ ft} \times 2\text{ ft}$) | Green square centered at `(-7.0, -8.0)` outside bottom-left entrance |

---

## How the ASCII-to-SDF Maze Script Works

Instead of manually calculating center coordinates for ~100 individual walls in XML, `build_from_ascii.py` compiles a visual top-down text diagram (`MAZE_ASCII`) directly into an optimized Ignition Gazebo `.sdf` file:

1. **Grid Geometry (`31` lines $\times$ `61` characters):**
   * Each $1\text{ m} \times 1\text{ m}$ cell spans **4 characters wide** (`+---+`) and **2 lines tall**.
   * **Even line indices (`0, 2, ..., 30`)** define horizontal wall rows from $y = 15\text{ m}$ (North) down to $y = 0\text{ m}$ (South), where `---` denotes a $1\text{ m}$ wall and three spaces (`   `) denote an open passage.
   * **Odd line indices (`1, 3, ..., 29`)** define vertical wall columns from $x = 0\text{ m}$ (West) to $x = 15\text{ m}$ (East), where `|` at every 4th character (`c * 4`) denotes a $1\text{ m}$ wall.

2. **Run-Length Wall Merging:**
   * Rather than spawning hundreds of separate $1\text{ m}$ boxes, the parser scans across each row and down each column to group contiguous `---` or `|` segments into single stretched `<box>` links (`h_0`, `v_1`, etc.).
   * For a horizontal wall spanning columns `start` to `c` at row `y`:
     $$\text{center}_x = \frac{\text{start} + c}{2.0}, \quad \text{length}_x = (c - \text{start}) + 0.08\text{ m}$$
   * Adding wall thickness ($0.08\text{ m}$) to the length closes corner seams cleanly and cuts physics collision checks by ~70%.

3. **Survivor Marker Extraction (`S1`–`S6`):**
   * On every odd row (`r`), a regex scan (`S\d+`) detects survivor labels placed inside $2\text{ m} \times 2\text{ m}$ rooms, computes the cell coordinate `(c + 0.5, (14 - r) + 0.5)`, and generates a uniquely named red cylinder link (`survivor_S1`–`survivor_S6`).

4. **World Centering & Plugin Injection:**
   * All wall links, survivor cylinders, and the green launch pad (`0.50, -0.50` local) are grouped inside `<model name="nidar_maze">` with `<pose>-7.5 -7.5 0 0 0 0</pose>` so the arena sits symmetrically around `(0, 0)`.
   * The world header includes Ignition Gazebo 6's four core systems (`Physics`, `UserCommands`, `SceneBroadcaster`, and `Sensors` with `ogre2`) and spawns `model://airmouse_drone` at `(-7.0, -8.0, 0.25)` with `yaw = 1.5708 rad` (facing North into the entrance).

### Editing the Maze
1. Open the script in Neovim using Replace mode (`:set virtualedit=all colorcolumn=62`, then press `R`) so toggling walls never shifts column alignment.
2. Regenerate the world file from `nidar_ws`:
   ```zsh
   python3 src/airmouse_sim/scripts/build_from_ascii.py
   ```

---

## Drone & Sensor Specifications (`airmouse_drone`)

### Airframe & Actuation
* **Collision Envelope:** $0.38\text{ m} \times 0.38\text{ m} \times 0.12\text{ m}$ ($0.27\text{ m}$ clearance on each side inside $0.92\text{ m}$ corridors).
* **Mass & Inertia:** $1.0\text{ kg}$ ($I_{xx}=I_{yy}=0.008$, $I_{zz}=0.014\text{ kg}\cdot\text{m}^2$).
* **Orientation Cue:** Front rotors (`+X`) are tinted **green**; rear rotors (`-X`) are **grey**.
* **Motion Control:** `<gravity>false</gravity>` paired with `ignition-gazebo-velocity-control-system` listening on `/cmd_vel` (`geometry_msgs/Twist`) for drift-free 3D hover and corridor velocity control during SLAM/Nav2 testing.

### Sensor Suite (Companion Computer & Flight Controller)

#### Stage 1 — Currently Active in `model.sdf`
| Sensor | Subsystem | Mount Pose (`x, y, z, r, p, y`) | Rate | Key Specifications | Ignition Topic |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **2D LiDAR** (`gpu_lidar`) | Companion | `0, 0, +0.05 m` | $15\text{ Hz}$ | $360^\circ$ FOV ($-\pi$ to $+\pi$), $360$ samples ($1^\circ$ res), range $0.12\text{–}12.0\text{ m}$ ($0.01\text{ m}$ res) | `/lidar/scan` |
| **IMU** (`imu`) | Flight Controller | `0, 0, 0` (CoM) | $200\text{ Hz}$ | 3-axis accelerometer + 3-axis gyroscope for attitude & angular velocity | `/imu` |

#### Stage 2 — Full Target Architecture (Modular Add-ons)
| Sensor | Subsystem | Mount Pose (`x, y, z, r, p, y`) | Rate | Key Specifications & Indoor Role | Ignition Topic |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **RGB-D Camera** (`rgbd_camera`) | Companion | `+0.09, 0, +0.01 m`, pitch $+8.6^\circ$ | $15\text{ Hz}$ | $640\times480$ `R8G8B8`, $80^\circ$ HFOV, clip $0.1\text{–}10.0\text{ m}$; survivor color detection & 3D localization | `/camera/image`, `/camera/depth_image`, `/camera/points` |
| **Optical Flow** (`camera`) | Companion / FC | `0, 0, -0.03 m`, pitch $+90^\circ$ | $30\text{ Hz}$ | $160\times120$ `L8` grayscale, $60^\circ$ HFOV; prevents longitudinal LiDAR slip in long parallel corridors | `/optical_flow/image` |
| **Barometer** (`air_pressure`) | Flight Controller | `0, 0, 0` (CoM) | $50\text{ Hz}$ | Static air pressure altitude fallback when downward range is occluded | `/barometer` |
| **Magnetometer** (`magnetometer`) | Flight Controller | `0, 0, 0` (CoM) | $50\text{ Hz}$ | Coarse initial heading only (de-weighted indoors in favor of LiDAR/VO yaw) | `/magnetometer` |

---

## Running the Simulation (Arch Linux / Hyprland / Micromamba)

1. **Activate the ROS 2 environment and set the model resource path** from `nidar_ws`:
   ```zsh
   cd /data/programing/Robotics/NIDAR/nidar_ws
   ros2env
   export IGN_GAZEBO_RESOURCE_PATH=$PWD/src/airmouse_sim/models:$IGN_GAZEBO_RESOURCE_PATH
   ```

2. **Launch Ignition Gazebo 6** (with unscaled XWayland and NVIDIA GLX flags for Hyprland):
   ```zsh
   pkill -9 -f "ign gazebo" 2>/dev/null
   QT_QPA_PLATFORM=xcb QT_AUTO_SCREEN_SCALE_FACTOR=0 QT_SCALE_FACTOR=1 __GLX_VENDOR_LIBRARY_NAME=nvidia \
     ign gazebo -v 4 -r src/airmouse_sim/worlds/nidar_airmouse_arena.sdf
   ```

3. **Bridge `/lidar/scan`, `/imu`, and `/cmd_vel` to ROS 2 Humble** (in a second `ros2env` terminal):
   ```zsh
   ros2env
   ros2 run ros_gz_bridge parameter_bridge \
     /lidar/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan \
     /imu@sensor_msgs/msg/Imu[ignition.msgs.IMU \
     /cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist
   ```
