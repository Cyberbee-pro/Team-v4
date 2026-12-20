# AirMouse autonomy prototype — NIDAR

Read this first. The original simulation README is retained as README.md.
The original SDF world and drone model are byte-for-byte unchanged. This is a
simulation-only prototype, not a flight-certified system.

## Design and file responsibilities

| File | Responsibility |
|---|---|
| src/airmouse_sim/worlds/nidar_airmouse_arena.sdf | Original competition world |
| src/airmouse_navigation/airmouse_navigation/planner.py | Occupancy grid conversions, inflation, frontier selection, A*, route smoothing, body velocity, LiDAR stopping guard |
| src/airmouse_navigation/airmouse_navigation/dstar_lite.py | Incremental D* Lite global planner |
| src/airmouse_navigation/airmouse_navigation/navigator.py | ROS subscriber/controller, goal selection, path validation/replanning, safe velocity publication |
| src/airmouse_navigation/airmouse_navigation/world_map.py | Read actual SDF collisions for offline testing only |
| src/airmouse_navigation/launch/autonomy.launch.py | Start SLAM and navigator |
| tools/test_arena.py | Known-map A* and unknown-map frontier exploration test |
| tools/compare_planners.py | D* Lite/A* comparison after a map change |
| tools/reachability.py | Original launch connectivity vs. ignoring S1 (diagnostic only) |
| tools/run_tests.py | Core unit tests without ROS |
| results/ | Reproducible test output and actual arena plots |

Data path: Gazebo -> /lidar/scan -> SLAM Toolbox -> /map and map->base_link TF
-> frontier viewpoint -> inflated grid A* or D* Lite -> waypoints -> body velocity
-> LiDAR swept stopping distance guard -> /cmd_vel -> Gazebo.

## Stage 1: inspect/run offline tests in Windows VS Code or Linux

Python 3.10+ is recommended. Extract the ZIP, open AirMouse_Autonomy as the
workspace, and run from its root:

    python -m pip install numpy scipy matplotlib
    python tools/run_tests.py
    python tools/test_arena.py
    python tools/test_arena.py --interior
    python tools/compare_planners.py
    python tools/reachability.py

Open results/arena_navigation.png, results/interior_navigation.png,
results/reachability.png and the JSON reports. The tests rasterize the actual
SDF wall boxes, survivor cylinders and launch geometry at 5 cm resolution.
The known-map test is NOT autonomous discovery; the unknown-map test reveals
only synthetic raycast observations to the explorer. Its 360 rays, 3 m effective
range and discrete positions are simplified, independent of Gazebo physics.
An interior start is a second independent test, not a new launch-pad location.
The original arena is never edited by these scripts.

## Stage 2: use with the original ROS 2 Humble + Ignition Fortress environment

Use native Ubuntu 22.04 or the team's already-working environment. WSL2 graphics
may require additional setup. Install ROS 2 Humble, Gazebo Fortress, compatible
ros_gz bridge, SLAM Toolbox, RViz2, colcon and Python system dependencies before
continuing. For standard Ubuntu ROS Humble installations, if missing:

    sudo apt update
    sudo apt install python3-colcon-common-extensions python3-numpy python3-scipy ros-humble-slam-toolbox ros-humble-rviz2 ros-humble-ros-gz

Use the team's working ros_gz version for Fortress; confirm the bridge names
and message versions if installation differs. Never start keyboard teleop at
the same time as the navigator. Do not regenerate the arena using the original
generator: the generator omits drone spawn/world plugins in the current ZIP.

Terminal 1 (from the extracted root):

    source /opt/ros/humble/setup.bash
    colcon build --symlink-install --packages-select airmouse_sim airmouse_navigation
    source install/setup.bash
    ros2 launch airmouse_sim sim.launch.py

Terminal 2 (same root):

    source /opt/ros/humble/setup.bash
    source install/setup.bash
    ros2 launch airmouse_navigation autonomy.launch.py planner:=dstar_lite mode:=explore

To use A* instead, change planner:=astar. The launch starts SLAM by default.
If it is already running, add start_slam:=false. Do not run two SLAM nodes.
The navigator defaults to enabled=false. It publishes zero velocity when disabled.

Terminal 3 (same root):

    source /opt/ros/humble/setup.bash
    source install/setup.bash
    rviz2 --ros-args -p use_sim_time:=true

RViz: Fixed Frame = map. Add Map (/map), LaserScan (/lidar/scan), TF,
Path (/airmouse/path), Pose (/airmouse/goal). Use TopDownOrtho.

Confirm inputs BEFORE enabling:

    ros2 topic list
    ros2 topic hz /lidar/scan
    ros2 topic echo /map --once
    ros2 run tf2_ros tf2_echo map base_link
    ros2 topic info /cmd_vel -v

Verify consistent timestamps, scan frame, initial map position, and only one
command publisher. The original model is assumed level and the LiDAR XY mount
centred and aligned. A valid map and safe footprint are required before motion.

Release motion via:

    ros2 param set /airmouse_navigator enabled true

Stop:

    ros2 param set /airmouse_navigator enabled false

Watch status:

    ros2 topic echo /airmouse/nav_status

For single-goal testing, relaunch with mode:=goal and set an RViz Nav Goal or:

    ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: map}, pose: {position: {x: 0.4, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}"

Example coordinates are relative to the live map, not the SDF world. Select
a reachable known-free goal in RViz, not an obstacle/unknown area. The default
start-to-world alignment assumes the drone has not moved before enabling:
world launch pose (-7,-8), heading north (pi/2). The arena limit prevents
exploring outside the maze. If testing from a different start, set
restrict_arena=false before enabling (and define appropriate test bounds);
the offline interior test does NOT move the live drone. Verify body-frame motion
with a short supervised command test. If Fortress's velocity plugin expects
world-frame commands, relaunch with command_frame:=world after verifying the
launch/world alignment. Do not force movement through HOLD messages.

## Algorithms and tuning

- OccupancyGrid: -1 unknown, 0..20 considered free, other values blocked.
- Resolution: taken from the map; original SLAM config = 0.05 m.
- Drone 0.38 x 0.38 m -> circle radius sqrt(0.19^2+0.19^2) = 0.269 m.
  Inflate with 0.33 m planning radius plus raster half-diagonal. Unknown is
  also inflated. This is conservative. Do not shrink clearance to cheat a test.
- Frontier: known-free next to unknown; choose a reachable nearby safe viewpoint,
  not the actual unknown cell. Temporarily blacklist attempted/blocked targets.
- A*: g+h; geometric heuristic, clearance penalty on live A*; no corner cutting.
- D* Lite: reverse search from goal, g/rhs and key modifier. Repairs changed edges
  and updates moving start on the same grid and goal. Map resizing or changing
  goal resets the search. D* Lite uses geometric costs, hard inflation, not the
  optional A* soft penalty. Both smooth only across safe cells.
- Local safety: 10 Hz nominal controller; max speed 0.22 m/s; check live LiDAR
  against swept stopping segment with 0.25 s reaction allowance, 0.5 m/s^2
  assumed deceleration and circle footprint. Stop, overlay recent scan hits and
  replan; not a full dynamic-object trajectory predictor or guaranteed safety.
- Map/scan timestamps are checked against ROS time as well as monotonic receipt
  time; TF/map/scan timeout checks stop motion on stale localization. Planning
  is synchronous and publishes zero before work. SIGINT/SIGTERM request a
  graceful zero-command shutdown before node/context teardown, with bounded
  publisher acknowledgement when available. Forced termination (for example
  SIGKILL or power loss) bypasses this path and still requires an independent
  hardware or process watchdog; graceful shutdown is not a substitute.
- Holds simulated spawn Z/yaw; no takeoff, landing, motor thrust, altitude
  controller, real sensor fusion or survivor localization in this package.
- D* Lite reuse helps when destination stable and map changes incrementally; a
  new frontier resets it. The actual Python timing test did not show a latency
  advantage over A* in this one scenario. Further optimization is required.

## Verified findings

The original launch-side component contains only 2.32% of all safe grid centres
for radius 0.33 m on the 5 cm test grid. Ignoring S1 in an offline diagnostic
makes all safe centres connected. This result is also consistent on a 2 cm test
grid. S1 constricts a passage; it may still be possible for a smaller or
orientation-aware footprint to negotiate the geometry, but don't bypass safe
clearance in an autonomous system. Discuss with the arena design team or test a
yaw-aware footprint/alternative spawn permitted by competition rules.

Original launch test: 4.67 m known-map route, 7 frontier viewpoints,
100% of reachable safe centres observed, only 4.18% of all free cells observed.
Interior test: 29.25 m planned known-map route, 237 frontier viewpoints,
97.73% of all free cells observed. 525.8 m travelled in the discrete exploration
test; inefficient and not competition-ready. Need frontier cluster/information
gain scoring, revisit suppression and mission-time optimization before deployment.

Core unit tests and offline geometry regressions pass; this environment does
not have ROS/Gazebo, so the ROS adapter, plugin compatibility, TF, timing,
and physical flight are not live-verified. Test cautiously in simulation first.
No changes to the supplied world or model. The only original code change is
installation of config/*.yaml in airmouse_sim/setup.py. Stale build/install/log
and duplicate nested empty package scaffolding are omitted from the new archive.
