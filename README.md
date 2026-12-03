# ros2_gazebo_mestrado — Agrobot simulation

ROS 2 workspace for **Agrobot**, a 4-wheel skid-steer agricultural robot, built for a master's
thesis on localization and navigation in crop fields. The robot drives through a plantation or
an olive grove, stops at given points and photographs the plants, knowing where each photo was
taken.

The official simulator is **Webots** (package `agrobot_webots`). The Gazebo packages are earlier
work and are no longer used ([below](#gazebo-earlier-work)).

- ROS 2 **Jazzy** (Ubuntu 24.04, under WSL2)
- Webots **R2025a**, installed on Windows (`WEBOTS_HOME=/mnt/c/Program Files/Webots`) and driven
  from WSL by `webots_ros2_driver` 2025.0.0
- Nav2 1.3.x, rtabmap_ros 0.23

**Documentation** (in Portuguese):
- [claude/manual.md](claude/manual.md): how to run it, what each part does and why, and the
  results. It is the reference for everything below.
- `site/estudo.html`: the algorithm behind each node (equations, parameters, results), written
  for the thesis defense.
- `site/index.html`: an explanatory 3D site (robot, sensors, node graph, results, next steps),
  also online at https://kkauems.github.io/ros2_gazebo_mestrado/.

## Current state

The official configuration is also the launch default:

- **Worlds:** `plantation_field.wbt` (6 rows of corn-like plants, 1.8 m lanes, uneven ground) and
  `olive_grove.wbt` (a traditional olive grove on a 4–5% slope, 7 × 7 m tree grid). The arena
  (`obstacle_arena.wbt`) is legacy.
- **Localization:** a `robot_localization` EKF (wheels + IMU) plus visual SLAM with RTAB-Map (RGB-D
  camera, and the 3D LiDAR cloud in the ICP that registers the loop closures; the pose is the EKF
  corrected by them), `ekf:=true vslam:=true`. Lidar SLAM (slam_toolbox, `slam:=true`) is kept
  only for comparison.
- **Navigation:** Nav2 (NavFn planner, Regulated Pure Pursuit controller) with waypoint missions
  (`waypoints:=<list>`), and each waypoint checked against the robot's footprint before the
  mission starts.
- **Safety layer:** two Nav2 `collision_monitor`s with the low safety LiDAR (2D, 360°, 15 cm above
  the ground) slow the robot down and stop it before any command reaches the wheels
  (`safety:=true`, default). It is not a certified safety system.
- **Realistic sensor noise** (`sensor_noise:=true`, default), taken from datasheets: IMU (gyro
  noise, bias and scale error), wheel encoders, both LiDARs and the depth camera.
- **Olive grove corrections**, on by default there: heading from the angle of the tree rows in
  the 3D LiDAR (`row_heading:=auto`), calibrated wheel radius (`wheel_radius_scale:=auto`) and
  downhill slip from the IMU tilt (`lateral_correction:=auto`). The calibration is per noise
  seed, in `config/wheel_calibration.yaml`.
- Also: a wheel-slip check with the camera's visual odometry, an RGB data acquisition camera
  (`data_camera:=true`), teleoperation with priority over Nav2 (`teleop:=joy|keyboard`) and a web
  operator page (`operator:=true`).

Almost everything was validated in the cloud (Linux, headless, no GPU); tests on Windows/WSL and
with RViz on screen are still few.

## Results

Final battery (cloud, 2026-11-20): EKF + VSLAM mapping from scratch, with noise, the 3D LiDAR and
the safety layer, 5 runs per case (noise seeds 101 to 505). ATE is the RMS error of the estimated
position along the whole run; "on target" means the robot was really within 0.5 m of the
waypoint.

| Case | ATE (m) | Max. error (m) | On target |
|---|---|---|---|
| Case 2, plantation, out and back (~26 m) | 0.10 ± 0.04 | 0.20 ± 0.08 | 100% |
| Case 3, plantation, serpentine (~51 m) | 0.22 ± 0.18 | 0.46 ± 0.29 | 91 ± 11% |

Olive grove after the corrections above (cloud, 2026-11-23 to 26, the same 5 seeds, one run per
seed and configuration). "Before" already has the heading corrections; the default adds the
calibrated radius and the IMU slip correction:

| Case | Before | Default |
|---|---|---|
| Case 4, out and back (~160 m) | ATE 0.91 ± 0.16 m, 29% on target | ATE 0.41 ± 0.11 m, 67% on target |
| Case 5, up and down the slope (~115 m) | ATE 0.63 ± 0.15 m, 48% on target | ATE 0.63 ± 0.08 m, 50% on target |

In case 4 the default was better in all 5 seeds (paired t-test, p = 0.004); case 5 is a tie.
The per-seed tables are in section 7 of the manual and the person-in-the-way tests of the safety
layer in section 5. The earlier method comparison with ideal sensors (EKF × lidar SLAM × VSLAM,
October) is in `site/estudo.html` (section 10) and on the Results tab of the 3D site.

## Setup

```bash
sudo apt install ros-jazzy-webots-ros2 ros-jazzy-navigation2 ros-jazzy-rviz2 \
                 ros-jazzy-robot-state-publisher ros-jazzy-robot-localization \
                 ros-jazzy-rtabmap-ros ros-jazzy-slam-toolbox \
                 ros-jazzy-joy ros-jazzy-teleop-twist-joy \
                 ros-jazzy-rosbridge-suite python3-opencv
cd ~/projects/ros2_gazebo_mestrado
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select agrobot_description agrobot_webots
source install/setup.bash
```

- Webots runs on Windows. `webots_ros2_driver` finds it through `WEBOTS_HOME`, so that variable
  must point to the Windows install.
- Rebuild `agrobot_webots` after editing anything in it: the launch files read the installed
  copies (`install/agrobot_webots/share/...`). Include `agrobot_description` when the URDF
  changes.
- If `colcon build` fails with `File exists` (for example on `meshes/chassis.stl`) or after
  switching branches: `rm -rf build/agrobot_webots install/agrobot_webots` and build again.
- If a launch was killed with SIGKILL, leftover Nav2 nodes disturb the next run: `pkill -9 -f nav2_`.

## Running

```bash
# Plantation, EKF + VSLAM, mapping (the defaults; the map goes to dados/vslam/plantation_field.db)
ros2 launch agrobot_webots simulation.launch.py

# Olive grove
ros2 launch agrobot_webots simulation.launch.py world:=olive_grove.wbt

# A study case mission
ros2 launch agrobot_webots simulation.launch.py world:=olive_grove.wbt waypoints:=caso4_olival_ida_volta

# Localize on a saved map instead of mapping (the file isn't changed)
ros2 launch agrobot_webots simulation.launch.py vslam_localization:=true

# Map by driving (keyboard in another terminal: ros2 run agrobot_webots teleop_keyboard)
ros2 launch agrobot_webots simulation.launch.py world:=olive_grove.wbt vslam_db:=olival_mapa1 \
    nav:=false teleop:=keyboard

# Web operator page at http://localhost:8080, with the acquisition camera on
ros2 launch agrobot_webots simulation.launch.py world:=olive_grove.wbt data_camera:=true \
    operator:=true rviz:=false
```

The launch opens Webots with the world, the robot driver, `robot_state_publisher`, the safety
layer, Nav2 and RViz; closing Webots ends it. The main arguments (all of them are in section 2 of
the manual):

| Argument | Default | Effect |
|---|---|---|
| `world` | `plantation_field.wbt` | World in `agrobot_webots/worlds/`; `olive_grove.wbt` is the olive grove |
| `ekf`, `vslam` | `true` | EKF and RTAB-Map. VSLAM needs `ekf`, `camera` and `lidar3d`: turning one of them off also needs `vslam:=false` |
| `vslam_localization` | `false` | Localize on a saved map instead of mapping |
| `vslam_db` | `dados/vslam/<world>.db` | RTAB-Map database (the map). Mapping starts empty; an existing map with the same name is renamed with its date |
| `waypoints` | (empty) | Waypoint list in `config/waypoints/` (without `.yaml`), a `.yaml` path, or `rviz` to click the points |
| `safety` | `true` | Safety layer. `false` only for comparison |
| `sensor_noise`, `noise_seed` | `true`, `0` | Sensor noise; seed `0` draws a new one. The wheel calibration exists only for the seeds in `config/wheel_calibration.yaml` |
| `data_camera` | `false` | RGB data acquisition camera; the photos go to `dados/fotos/` |
| `teleop` | (empty) | `joy` or `keyboard` |
| `operator` | `false` | Web operator page (port 8080) |
| `slam` | `false` | Lidar SLAM, for comparison. With VSLAM on it runs without TF; alone, `slam:=true vslam:=false` |

Everything the simulation writes goes to `dados/` at the project root, which git ignores:
`dados/missions/` (mission CSVs), `dados/fotos/` (acquisition camera) and `dados/vslam/` (RTAB-Map
databases).

### Study cases and evaluation battery

| List | World | Route |
|---|---|---|
| `caso2_plantacao_ida_volta` | plantation | ~26 m: lane y = 0 and back along y = 1.8 |
| `caso3_plantacao_serpentina` | plantation | ~51 m through four lanes |
| `caso4_olival_ida_volta` | olive grove | ~160 m: lane y = 0 to the east headland and back along y = 7 |
| `caso5_olival_encosta` | olive grove | ~115 m: up the slope across the rows at x = 8, down at x = 29 |

`caso1_arena_circuito` (arena) is legacy. Each mission writes a `*_waypoints.csv` (one row per
waypoint) and a `*_trajetoria.csv` (estimated and true pose at 5 Hz) to `dados/missions/`; the true
pose comes from the Webots Supervisor (`/ground_truth/odom`) and is used only for measuring.

```bash
python3 agrobot_webots/scripts/bateria.py            # cases 2 to 5, seeds 101 202 303 404 505 (--headless in the cloud)
python3 agrobot_webots/scripts/estatistica_bateria.py dados/bateria/<date> --por-rodada
```

## Repository layout

```
agrobot_webots/            Webots simulation (ament_python): the official package
  agrobot_webots/            nodes: agrobot_driver (Webots plugin, sensor noise), waypoint_mission,
                             waypoint_check, row_heading, slope_slip, wheel_calibration,
                             wheel_slip_monitor, lidar_merge, stable_map, cmd_vel_mux,
                             teleop_keyboard, data_recorder, operator_bridge, operator_web, ...
  launch/simulation.launch.py  everything above; navigation.launch.py (Nav2 servers only)
  config/                    EKF, RTAB-Map, Nav2, collision_monitor, wheel calibration, waypoint lists
  worlds/, protos/           plantation_field, olive_grove (generated by scripts/, don't edit by
                             hand) and the legacy arena; robot, plant, tree and camera PROTOs
  scripts/                   world generators, bateria.py, estatistica_bateria.py,
                             summarize_missions.py, teste_pessoa.py, avaliar_aquisicao.py, ...
  web/                       the operator page
  test/                      unit tests
agrobot_description/       URDF and meshes, shared with Gazebo
site/                      3D explanatory site and estudo.html (published by .github/workflows/pages.yml)
claude/manual.md           the manual
agrobot_gazebo/, agrobot_control/   Gazebo, earlier work
```

## Known limits

From the manual (section 11), in short:

- The 3D LiDAR is the most expensive part of the simulation: without a GPU, Webots runs at about
  0.15× real time with the camera, RTAB-Map and Nav2.
- The sensor noise is white and Gaussian except for the gyro bias: no depth holes or false edges,
  no LiDAR reflections, no temperature drift.
- In the olive grove some error remains after the corrections (ATE 0.41 m in case 4 and 0.63 m in
  case 5, maximum error near 1 m, 41% of the waypoints more than 0.5 m off), and in some runs
  RTAB-Map shifts the map 1 to 2 m on the way back.
- The wheel calibration is done by the developer against the Webots true pose, and the plantation
  isn't calibrated.
- The safety LiDAR only sees what crosses its plane at 15 cm.
- Four `__pycache__/` files are still tracked by git (the folder is in `.gitignore`).

## Gazebo (earlier work)

```bash
ros2 launch agrobot_gazebo simulation.launch.py   # obstacle_arena_world.sdf + spawn + bridge
```

Not used or maintained anymore. `agrobot_control` (`obstacle_avoidance.py`,
`stability_monitor.py`) won't run as is: the files sit in the package root, not in the Python
module, and `stability_monitor` has no entry point.
