# warehouse-bot-sim

[![tests](https://github.com/swayanshree07-gif/warehouse-bot-sim/actions/workflows/tests.yml/badge.svg?branch=main)](https://github.com/swayanshree07-gif/warehouse-bot-sim/actions/workflows/tests.yml)

A simulated warehouse where robots move boxes between shelves. It runs in
**NVIDIA Isaac Sim 6.2** (headless) and talks **ROS 2 Jazzy**. One robot can
map the warehouse with SLAM (slam_toolbox), drive with Nav2 and move a box when
it gets a `MoveBox` ROS 2 action. In **fleet mode**, three namespaced robots
(`robot1..3`) share the warehouse. A fleet manager gives each pick/drop task to
the nearest free robot and uses grid-cell reservations to keep the robots from
colliding or deadlocking. It also reports throughput metrics. One launch script
starts everything, and it can record a rosbag and an mp4 video of the run.

![Three robots moving boxes in the headless Isaac Sim warehouse](docs/media/isaac_fleet_demo.gif)

*Headless Isaac Sim fleet run (`scripts/launch_all.sh --fleet --tasks --media`), 3.2x speed: overview camera (left) and robot1 chase camera (right).*

Why it is interesting: the whole stack (physics, lidar, ROS 2 bridge, SLAM,
localisation, docking, multi-robot traffic control, metrics and video capture)
runs headless on an 8 GB laptop GPU. The fleet logic also runs in a small 2D
simulator without a GPU, so it can be tested in seconds.

### Key features and results
- **Warehouse scene:** a 10 m x 8 m room with 4 racks (3 slots each) and 10
  boxes. All collision shapes are simple primitives.
- **Own robot:** a differential-drive base with a lift and a fork-style
  virtual gripper, a 2D lidar (`/scan`, 360 beams, 10 Hz), `/odom`, TF and
  `/joint_states`.
- **Mapping and navigation:** slam_toolbox mapping (a scripted run reaches
  100 % coverage of the free area), then Nav2 + AMCL on the saved map, or Nav2
  on slam_toolbox's live map.
- **Lidar docking:** the robot fits the rack's front face in `/scan` and docks
  without relying on AMCL. 10/10 trials were within 3 cm / 3°; boxes were
  placed about 1.3 cm from the slot centre.
- **Task server:** the `MoveBox` action (`box_id`, `target_shelf`,
  `target_slot`) with a queue. Invalid goals (missing box, occupied slot) are
  aborted with a reason.
- **Fleet of 3 robots:** nearest-free-robot assignment, box/slot claims, A* on
  a 0.5 m grid, per-tick cell reservations, deadlock detection with a priority
  yield, plus tasks/hour, idle % and traffic-wait metrics.
- **Results:** the light 2D sim scenario finishes 9/9 tasks at 337.5 tasks/h
  with 0 collisions (2 deadlocks resolved). Isaac fleet runs completed 6/6 and
  5/6 tasks. Peak VRAM is about 1.2 GB (fleet) to 1.6 GB (single robot with
  cameras).
- **Recording:** filtered rosbags (mcap + zstd) and overview/chase camera
  videos from the headless sim.

| Light 2D fleet sim (same fleet + traffic code) | Fleet utilisation from real reports |
|---|---|
| ![lightsim](docs/media/lightsim_fleet.gif) | ![utilisation](docs/media/fleet_utilisation.png) |
| `scripts/run_lightsim.py` scenario: 9 tasks, 0 collisions, 2 deadlocks resolved | Busy / traffic-wait / idle per robot (lightsim vs `out/fleet_isaac_report.json`) |

Known limitation: in Isaac, the fleet's separation check uses AMCL poses. These
update slowly while a robot stands still (about 0.5 Hz), so a run can still
have one close approach.

### How it works

```
                       ROS 2 Jazzy, ROS_DOMAIN_ID=21, localhost only
 ┌──────────────── Isaac Sim 6.2 (headless, sim/run_fleet_sim.py) ───────────────┐
 │ warehouse scene (4 racks, 10 boxes)   robot1..3: diff drive + lift + gripper  │
 │ OmniGraph: /clock /robotN/{cmd_vel,odom,scan,joint_states}  TF robotN/odom->… │
 │ box_handler: /robotN/lift/*, /robotN/gripper/{attach,detach}, /boxes          │
 │ media.py: overview + chase cameras -> PNG -> mp4                              │
 └───────────────▲───────────────────────────────┬───────────────────────────────┘
        cmd_vel, │ gripper/lift                  │ scan, odom, TF, /boxes
 ┌───────────────┴───────────┐   ┌───────────────▼──────────────────────────────┐
 │ scripts/fleet_isaac.py    │◄──┤ fleet_localization.launch.py                 │
 │  └ fleet_exec.FleetExecutor│   │ map_server (/map) + per robot RSP + AMCL     │
 │     ├ fleet.py  nearest-free assignment, FIFO, box/slot claims              │
 │     ├ traffic.py grid roadmap, A*, cell reservations, deadlock yield        │
 │     ├ rack_align.py lidar rack-face docking                                 │
 │     └ metrics.py tasks/h, idle %, traffic wait                              │
 └───────▲───────────────┬───┘   └──────────────────────────────────────────────┘
 /fleet/tasks (String     │ /fleet/status (JSON)
 "box_id shelf_id")       ▼
   scripts/fleet_client.py            rosbag (mcap) of /robotN/*, /fleet/*, /boxes, /tf, /map
```

Single-robot mode (`launch_all.sh` without `--fleet`) uses `sim/run_sim.py`,
Nav2 with AMCL or slam_toolbox, and the `task_manager` MoveBox action server.
The light 2D simulator (`warehouse_tasks/lightsim.py`) runs the same fleet
logic without a GPU for fast tests.

#### Data flow

```mermaid
flowchart LR
  C[fleet_client.py] -- "/fleet/tasks<br/>'box_id shelf_id'" --> FM
  subgraph FM[fleet_isaac.py / fleet_manager]
    F[fleet.py<br/>nearest-free assignment] --> T[traffic.py<br/>A* + cell reservations]
    T --> R[rack_align.py<br/>lidar docking]
    F --> M[metrics.py]
  end
  subgraph SIM[Isaac Sim 6.2 headless]
    S[run_fleet_sim.py<br/>3 robots, 4 racks, 10 boxes]
    BH[box_handler<br/>lift + gripper]
  end
  FM -- "/robotN/cmd_vel" --> S
  FM -- "lift / gripper srv" --> BH
  S -- "/robotN/scan, odom, TF" --> L[map_server + AMCL x3]
  L -- "map->odom TF" --> FM
  BH -- "/boxes" --> FM
  FM -- "/fleet/status JSON" --> C
  S -. "/robotN/*, /fleet/*, /tf" .-> B[(rosbag mcap)]
  S -. "camera frames" .-> V[media.py -> mp4]
```

#### Fleet task pipeline

Each task is a string `"box_id shelf_id"`. The manager waits until the box and
a target slot are free, picks the idle robot with the shortest roadmap path, and
then moves it cell by cell under reservations:

```mermaid
flowchart TD
  A[Task 'box shelf' received] --> B{box free and<br/>target slot free?}
  B -- no --> Q[keep pending, retry] --> B
  B -- yes --> D[assign nearest idle robot<br/>by roadmap path length]
  D --> E[plan A* on 0.5 m grid<br/>reserve cells]
  E --> F{next cell reserved<br/>by another robot?}
  F -- yes --> G{deadlock?}
  G -- yes --> H[lower priority robot yields<br/>to a refuge cell] --> E
  G -- no --> W[wait one tick] --> F
  F -- no --> P[move to pick pose]
  P --> K[lidar rack-face dock,<br/>lift + gripper attach]
  K --> X[route to drop pose] --> Y[dock, detach, lower lift]
  Y --> Z[task done: update registry,<br/>metrics, robot idle]
```

![Overview camera frames from the fresh run, about 8 s apart](docs/media/isaac_overview_strip.png)
*Overview camera, one frame every 8 s. In this 6-minute window robot1 finished
box_00 at t=151 s and robot3 finished box_04 at t=299 s. The full 6-task set
takes about 9 minutes.*

![Task timeline of the Isaac fleet run](docs/media/isaac_task_timeline.png)
*Per-task assign-to-done times from `out/fleet_isaac_report.json` (6/6 tasks).*

#### Single robot: mapping, Nav2 and MoveBox

![Occupancy maps built by slam_toolbox](docs/media/slam_maps.png)
*Saved slam_toolbox maps: the packaged warehouse map and a later re-check run;
the four racks and walls are visible.*

- **Nav2** (`ros_ws/src/warehouse_bringup/config/nav2.yaml`): map_server + AMCL, NavFn (A*) planner,
  Regulated Pure Pursuit controller (0.4 m/s). The packaged map is
  `ros_ws/src/warehouse_bringup/maps/warehouse.{pgm,yaml}`. Its origin is the
  spawn pose world (-2, 0, 0), so map = world + (2, 0).
- **Registry**: `ros_ws/src/warehouse_bringup/config/registry.yaml` is
  generated by `python3 sim/registry_gen.py` (`--check` reports a stale file).
  It lists every shelf slot with its centre, a Nav2 `approach` pose (0.9 m from
  the slot) and a gripper `dock` pose (0.5 m), plus the starting box placement.
- **Task manager** (`warehouse_tasks`): serves `MoveBox` on `/move_box`, one goal
  at a time. Steps: NAV_TO_PICK → DOCK_PICK → LIFT (attach + lift 3 cm) →
  UNDOCK_PICK → NAV_TO_PLACE → DOCK_PLACE → LOWER (lift 0 + detach) → RETREAT.
  `backend:=mock` runs the same state machine without the sim.
- **Docking**: at the approach pose the robot fits the rack's front face in
  `/scan` and computes the dock pose relative to itself. If the lateral error
  is above 2 cm, it reverses 0.35 m and line-tracks in. If the rack is not
  recognised, it falls back to an AMCL-only dock (also available with
  `lidar_dock:=false`).
- **Gripper**: a virtual fork gripper. `attach` creates a fixed joint to the box
  whose centre is within 0.10 m of the grip point (0.50 m ahead of
  `base_link`). Raising the lift by 3 cm takes the box off the rack.
- **Frames**: `map` → `odom` → `base_link` → `base_footprint`, wheels,
  `lift_link`, `laser`. Everything uses sim time (`use_sim_time:=true`).

<details>
<summary>ROS 2 interfaces (topics, services, actions)</summary>

| Name | Type | Notes |
|---|---|---|
| `/clock` | rosgraph_msgs/Clock | sim time |
| `/cmd_vel`, `/robotN/cmd_vel` | geometry_msgs/Twist | drive the base |
| `/odom`, `/robotN/odom` | nav_msgs/Odometry | ground truth relative to the spawn pose |
| `/scan`, `/robotN/scan` | sensor_msgs/LaserScan | 360 beams, 1°, 10 Hz |
| `/joint_states` | sensor_msgs/JointState | wheels and lift |
| `/lift/command`, `/lift/height` | std_msgs/Float64 | metres, 0–0.30 |
| `/gripper/attach`, `/gripper/detach` | std_srvs/Trigger | virtual gripper |
| `/gripper/held` | std_msgs/String | id of the held box |
| `/boxes` | warehouse_interfaces/BoxStates | ground truth, ~10 Hz, map frame |
| `/move_box` | warehouse_interfaces/MoveBox (action) | single-robot task server |
| `/fleet/tasks` | std_msgs/String | `"box_id shelf_id"` |
| `/fleet/status` | std_msgs/String (JSON) | assignments and progress |
| `/robotN/amcl_pose` | geometry_msgs/PoseWithCovarianceStamped | per-robot AMCL |

In fleet mode the lift and gripper topics are namespaced as `/robotN/lift/*` and
`/robotN/gripper/*`, and the TF frames are prefixed with `robotN/`.
</details>

<details>
<summary>Repository layout</summary>

```mermaid
flowchart LR
  root[warehouse-bot-sim] --> env[env.sh<br/>ROS_DOMAIN_ID=21]
  root --> sim[sim/<br/>Isaac scene, robots, sensors,<br/>ROS graphs, media capture]
  root --> scripts[scripts/<br/>launch_all / launch_fleet,<br/>fleet_isaac, check_*.sh]
  root --> ws[ros_ws/src/]
  ws --> bu[warehouse_bringup<br/>URDF, Nav2/SLAM params, map, registry]
  ws --> it[warehouse_interfaces<br/>MoveBox.action, BoxState]
  ws --> tk[warehouse_tasks<br/>task_manager, fleet, traffic, lightsim]
  root --> tests[tests/<br/>pytest, no GPU]
  root --> tools[tools/make_media.py<br/>README media]
  root --> docs[docs/media/<br/>GIFs + charts]
  root --> out[out/<br/>logs, maps, bags, videos - git-ignored]
```

| Path | Contents |
|---|---|
| `env.sh` | project environment (source it before anything else) |
| `sim/warehouse_layout.py` | room/shelf/box geometry (single source of truth) |
| `sim/scene.py` | builds the warehouse USD stage (primitive collisions) |
| `sim/robot_params.py`, `sim/robot.py` | robot geometry + kinematics; builds the robot articulation |
| `sim/ros_graphs.py`, `sim/sensors.py` | OmniGraph ROS 2 graphs; 2D lidar (PhysX raycast) |
| `sim/run_sim.py` | single-robot headless sim runner |
| `sim/run_fleet_sim.py`, `sim/fleet_layout.py`, `sim/fleet_boxes.py` | 3-robot scene, spawn poses, per-robot box handling |
| `sim/box_handler.py`, `sim/box_state.py` | in-sim lift/gripper node, `/boxes` ground truth |
| `sim/media.py` | overview + chase cameras → PNG frames |
| `sim/urdf_gen.py`, `sim/registry_gen.py` | generate the URDF and the shelf/box registry (`--check` for staleness) |
| `sim/geometry2d.py`, `sim/map_eval.py` | 2D ground truth; map quality (coverage, occupied-cell IoU) |
| `ros_ws/src/warehouse_bringup` | URDF, launch files, slam_toolbox + Nav2 params, saved map, registry |
| `ros_ws/src/warehouse_interfaces` | `MoveBox.action`, `BoxState.msg`, `BoxStates.msg` |
| `ros_ws/src/warehouse_tasks` | `task_manager`, `rack_align.py`, `line_track.py`, `fleet.py`, `traffic.py`, `fleet_exec.py`, `fleet_manager.py`, `lightsim.py`, `metrics.py` |
| `scripts/` | launchers, drivers, probes, `check_*.sh` checks (`lib.sh`: cleanup helpers) |
| `tests/` | pytest tests that run without Isaac Sim |
| `tools/make_media.py`, `docs/media/` | regenerate the README charts and lightsim GIF |
| `out/` | logs, maps, bags, media (git-ignored) |
</details>

## System requirements

| Item | Requirement |
|---|---|
| OS | Ubuntu 24.04 (Linux x86_64); needed for ROS 2 Jazzy |
| CPU / RAM | modern multi-core CPU, **16 GB RAM** (single-robot runs peaked at about 7.8 GB) |
| GPU | NVIDIA RTX GPU with a current driver. Tested on an RTX 5050 Laptop with **8 GB VRAM**; peak use is about 1.2–1.6 GB. Not needed for the light sim and unit tests. |
| Disk | about 20 GB for Isaac Sim and ROS 2; keep `out/` under about 4 GB (a 10-minute fleet bag is about 55 MB, camera frames about 11 MB per minute) |
| Python | 3.12 (system `python3` for ROS 2 and tests; Isaac Sim brings its own 3.12 venv) |
| Isaac Sim | **6.2**, pip install in a venv at `~/omniverse/isaacsim-env` (the path `env.sh` expects), with the `isaacsim.ros2.bridge` extension |
| ROS 2 | **Jazzy** at `/opt/ros/jazzy` with slam_toolbox and Nav2 |
| Isaac Sim ROS workspace | `~/IsaacSim-ros_workspaces/jazzy_ws/install` (NVIDIA's `IsaacSim-ros_workspaces`, built for Jazzy). Optional: `env.sh` skips it if missing. |

System packages (ROS 2 Jazzy apt repository already set up):
```bash
sudo apt install ros-jazzy-desktop ros-jazzy-slam-toolbox ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup ros-jazzy-rosbag2-storage-mcap ros-jazzy-rmw-fastrtps-cpp \
  python3-colcon-common-extensions python3-pytest python3-yaml python3-numpy \
  python3-flake8 python3-matplotlib python3-pil ffmpeg
```

Isaac Sim 6.2 (follow NVIDIA's pip install guide; in short):
```bash
python3.12 -m venv ~/omniverse/isaacsim-env
source ~/omniverse/isaacsim-env/bin/activate
pip install "isaacsim[all,extscache]==6.2.*" --extra-index-url https://pypi.nvidia.com
deactivate
```

Optional items:
- **ffmpeg**: without it, `--media` still saves PNG frames but no mp4 is made
  (`make_video.sh` prints `VIDEO_FAIL`), and one media test is skipped.
- **python3-matplotlib / python3-pil**: only for `tools/make_media.py` (README charts).
- **flake8**: only for `scripts/lint.sh`.
- **No GPU / no Isaac Sim**: you can still build the workspace and run the unit
  tests, the light 2D fleet sim and the mock task-manager check.

The project uses its own ROS network: `ROS_DOMAIN_ID=21` with
`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, so it does not see other ROS 2
programs on the machine or the network.

## How to run

1. **Clone the repository.**
   ```bash
   git clone https://github.com/swayanshree07-gif/warehouse-bot-sim.git
   cd warehouse-bot-sim
   ```

2. **Check the environment.** This checks the domain, the paths and the required packages.
   ```bash
   scripts/check_env.sh
   ```
   If it reports a missing path, install the item from
   [System requirements](#system-requirements) or fix the path at the top of `env.sh`.

3. **Build the ROS 2 workspace and load the environment.**
   ```bash
   scripts/build_ws.sh
   source ./env.sh
   ```
   `build_ws.sh` regenerates the URDF and runs `colcon build` in `ros_ws/` in a
   clean shell (only `/opt/ros/jazzy` and the system `python3`, never the Isaac
   venv). `env.sh` activates the Isaac Sim venv, sources ROS 2 Jazzy, the bridge
   workspace and `ros_ws/install`, and sets domain 21. **Run `source ./env.sh` in
   every new shell you use for this project.**
   If `colcon build` picks up the wrong Python, always build with
   `scripts/build_ws.sh`, not with a plain `colcon build`.

4. **Run the fleet demo** (3 robots, 6 pick/drop tasks, bag + video):
   ```bash
   scripts/launch_all.sh --fleet --tasks --record --media
   ```
   **What you should see:** `FLEET_READY` once the sim, the AMCL nodes and the
   fleet manager are up. The 6 tasks then run (about 9 minutes), and the stack
   stops by itself. The output goes to:
   - `out/fleet_isaac_report.json`: per-task times, tasks/hour, idle %
   - `out/bags/run_<date>_<time>/`: rosbag of `/robotN/*`, `/fleet/*`, `/boxes`, `/tf`, `/map`
   - `out/media/run_<date>_<time>/`: `overview.mp4`, `chase.mp4` and the side-by-side `demo.mp4`
   - `out/logs/launch_fleet_*.log`: logs

   To send your own tasks, start without `--tasks` and, after `FLEET_READY`,
   run this in a second shell:
   ```bash
   source ./env.sh
   python3 scripts/fleet_client.py "box_00 shelf_D" "box_04 shelf_A"
   ```

5. **Run the tests and checks.** Start with the fast ones (no GPU):
   ```bash
   python3 -m pytest -q tests/                       # ~170 tests, ~2 s
   scripts/lint.sh                                   # flake8 + bash -n
   timeout 120 python3 scripts/run_lightsim.py -v    # 3 robots, 9 tasks in the 2D sim
   timeout 300 scripts/check_fleet_robustness.sh     # fleet logic, 3 runs
   ```
   Latest run: all 172 tests and 13 non-GPU checks pass; the Isaac Sim checks were skipped (GPU busy). See [full results](docs/TEST_RESULTS.md).
   Run pytest in a shell **without** `env.sh` (the Isaac venv has no pytest).
   Expected: `170 passed, 1 skipped` and `PASS` from `run_lightsim.py`
   (9/9 tasks, 0 collisions, about 337.5 tasks/h; the report is written to
   `out/fleet/lightsim.json`).
   Then run the full Isaac fleet scenario:
   ```bash
   timeout 1000 scripts/check_fleet_isaac.sh         # 3 robots, 6 tasks (~8-12 min)
   ```
   Every check prints `ok`/`FAIL` lines and ends with `<name>: PASS|FAIL`
   (exit code 0 = PASS).

### Single-robot mode
```bash
scripts/launch_all.sh [--slam] [--seconds 600] [--record [DIR]] [--media [DIR]]
```
This starts the sim (robot at world (-2, 0) = map origin), Nav2 (AMCL on the
packaged map, or slam_toolbox from an empty map with `--slam`) and
`task_manager`. A health check then runs and prints `ALL_READY`. Then, in a
second shell:
```bash
source ./env.sh
python3 scripts/move_box.py box_09 shelf_D        # optional slot: box_09 shelf_D 2
```
This prints feedback and a `MOVE_BOX_RESULT` line. The stack stops when the
sim time ends, when any part exits, or on Ctrl-C, and prints `ALL_STOPPED`.
`--record` writes a bag (about 2 MB per minute) to `out/bags/`, `--media` writes
the camera videos to `out/media/`, and logs go to `out/logs/launch_all_*.log`.

### Options

| Option | Meaning |
|---|---|
| `--fleet` | 3 robots + fleet manager instead of the single robot (must be the first option) |
| `--tasks` | (fleet) send the 6 demo tasks and stop when they are done |
| `--slam` | (single) map with slam_toolbox instead of AMCL on the saved map |
| `--seconds N` | sim run time (default 600, capped at 840) |
| `--record [DIR]` | record a filtered rosbag (mcap + zstd) |
| `--media [DIR]` | capture overview + chase camera frames and build mp4s |

<details>
<summary>Starting the parts one by one</summary>

```bash
scripts/run_sim.sh --seconds 600 --start=-2,0,0   # headless sim + ROS 2 bridge, prints LAUNCH_READY
```
In a second shell (`source ./env.sh` first):
```bash
ros2 launch warehouse_bringup description.launch.py      # robot_state_publisher (URDF)
ros2 launch warehouse_bringup slam.launch.py             # + slam_toolbox -> /map
ros2 launch warehouse_bringup nav2.launch.py             # Nav2 + AMCL on the packaged map
ros2 launch warehouse_bringup nav2.launch.py slam:=true  # Nav2 on slam_toolbox's live map
ros2 launch warehouse_tasks task_manager.launch.py backend:=ros   # or backend:=mock (no sim)
python3 scripts/move_box.py box_09 shelf_D
python3 scripts/cmd_vel_driver.py 0.5,0,2 0,1,1.5        # open loop: vx,wz,seconds segments
python3 scripts/waypoint_driver.py h:90 2,0 2,3          # closed loop on /odom: x,y or h:deg
python3 scripts/nav_probe.py --sim-log out/logs/run_sim.log --goal 3.5,0,0   # NavigateToPose
python3 scripts/gripper_cmd.py lift 0.03                 # lift to 3 cm
python3 scripts/gripper_cmd.py attach                    # or: detach
python3 scripts/health_check.py [--slam]                 # HEALTH_PASS / HEALTH_FAIL
scripts/map_warehouse.sh       # sim + SLAM + exploration -> out/maps/warehouse.{pgm,yaml}
```
Fleet parts:
```bash
ros2 launch warehouse_bringup fleet_localization.launch.py   # map_server + RSP + AMCL per robot
python3 scripts/fleet_follow.py robot1=x,y robot2=x,y robot3=x,y   # drive to map-frame goals
```
Camera capture: `sim/run_sim.py --capture DIR [--capture-every 0.5] [--capture-res 480x270]`
writes PNGs to `DIR/<camera>/`, and `scripts/make_video.sh DIR [FPS]` turns them
into mp4s (10 fps by default).
</details>

<details>
<summary>All checks</summary>

No GPU needed:
```bash
scripts/check_env.sh                 # environment isolation + required packages
scripts/check_description.sh         # colcon build + URDF static TFs (~15 s)
scripts/check_interfaces.sh          # warehouse_interfaces builds (~15 s)
scripts/check_task_manager.sh        # MoveBox server, mock backend (~30 s)
scripts/check_fleet_manager.sh       # fleet_manager node, light backend, 6 tasks (~30 s)
scripts/check_fleet_scenario.sh      # light sim 3 robots / 9 tasks + tasks/h floor (MIN_TPH, default 200)
scripts/check_fleet_robustness.sh    # 3x light sim + 3x kinematic fleet executor
scripts/check_map.sh [map.yaml]      # map coverage + occupied-cell IoU
python3 scripts/check_bag.py out/bags/<dir>              # bag < 300 MB with key topics
python3 scripts/check_media.py out/media/<dir> [--need-video]
```
Isaac Sim (GPU), single robot:
```bash
scripts/smoke_clock.sh               # /clock on domain 21 (~1 min)
scripts/check_scene.sh               # scene builds, boxes stay put (~30 s)
scripts/check_robot.sh               # drive 1 m, turn 90°, lift rises (~30 s)
scripts/check_cmd_vel.sh             # /cmd_vel drives the robot (~40 s)
scripts/check_odom.sh                # /odom, TF, /joint_states vs ground truth (~50 s)
scripts/check_scan.sh                # /scan vs 2D raycast within 5 cm (~50 s)
scripts/check_launch.sh              # run_sim.sh topics, teleop, clean shutdown (~1.5 min)
scripts/check_slam.sh                # slam_toolbox map grows while driving (~2 min)
scripts/map_warehouse.sh             # full mapping run, coverage + IoU (~3 min)
scripts/check_nav.sh [--slam]        # Nav2: 3 goals within 0.25 m (~2 min)
scripts/check_gripper.sh             # lift + attach/carry/place (~1.5 min)
scripts/check_move_box.sh [BOX:SHELF[:SLOT] ...]   # end-to-end MoveBox (~2-3 min)
scripts/check_dock.sh [--slot shelf_X:N ...] [--no-lidar]   # 5 docking trials (~3.5 min)
scripts/check_task_queue.sh          # queued goals with failures (~4 min)
scripts/check_media.sh               # camera capture -> PNG + mp4 (~1 min)
scripts/check_launch_all.sh [--slam]       # launch_all with bag + media (~3.5 min)
scripts/check_launch_all.sh --supervise    # stack stops when the sim ends (~1.5 min)
scripts/check_robustness.sh [N] [--slam]   # check_launch_all N times + VRAM/RAM peaks
```
Isaac Sim (GPU), fleet:
```bash
scripts/check_fleet_sim.sh           # 3 namespaced robots, VRAM < 7 GB (~1 min)
scripts/check_fleet_amcl.sh          # AMCL x3 within 0.2 m of ground truth (~1.5 min)
scripts/check_fleet_nav.sh           # 3 crossing goals at once (~2 min)
scripts/check_fleet_traffic.sh       # head-on swap + crossing, min sep >= 0.45 m (~2.5 min)
scripts/check_fleet_boxes.sh         # each robot carries a different box
scripts/check_fleet_isaac.sh         # 6 chained pick/drop tasks + metrics JSON (~8 min)
scripts/check_launch_fleet.sh        # launch_all --fleet --tasks --record --media (~14 min)
```
Sim checks also look for a `*_OK`/`SIM_READY` marker in their logs. Logs go to
`out/logs/` and maps to `out/maps/`.
</details>

### Troubleshooting

| Symptom | Fix |
|---|---|
| Nodes from other projects show up in `ros2 topic list` | open a new shell and `source ./env.sh` (domain 21, localhost only) |
| `pytest` not found | run it with the system `python3` in a shell without `env.sh` |
| Sim seems hung after a run / VRAM still in use | `pkill -f run_fleet_sim` (or `run_sim`), then check `nvidia-smi`; the scripts also stop the leftover `omni.telemetry.transmitter` and the ros2 daemon |
| Out of GPU memory | stay headless and keep the capture resolution at 480x270; close other GPU apps |
| Robots in Isaac stop moving together | check `settled` / `lock_waits` in `out/fleet_isaac_report.json` and the logs in `out/logs/` |
| Pick or drop fails at a shelf | the docking error was above the 0.10 m grip tolerance; the robot re-docks automatically, so check the log if it still fails |
| AMCL pose far off | the robot did not start at its `sim/fleet_layout.py` pose; restart, or run `scripts/check_fleet_amcl.sh` |
| No mp4 after `--media` | install `ffmpeg`; then run `scripts/make_video.sh out/media/<dir>` on the saved frames |
| `out/` grows large | delete old `out/bags/run_*` and `out/media/run_*` |
| Open-loop turns look short | expected: `/odom` is exact ground truth, so use `waypoint_driver.py` for repeatable routes |
