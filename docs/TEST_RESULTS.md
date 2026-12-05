# Test results

**Date:** 2026-12-05

## Environment

| Item | Value |
|---|---|
| OS | Ubuntu 24.04.5 LTS, kernel 7.0.0-42-generic |
| CPU | 13th Gen Intel Core i5-13450HX |
| RAM | 16 GB |
| GPU | NVIDIA GeForce RTX 5050 Laptop GPU, 8 GB VRAM, driver 595.99.02 |
| Python | 3.12.3 (system and Isaac Sim venv) |
| pytest / flake8 | 7.4.4 / 7.0.0 |
| Isaac Sim | 6.2.0.0 |
| ROS 2 | Jazzy (nav2-bringup 1.3.13, slam_toolbox 2.8.5), colcon-core 0.21.3 |
| ffmpeg | 6.1.1 |

## Summary

All non-GPU suites and checks pass. **All Isaac Sim (GPU) checks were skipped**: another
process (a model training job unrelated to this project) held 4.8 GB of the 8 GB VRAM
for the whole run, leaving 2.9 GB free; the wait for ≥ 6 GB free ran 15 minutes and timed out.

| Suite / check | Command | Passed | Failed | Skipped | Duration | Status |
|---|---|---|---|---|---|---|
| Unit tests | `timeout 300 python3 -m pytest -v tests/` | 172 | 0 | 0 | 2.5 s | ✅ |
| Lint | `timeout 120 scripts/lint.sh` | flake8 + bash -n | 0 | 0 | 0.5 s | ✅ |
| Light sim scenario | `timeout 120 python3 scripts/run_lightsim.py -v` | 9/9 tasks | 0 | 0 | 0.05 s | ✅ |
| Environment | `timeout 60 scripts/check_env.sh` | 1 | 0 | 0 | 1 s | ✅ |
| URDF / description | `timeout 300 scripts/check_description.sh` | 1 | 0 | 0 | 15 s | ✅ |
| Interfaces build | `timeout 300 scripts/check_interfaces.sh` | 1 | 0 | 0 | 2 s | ✅ |
| Task manager (mock) | `timeout 300 scripts/check_task_manager.sh` | 1 | 0 | 0 | 35 s | ✅ |
| Fleet manager node | `timeout 300 scripts/check_fleet_manager.sh` | 6/6 tasks | 0 | 0 | 11 s | ✅ |
| Fleet scenario | `timeout 300 scripts/check_fleet_scenario.sh` | 1 | 0 | 0 | < 1 s | ✅ |
| Fleet robustness | `timeout 300 scripts/check_fleet_robustness.sh` | 3/3 runs | 0 | 0 | < 1 s | ✅ |
| Saved map | `timeout 120 scripts/check_map.sh` | 1 | 0 | 0 | < 1 s | ✅ |
| Recorded fleet bag | `timeout 120 python3 scripts/check_bag.py out/bags/check_launch_fleet --max-mb 300 --need <fleet topics>` | 1 | 0 | 0 | < 1 s | ✅ |
| Recorded fleet media | `timeout 120 python3 scripts/check_media.py out/media/check_launch_fleet --need-video` | 1 | 0 | 0 | 2 s | ✅ |
| Isaac Sim, single robot (17 checks: `smoke_clock`, `check_scene`, `check_robot`, `check_cmd_vel`, `check_odom`, `check_scan`, `check_launch`, `check_slam`, `map_warehouse`, `check_nav`, `check_gripper`, `check_move_box`, `check_dock`, `check_task_queue`, `check_media`, `check_launch_all`, `check_robustness`) | `scripts/<name>.sh` | – | – | 17 | – | ⏭ |
| Isaac Sim, fleet (7 checks: `check_fleet_sim`, `check_fleet_amcl`, `check_fleet_nav`, `check_fleet_traffic`, `check_fleet_boxes`, `check_fleet_isaac`, `check_launch_fleet`) | `scripts/<name>.sh` | – | – | 7 | – | ⏭ |

The bag and media checks ran against the recordings already in `out/` from an earlier
`check_launch_fleet.sh` run, not a new recording. `--need` is the fleet topic list from
`scripts/check_launch_fleet.sh` (`/clock,/tf,/map,/boxes,/fleet/status` plus `odom`,
`scan`, `cmd_vel` and `amcl_pose` for `robot1`–`robot3`).

## Key metrics

Light 2D simulator, 3 robots, 9 tasks (`run_lightsim.py` / `check_fleet_scenario.sh`):

| Metric | Value |
|---|---|
| Tasks done | 9/9 (3 per robot), 0 failed |
| Throughput | 337.5 tasks/h (sim time; floor 200) |
| Mean / max task time | 26.11 s / 43.0 s |
| Mean queue wait | 13.56 s |
| Mean idle | 18.4 % (robot1 31.2 %, robot2 24.0 %, robot3 0.0 %) |
| Total traffic wait | 18.0 s |
| Collisions / min separation | 0 / 0.50 m |
| Deadlocks resolved | 2 |

Fleet manager node (light backend): 6/6 tasks, 0 collisions, min sep 0.50 m, 385.7 tasks/h (sim time).
Fleet robustness (kinematic executor, 3 robot orderings): 6/6 tasks each, min sep 0.465 m, 2 lock waits, 368.4 s sim time.
Saved map: coverage 1.000 of 27 860 free cells (need ≥ 0.8), occupied-cell IoU 0.915 (need ≥ 0.7).
Recorded fleet bag: 54.9 MB, 585 s, 414 143 messages, 28 topics (limit 300 MB).
Recorded media: `overview.mp4`, `chase.mp4` (480x270), `demo.mp4` (960x270), 114.7 s each.

Charts: ![fleet utilisation](media/fleet_utilisation.png)
![Isaac task timeline](media/isaac_task_timeline.png) ![SLAM maps](media/slam_maps.png)

No new Isaac Sim numbers were produced in this run (see Skipped).

## Fixed

Nothing needed fixing: every check that ran passed on the first try.

Note: README step 5 still says `170 passed, 1 skipped` for pytest; the actual result now
is `172 passed, 0 skipped`.

## Skipped

- ⏭ **All 24 Isaac Sim checks**: only 2.9 GB of VRAM was free (another process used
  4.8 GB) for the whole 15-minute wait, and the fleet scene needs about 5–7 GB.
  **To run them:** stop other GPU jobs until `nvidia-smi --query-gpu=memory.free --format=csv`
  shows ≥ 6 GB, then run each `scripts/check_*.sh` from the README "All checks" list
  (for example `timeout 1000 scripts/check_fleet_isaac.sh`).

## Raw output

`docs/test-results/`: `pytest.txt`, `lint.txt`, `lightsim.txt`, `check_env.txt`,
`check_description.txt`, `check_interfaces.txt`, `check_task_manager.txt`,
`check_fleet_manager.txt`, `check_fleet_scenario.txt`, `check_fleet_robustness.txt`,
`check_map.txt`, `check_bag.txt`, `check_media_py.txt`.
