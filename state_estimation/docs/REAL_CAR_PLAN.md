# Plan: trying SynPF on the real car (NUC2)

Goal: find out whether SynPF localizes the real car at least as well as Cartographer, and adopt it only if
it does. Every step can be undone by launching with `loc_algorithm:=slam`, which leaves the car exactly as it
runs today.

The plan moves from no risk to full speed: **bag replay on a laptop → shadow mode on the car (Cartographer
still drives) → SynPF drives slowly → speed ramp and stress tests.** Each stage has pass criteria; don't move
on until they're met.

## 0. What is different on the real car (checked in the code)

| Item | Simulator (this branch) | Real car (NUC2) | Consequence |
|---|---|---|---|
| `odom→base_link` TF | AutoDRIVE adapter publishes it | **Nobody**: `vesc_to_odom` `publish_tf: false` (`NUC2/vesc.yaml`), EKF `publish_tf: false`, `static_map_to_odom` commented out in `f1tenth_stack/launch/bringup_launch.py` | SynPF publishes `map→odom`, so something must publish `odom→base_link` or `map→base_link` never exists and the watchdog keeps the car stopped |
| Cartographer output | `map→odom` (branch lua) | Upstream lua: `map→base_link` (`published_frame = "base_link"`) | The branch lua would break Cartographer on the car too: restore it |
| EKF (`state_estimation/config/ekf.yaml`) | velocity-only, 50 Hz, **IMU off** (sim time-stamp problem) | Upstream: odom yaw + vx, IMU yaw (relative) + yaw rate, 15 Hz | The IMU is fine on the real car: restore it |
| Wheel odometry | AutoDRIVE encoders | `vesc_to_odom`: motor ERPM (`speed_to_erpm_gain` 4614) + servo command, `wheelbase: .25` | Check the wheelbase against the real chassis; a wrong value scales the yaw rate |
| Lidar | 10 m, 40 Hz | Hokuyo UST-10LX: 270°, 1081 beams, 40 Hz, 10 m rated; `base_link→laser` x 0.27 m | `max_range: 10.0` fits; SynPF reads the laser offset from TF |
| Speed | tested at the team's 20% speed limit | up to 5–10 m/s | Untested territory: scan distortion, slip, filter lag |
| Resets | simulator teleports to checkpoints | none (unless someone carries the car) | The kidnap detector should almost never fire; it's a safety net |
| `/safety_stop` | SynPF publishes it while relocalizing (≤ 1 s); carstate publishes it when the pose is > 0.5 s old | same | In shadow mode SynPF's `/safety_stop` must be remapped, or it can stop a Cartographer run |

## 1. Software preparation (on the branch, before any car time)

**Status (2026-12-08): items 1–6 and 8 are done on the branch** (launch logic checked in all six
car/simulator/mode combinations; compete regression in the simulator: 3.8 / 12 / 177 cm median / p90 /
max, 0 collisions while racing). Shadow mode and bag replay are checked only at launch level (topics and
parameters), not yet run end to end. Item 7 has to happen on the NUC.

1. **Split simulator and real-car configs.**
   - `state_estimation/config/ekf.yaml` → restore upstream (IMU on). Move the simulator version to
     `ekf_autodrive.yaml` and have `ekf_launch.py` choose it when `sim:=true sim_type:=autodrive`.
   - `NUC2/slam/f110_2d_loc.lua` → restore upstream. Move the simulator version to
     `config/AUTODRIVE/slam/f110_2d_loc.lua` and point `slam_config_path` there in the simulator.
   - `synpf_params.yaml` → keep as the simulator file; add `synpf_params_car.yaml` with real-car values (step 6).
2. **TF ownership, only when SynPF runs on the car.** In `state_estimation_launch.xml`, when
   `loc_algorithm == synpf` and not in the simulator:
   - EKF `publish_tf: true` (EKF publishes `odom→base_link` from wheel odometry + IMU);
   - SynPF `odom_topic: /early_fusion/odom` (the same source as that TF: required, SynPF computes
     `map→odom` from the pose in this message).

   With `loc_algorithm:=slam` nothing changes: Cartographer keeps publishing `map→base_link` as today.
   (Alternative: `vesc_to_odom publish_tf: true` with `odom_topic: /odom`. Simpler, but no IMU in the yaw.)
3. **Shadow-mode launch argument** (`synpf_shadow:=true`): run SynPF next to Cartographer without touching the
   car. Remap SynPF's `/tf` → `/synpf/tf`, `/safety_stop` → `/synpf/safety_stop`, `/localization/*` →
   `/synpf/*`. It reads `/early_fusion/odom` as a topic, so it doesn't need an `odom→base_link` TF.
   Output to compare: `/pf/pose` vs Cartographer's pose.
4. **Comparison logger** (`tools/evaluation/loc_compare.py`, no ground truth): logs to CSV at 40 Hz the
   Cartographer pose (TF `map→base_link`), `/pf/pose`, `/localization/health`, SynPF status, speed, and CPU
   load. Prints the median and p90 of the position difference and heading difference, health, and
   relocalization count.
5. **Bag-replay launch** for the laptop (`synpf_replay_launch.xml`, `use_sim_time`, `ros2 bag play --clock
   --remap /tf:=/bag/tf`): SynPF + map server + raceline republisher against a recorded bag. SynPF reads the
   recorded `/early_fusion/odom`, so no EKF runs; the bag's `/tf` (Cartographer) is remapped and used as
   the reference by `loc_compare.py`.
6. **Real-car SynPF parameters** (`synpf_params_car.yaml`), first guess:

   | Param | Sim value | Car starting point | Why |
   |---|---|---|---|
   | `max_particles` | 2000 | 2000 (try 3000 if CPU allows) | NUC i5 has no simulator to share with |
   | `sigma_hit` | 0.15 | 0.10–0.15 | depends on the real map quality |
   | `alpha_1..4` | 0.5 / 0.015 / 0.3 / 0.1 | start from the sim values, then try SynPF's (alpha_3 1.0) | real tire slip at speed needs more spread |
   | `trans_noise_bias` | 0.0 | 0.0, try SynPF's 0.5 only if the pose lags at high speed | |
   | `max_range` | 10.0 | 10.0 | UST-10LX rating |
   | `odom_topic` | /odom | /early_fusion/odom | TF ownership |
   | `teleport_beam_fraction` | 0.25 | 0.35–0.4 | no teleports on the car: make false alarms rarer (people near the track change many beams) |
   | `race_direction_prior`, `start_window_m` | on, 6 m | on, 6 m | car starts on the start line; otherwise use RViz "2D Pose Estimate" (`/initialpose`) |
   | `odom_scale_online` | off | off | known 1% bias |

7. **Build on the NUC.** Check the NUC's ROS 2 / Python version first (`build_range_libc.sh` patches range_libc
   for Python 3.12 / Jazzy). Run `build_range_libc.sh` on the NUC itself, clean-build `state_estimation` and
   `synpf`.
8. **Check in the simulator that nothing regressed** after the config split (`race.sh --compete`: still 0
   collisions, ~4 cm median).

## 2. Data collection and offline replay (car only drives as it does today)

1. **Map** (if no good map exists for the test track): drive slowly with
   `ros2 launch stack_master mapping_launch.xml map_name:=<track> racecar_version:=NUC2`, save the map
   (PNG + YAML + `.pbstream`), run the global planner for the raceline, sectors and speed scaling. Mapping uses
   `f110_2d.lua`, which this branch did not change. Close the loop carefully: SynPF accuracy on the simulator
   came mostly from an accurate map.
2. **Record bags** with the normal Cartographer stack at 3 speeds (slow, medium, race pace), 5+ laps each:
   `/scan /odom /sensors/imu/raw /early_fusion/odom /tf /tf_static /drive /vesc/*`. Include one bag with the
   car parked for 60 s and one where the car is carried and set down elsewhere (kidnap).
3. **Replay on a laptop** with SynPF (step 1.5) and compare against Cartographer's pose from the same bag.

**Pass criteria (offline):** median SynPF–Cartographer difference < 10 cm and < 3° at slow and medium speed;
health median > 0.8; 0 relocalizations except in the kidnap bag, where it recovers within 2 s; parked drift
< 3 cm. If it fails: tune `sigma_hit`, `alpha_*`, particle count, or rebuild the map, and replay again: no car
time needed.

## 3. Shadow mode on the car (Cartographer drives, SynPF only watches)

Launch: `base_system_launch.xml racecar_version:=NUC2 map_name:=<track> loc_algorithm:=slam synpf_shadow:=true`
plus the comparison logger.

1. Parked, then pushed by hand around the track, then slow and medium autonomous laps with Cartographer.
2. Watch CPU on the NUC (`top`): Cartographer + SynPF together must leave headroom for the planner and
   controller.

**Pass criteria:** same as offline, live; SynPF update time < 10 ms; CPU total < 80%.

## 4. SynPF drives, slowly

Safety setup for every session: wheels-off-the-ground check first, joystick deadman held, a spotter, the team
speed limit via speed scaling, clear area.

1. **Wheels off the ground** (car on a stand): launch with `loc_algorithm:=synpf`, check the TF tree
   (`map→odom→base_link→laser`, no second parent), `/localization/status` = tracking, health > 0.8.
   **Watchdog test:** kill `synpf_node` → `/safety_stop` within 1 s, motor stops; respawn → driving resumes.
2. **Manual driving** (joystick) around the track at walking pace: pose follows in RViz, health stays high.
3. **Autonomous at 20–30% speed**, 5+ laps: lap time, lateral error to the raceline (`/car_state/frenet/odom`
   `d`), health, relocalizations.
4. **Repeatability check without ground truth:** tape 3–4 marks on the floor (one on the main straight, one
   after the sharpest corner). Each lap, note the pose when the car passes a mark (or park on it): spread of the
   SynPF pose at each mark = real repeatability. Do the same with Cartographer for the A/B.

**Pass criteria:** no collisions, lateral error and lap time within 10% of Cartographer at the same speed,
mark spread < 10 cm.

## 5. Speed ramp and stress tests

1. Raise the speed limit in steps of 10% (5 laps each), comparing with Cartographer at the same step. Stop at
   the first sign of trouble (health dips in corners, pose lagging at the exit, larger lateral error).
2. **Stress tests:**
   - **Slip:** slippery floor or taped tires (the case the SynPF paper says Cartographer handles worse).
   - **Long straight / corridor:** check the along-track error at the marks on the straight (the known weak
     spot: up to ±0.28 m in the simulator).
   - **Kidnap:** stop, lift the car, set it down elsewhere on the track: expect relocalization within ~2 s.
   - **Start off the line:** start elsewhere and set the pose with RViz "2D Pose Estimate".
   - **People and objects near the track:** no false kidnap detections.
3. **At high speed** (> 5 m/s), likely work items if accuracy drops: correct each scan for the car's motion
   during the 25 ms sweep (deskew), compensate for filter latency, re-tune `alpha_*` for slip, more particles.

## 6. Decision

| Result | Decision |
|---|---|
| SynPF ≥ Cartographer at all speeds | make SynPF the car default (`loc_algorithm` default on NUC2) |
| Better on slip / after kidnaps, worse in nominal grip | keep both; pick per track and grip before each race (what the ForzaETH paper recommends) |
| Worse everywhere | stay on Cartographer; keep the TF and config split, it costs nothing |

Rollback at any point: `loc_algorithm:=slam`.

## 7. Building the map on the car (Cartographer)
SynPF needs a map, and on the car it can only come from SLAM. The simulator work (tools/README.md,
"Cartographer mapping") found the NUC2 mapping config `config/NUC2/slam/f110_2d.lua` loses most of the
accuracy. Car-relevant changes to try, one at a time, each checked offline on a recorded bag:
1. `max_range 6.0` -> lidar range minus a little (UST-10LX: 10 m -> 9.9); `min_range 0.15` can stay.
2. `POSE_GRAPH.optimization_problem.odometry_{translation,rotation}_weight` 0 -> 1e5 (Cartographer default).
3. Remove the x0.5 / x0.4 scan-matcher weight scaling.
4. `use_online_correlative_scan_matching = true`, `submaps.num_range_data` 100 -> 140.
5. `published_frame`: the sim needed `"odom"` because the adapter publishes odom->base_link. On the car,
   first check who publishes odom->base_link while mapping (`ros2 run tf2_tools view_frames`, car parked).
   If anything does, use `"odom"` there too; `"base_link"` is only right when nothing else publishes it.
6. Odometry: the car feeds `early_fusion/odom` (EKF with IMU). Check its distance against a measured
   straight before mapping; the sim EKF (no IMU) was 13 % long and wrecked the map.
7. Save with `save_carto_map.sh NAME` (runs `/finish_trajectory` first), not only the global_planner button.
8. Map twice; `map_error.py run1.yaml run2.yaml` must agree within 0.3 % scale and a few cm median,
   otherwise map a third time and keep the two that agree.
Record every mapping run with `record_mapping_bag.sh car SECONDS` so configs can be compared offline
with `carto_offline.sh` (score run against run).

## Checklist to bring to the track

- [ ] Branch built on the NUC, `range_libc` built there
- [ ] Map + raceline of the test track, bags of today's Cartographer runs
- [ ] Laptop with the replay setup and the comparison logger
- [ ] Joystick charged, deadman tested, car stand, tape for floor marks, tape measure
- [ ] Spare battery; spotter
- [ ] Rollback command written down: `loc_algorithm:=slam`

## Estimated effort

| Stage | Effort |
|---|---|
| 1. Software preparation | 1–2 days (no car) |
| 2. Map, bags, replay and tuning | 1 car session + 1–2 days laptop |
| 3. Shadow mode | 1 session |
| 4. SynPF driving slowly | 1 session |
| 5. Speed ramp and stress tests | 2–3 sessions |
