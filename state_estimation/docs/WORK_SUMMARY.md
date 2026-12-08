# State estimation work: compact summary (AutoDRIVE, IROS 2026)

Short version of the full working notes. All numbers are against simulator ground truth, at the team's 20%
speed limit.

## Where we started
- **Practice:** about 0.7 collisions per second, lap 218 s.
- **Compete:** about 1 collision per second; localization effectively lost (mean error 4.2 m, the estimate
  barely moved).
- **Localizer:** Cartographer, with maps 10–11 cm off on average and up to 71 cm off on compete.

## Where we are
- **Both tracks:** 0 collisions (practice 180 s, compete 300 s).
- **Compete:** error 4.2 cm median / 9.5 cm p90 / 40 cm max.
- **Practice:** 3.2 cm median / 7.2 cm p90.
- **Pose jitter:** 3–5 cm p99.
- **Resets:** every checkpoint reset relocalized correctly.

## Problems → fixes → gains

| # | Problem | Cause | Fix | Gain |
|---|---|---|---|---|
| 1 | Pose jumped, TF tree broke | `base_link` had two parents: Cartographer published `map→base_link` while the adapter published `odom→base_link` | Cartographer publishes `map→odom` (`f110_2d_loc.lua`) | Practice lap 218 s → 82 s |
| 2 | Wobbly heading | EKF fused absolute yaw from both odometry and IMU, and was worse than its own input | EKF fuses velocities only, at 50 Hz (was 15) | Heading error per segment 4.8° → 3.8° |
| 3 | IMU heading wrong (0.9–1.8× truth) | Gyro is per simulated second, but stamps are wall time, and real-time factor is 0.5–1.0 | IMU disabled in the EKF | Removed a varying heading bias |
| 4 | Cartographer corrections jumped up to 1 m, drifted while parked | `max_range` 25 m on a 10 m lidar; scan-matcher weights halved; odometry weights 0 | `max_range` 9.9, default matcher weights, odometry weights 1e5 | Jumps over 1 m: 52 → 0 per minute; parked drift 18 → 7 cm |
| 5 | Car drove blind after a localizer crash | No watchdog | Cartographer and SynPF respawn; `carstate_node` stops the car via `/safety_stop` if the pose is more than 0.5 s old | Stops within 1 s, resumes after respawn |
| 6 | Cartographer could not recover from checkpoint resets (46–94 resets per 90 s) | Pose-graph SLAM has no global relocalization | **New SynPF package** (ForzaETH port) with whole-track relocalization, reset detection without ground truth, and race-direction and raceline-window priors | Practice: 46 → 0 resets per 90 s; error 0.45 → 0.19 m |
| 7 | Look-alike poses won after resets; compete raceline touched a wall | Maps warped (up to 71 cm); old compete raceline had 0.00 m clearance to the true walls | **Rebuilt both maps offline from scans plus ground-truth poses** (`_gt` maps), regenerated racelines with a 0.7 m safety width | Wall error 10–11 → 2.6–2.8 cm; compete error ~0.5 m → 5 cm |
| 8 | Pose ran 3 m ahead on the compete straight | SynPF's forward-biased translation noise (cloud traveled 1.5× odometry) | `trans_noise_bias` 0, `alpha_3` 0.3 | Bias removed |
| 9 | Estimate froze below 0.6 m/s | Odometry steps under 1 cm were discarded | Small steps accumulate | Tracks at any speed |
| 10 | One wrong fix sent every later reset to the wrong place | Raceline window anchored on the wrong pose; learned checkpoints learned wrong poses | Global override when a pose fits clearly better (`reloc_global_margin`); learned checkpoints off | All resets correct |
| 11 | Wheel odometry read 7.3% long; pose 0.4–0.66 m ahead on the straight | Adapter mixed one wheel's lagged speed with the other's time step (+3.8%); wheel radius 0.0606 too large (+3.1%) | Integrate raw encoder travel; radius 0.0588 | Odometry 1.073 → 1.002–1.006 × truth |
| 12 | Estimate lost up to 1 m after short stalls | Encoder deltas wrapped to ±π (only 0.18 m) and gaps over 0.5 s dropped | Use raw cumulative encoder angle | Samples more than 25 cm off: 12.6% → 1.5% |
| 13 | False "checkpoint reset" during stalls (pose jumped 4.7 m) | Kidnap check used stale odometry | Skip the check when odometry is stale or scans gapped | No false jumps from stalls |
| 14 | 0.3–0.7 s stalls every 20–40 s | Launcher status loop started 4 `ros2 topic echo` processes every 2 s; DDS discovery blocked the bridge (lockstep with the simulator) | One persistent status node (in `race.sh`, outside the repo) | Stalls 8 → 0 per 3 min; car covered 184 m instead of 108 m in 3 min (the simulator had been waiting on the bridge); p90 error 11 → 9.5 cm |

## Final stack
`AutoDRIVE → bridge → f110_autodrive adapter (scan + encoder kinematic odometry, R 0.0588, L 0.339) → EKF
(vx + yaw rate, 50 Hz, IMU off) → SynPF on the _gt map (map→odom, health, relocalization) → carstate_node
(+ watchdog) → Pure Pursuit → ackermann_mux (safety_stop priority 200) → bridge`

Launch: `base_system_launch.xml ... map_name:=iros_2026_compete_gt loc_algorithm:=synpf`. Run
`synpf/scripts/build_range_libc.sh` once per machine first.

## Changes outside state estimation (roll back separately if needed)
| Change | File(s) | Why |
|---|---|---|
| Steering scale `max_steer_rad` 0.5236 (was 0.4189) | `f110_autodrive/launch/autodrive_launch.xml` | Simulator steering was 1.25× too strong |
| Simulator-only Pure Pursuit lookahead `t_clip_min` 0.8 m, plus loading of `config/AUTODRIVE/` in the simulator | `stack_master/config/AUTODRIVE/l1_params.yaml`, `controller_manager.py`, `stack_master/setup.py` | Compete hairpin collision once per lap (lookahead 1.5 m was longer than the 1.1 m hairpin radius). Real car's NUC2 file unchanged. |
| Ignore laps shorter than 5 s | `lap_analyser.py` | Localization jumps were counted as laps |
| Regenerated racelines | `maps/*_gt/global_waypoints.json` (+ sector files) | Old compete raceline had no wall clearance |

**Real car:** the simulator configs are now separate (`ekf_autodrive.yaml`, `config/AUTODRIVE/f110_2d_loc.lua`,
`synpf_params.yaml`). The real car uses the upstream EKF and Cartographer files, plus `synpf_params_car.yaml`
and EKF-published `odom→base_link` when SynPF runs. Untested on hardware: see `REAL_CAR_PLAN.md`.

## Still open
- **Sim time:** the bridge stamps wall time. Fixing it would let the IMU back in.
- **Along-track offset:** up to ±0.28 m on the long compete straight.
- **Kidnap detector:** fires occasionally without a reset (brief stop, correct relocalization).
- **Map rules:** confirm with the IROS rules that maps built from ground truth are allowed.
- **Online odometry scale:** reads about 1% high, so it is left off.
