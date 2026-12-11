-- AutoDRIVE SIMULATOR ONLY: Cartographer MAPPING config. The real car keeps config/NUC2/slam/f110_2d.lua
-- until these changes are tested there (see state_estimation/docs/REAL_CAR_PLAN.md).
-- Selected by state_estimation_launch.xml (mapping) when sim:=true sim_type:=autodrive.
-- Scored with state_estimation/tools/map_building/map_error.py against the ground-truth map.
include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,
  map_frame = "map",
  tracking_frame = "base_link",
  published_frame = "odom",       -- was "base_link": map->base_link fought the adapter's odom->base_link
  odom_frame = "odom",
  provide_odom_frame = false,     -- the adapter owns odom->base_link
  use_odometry = true,
  use_nav_sat = false,
  num_laser_scans = 1,
  num_multi_echo_laser_scans = 0,
  num_subdivisions_per_laser_scan = 1,
  num_point_clouds = 0,
  lookup_transform_timeout_sec = 0.2,
  submap_publish_period_sec = 0.3,
  pose_publish_period_sec = 5e-3,
  trajectory_publish_period_sec = 30e-3,
  rangefinder_sampling_ratio = 1.,
  odometry_sampling_ratio = 1.,
  fixed_frame_pose_sampling_ratio = 1.,
  imu_sampling_ratio = 1.,
  publish_to_tf = true,
  use_landmarks = false,
  publish_tracked_pose = true,
  publish_frame_projected_to_2d = true,
  landmarks_sampling_ratio = 1.,
}

MAP_BUILDER.use_trajectory_builder_2d = true
MAP_BUILDER.use_trajectory_builder_3d = false
MAP_BUILDER.num_background_threads = 4
TRAJECTORY_BUILDER_2D.use_imu_data = false
TRAJECTORY_BUILDER_2D.max_range = 9.9     -- lidar range_max 10 m (was 6: threw away most long walls)
TRAJECTORY_BUILDER_2D.min_range = 0.05
-- larger submaps (was 100 in NUC2; tried 40..160): 140 gave the most even result over three runs
TRAJECTORY_BUILDER_2D.submaps.num_range_data = 140
POSE_GRAPH.optimize_every_n_nodes = 20
-- correlative search before the Ceres match: keeps local SLAM locked through the fast hairpins, where
-- the odometry prior is worst (adapter odometry: +2 % distance, -3 % yaw in turns vs ground truth)
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = true

-- scan-matcher prior weights: Cartographer defaults (were x0.5 rotation, x0.4 translation)
-- pose-graph odometry constraints on (were 0: nothing held a straight's length)
POSE_GRAPH.optimization_problem.odometry_rotation_weight = 1e5
POSE_GRAPH.optimization_problem.odometry_translation_weight = 1e5

-- Offline results on three 4-lap compete runs (ground-truth map as reference, map_error.py):
--   upstream map iros_2026_compete:  median 9.7 cm, p90 25.5, max 44, wall coverage 57 %, scale +2.6 %
--   NUC2 config, same runs:          max up to 169 cm (smeared double walls)
--   this config (race-format map):   median 2.7-4.4 cm, p90 5.5-8.6, max 12-19, coverage 99 %,
--                                    scale within 0.04 % on 2 runs, +0.8 % on 1 run (see map_building/README)

return options
