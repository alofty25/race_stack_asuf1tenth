-- AutoDRIVE SIMULATOR ONLY: Cartographer localization config tuned for the simulator (published_frame "odom",
-- max_range 9.9, default matcher weights, odometry weights 1e5). The real car uses config/NUC2/slam/f110_2d_loc.lua.
-- Selected by state_estimation_launch.xml when sim:=true sim_type:=autodrive.
include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,
  map_frame = "map",
  tracking_frame = "base_link",
  published_frame = "odom",  -- was "base_link": that made Cartographer publish map->base_link
    -- directly while autodrive_adapter's kinematic odom ALSO independently publishes
    -- odom->base_link, giving base_link two competing parents at once. TF requires a
    -- single parent per frame; any momentary Cartographer publish lag under that setup
    -- broke the whole map->base_link chain outright ("two or more unconnected trees").
    -- With provide_odom_frame=false (below), Cartographer publishes exactly one edge,
    -- map->published_frame, i.e. map->odom here — leaving odom->base_link solely owned
    -- by autodrive_adapter's kinematic odom, no dual-parent conflict, standard REP105
    -- map->odom->base_link chain, graceful degradation (stale map->odom offset instead
    -- of a hard TF break) if Cartographer lags briefly.
  odom_frame = "odom",  -- unused when provide_odom_frame=false; kept for clarity/parity
  provide_odom_frame = false,  -- MUST stay false: true would make Cartographer ALSO
    -- publish odom_frame->published_frame, which is a self-transform ("odom"->"odom")
    -- since both are set to "odom" above — invalid, gets silently dropped, breaks
    -- localization entirely (confirmed live: car wouldn't move at all with true here).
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
  odometry_sampling_ratio = 0.5,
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
MAP_BUILDER.num_background_threads = 4.0
TRAJECTORY_BUILDER_2D.use_imu_data = false
TRAJECTORY_BUILDER_2D.max_range = 9.9  -- lidar range_max is 10 m; max-range returns are "no hit", not walls (was 25)
TRAJECTORY_BUILDER_2D.min_range = 0.05
TRAJECTORY_BUILDER.pure_localization_trimmer = {
    max_submaps_to_keep = 5,
}

-- might be able to optimize these parameters
-- see: http://google-cartographer-ros.readthedocs.io/en/latest/tuning.html
TRAJECTORY_BUILDER_2D.submaps.num_range_data = 80
POSE_GRAPH.optimize_every_n_nodes = 5
POSE_GRAPH.global_sampling_ratio = 0.05
POSE_GRAPH.constraint_builder.sampling_ratio = 0.05

-- Phase 1: scan-matcher prior weights back to Cartographer defaults (were x0.5 rotation, x0.4 translation),
-- so the matcher stops wandering away from the odometry prediction (map->odom jumps, parked drift).
-- TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight = 0.5 * TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight

-- TRAJECTORY_BUILDER_2D.ceres_scan_matcher.translation_weight = 0.4 * TRAJECTORY_BUILDER_2D.ceres_scan_matcher.translation_weight

-- Phase 1: odometry constraints back on (were 0, so nothing tied consecutive poses to odometry)
POSE_GRAPH.optimization_problem.odometry_rotation_weight = 1e5
POSE_GRAPH.optimization_problem.odometry_translation_weight = 1e5
--POSE_GRAPH.optimization_problem.local_slam_pose_rotation_weight = 1.25 * POSE_GRAPH.optimization_problem.local_slam_pose_rotation_weight


return options

