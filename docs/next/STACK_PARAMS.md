# UNICORN racing stack: parameter census (baseline)

Root: `/home/js/unicorn_rust_project/unicorn-racing-stack` (abbreviated `$S`). Read only.
Pipeline = `stack_master/launch/race.launch.xml` + `base_system.launch.xml`, sim, `ot_planner:=lane_change` (default).
Counted: parameters that are **declared and read** by a node in that pipeline (yaml, launch `<param>`, or `declare_parameter` default in code).
Not counted: hard-coded constants that are not ROS parameters (listed at the end), and parameters that are declared but never read.

The Rust port reads the same files (`unicorn-rs/crates/unicorn-zoo-stack/src/config.rs`): `speed_scaling.yaml`, `ot_sectors.yaml`, `state_machine_params.yaml`, `state_machine/config/planners/*.yaml`, `config/SIM/racecar_f110.ini` (the state machine reads only `length`; the vel adapter reads `veh_dyn_info/*` plus `mass`, `dragcoeff`, `v_max`), and `controller.yaml`. The planner, perception and prediction param structs in `crates/unicorn-stack/src/race.rs` use the Python node defaults. The port also adds its own `UnicornParams` (stack_root, fixes_spec, ot_planner, ot_sectors, sector_scaling). These are experiment knobs (INFRA) and are not counted below.

## Per-module counts

| # | Module | PHYSICAL | TUNING | INFRA | declared but unused |
|---|---|---:|---:|---:|---:|
| 1 | State machine (`state_machine_params.yaml` + launch) | 1 | 17 | 10 | 1 |
| 2 | SM per-planner gating (`state_machine/config/planners/*.yaml`, 5 files × 10) | 0 | 45 | 5 | 0 |
| 3 | Static avoidance (`static_avoidance_node.py`) | 0 | 10 | 3 | 6 |
| 4 | Start planner (`start_spline_node_v2.py`) | 0 | 1 | 2 | 0 |
| 5 | Recovery (`recovery_spliner_node.py`) | 0 | 7 | 4 | 0 |
| 6 | Lane change (`change_avoidance_node.py` + `update_waypoints.py`) | 0 | 11 | 2 | 0 |
| 7 | SQP (alternative to 6, `sqp_avoidance_node.py`) | 0 | 8 | 1 | 0 |
| 8 | Controller L1 + FTG (`controller.yaml`, `controller_manager.py`) | 1 | 40 | 8 | 0 |
| 9 | Perception: detect (`opponent_tracker_params.yaml` detect:) | 0 | 10 | 6 | 0 |
| 10 | Perception: tracking (`opponent_tracker_params.yaml` tracking:) | 0 | 23 | 6 | 0 |
| 11 | Opponent prediction / GP (`gp_traj_predictor/src/*`) | 0 | 6 | 1 | 0 |
| 12 | Sector tuners, global keys (`speed_scaling.yaml`, `ot_sectors.yaml`) | 0 | 4 | 4 | 0 |
| 13 | Global planner node (`global_planner_params.yaml` + `raceline_generator.launch.xml`) | 0 | 3 | 11 | 0 |
| 14 | Raceline optimizer (`config/{SIM,CAR}/racecar_f110.ini`, mincurv_iqp path + `veh_dyn_info/*.csv`) | 10 | 10 | 3 | 99 (mintime-only) |
| 15 | Map yaml (`maps/f/f.yaml`) | 2 | 0 | 5 | 0 |
| 16 | HW drivers (`config/{CAR,SIM}/vehicle_config.yaml`: wheelbase, urg_node, vesc) | 22 | 0 | 15 | 0 |
| 17 | Sim plant (`config/{CAR,SIM}/dynamics.yaml`, single-track model) | 18 | 0 | 0 | 0 |
| | **Sum (1-17, SQP included)** | **54** | **195** | **86** | |

Per-sector entries (not in the table):

| Map | speed_scaling.yaml | ot_sectors.yaml | entries | + n_sectors keys | total |
|---|---|---|---:|---:|---:|
| f | 2 sectors × 5 (start, end, scaling, only_FTG, no_FTG) = 10 | 2 sectors × 3 (start, end, ot_flag) = 6 | 16 | 2 | **18** |
| map_test | 2 × 5 = 10 | 2 × 3 = 6 | 16 | 2 | **18** |

Independent degrees of freedom are fewer, because `start_0 = 0`, `start_{i+1} = end_i + 1` and `end_last` is the track end. That leaves 1 boundary + 2×3 flags/scalings = 7 (speed) and 1 + 2 = 3 (ot), so 10 per map.

## Totals (TUNING)

- **Excluding per-sector entries: 195** (SQP included). With only the default lane_change path (drop SQP's 8): **187**.
- **Including map f per-sector entries: 195 + 18 = 213** (211 if the two `n_sectors` keys are left out; 205 without SQP).
- Strict lower bound: 195 - 21 borderline items (marked `?` below) = **174**. With map f per-sector: 192.

## TUNING names per module

1. State machine: `$S/stack_master/config/state_machine_params.yaml`
   n_loc_wpnts?, gb_ego_width_m, gb_horizon_m, interest_horizon_m, overtaking_horizon_m, emergency_break_horizon, lateral_width_gb_m, lateral_width_ot_m, splini_hyst_timer_sec, pred_splini_ttl, overtaking_ttl_sec, overtake_min_closing_mps, ftg_speed_mps, ftg_timer_sec, ftg_active?, force_GBTRACK?, use_force_trailing? (17)
   PHYSICAL: volt_threshold. INFRA: rate, timetrials_only, sim, measure, racecar_version, ot_planner, track_length (overwritten from waypoints), map, save_params, save_start_traj. Unused: splini_ttl (read only when ot_planner == spliner).
2. Planner gating: `$S/state_machine/config/planners/{global_tracking,recovery_planner,dynamic_avoidance_planner,static_avoidance_planner,start_planner}.yaml`
   Per file: min_horizon, max_horizon, lateral_width_m, free_scaling_reference_distance_m, latest_threshold, on_spline_front_horizon_thres_m, on_spline_min_dist_thres_m, hyst_timer_sec, killing_timer_sec (9 × 5 = 45). INFRA: is_closed (×5, structural).
3. Static avoidance: `$S/planner/spliner/spliner/static_avoidance_node.py`
   kernel_size, post_sampling_dist, post_min_dist, post_max_dist, spline_scale, evasion_dist, obs_traj_tresh, spline_bound_mindist, kd_obs_pred, fixed_pred_time (10). INFRA: from_bag, measure, save_params. Unused: pre_apex_dist0-2, post_apex_dist0-2 (declared, never read).
4. Start planner: `$S/planner/spliner/spliner/start_spline_node_v2.py`
   start_target_m (1). INFRA: from_bag, measure.
5. Recovery: `$S/planner/recovery_spliner/recovery_spliner/recovery_spliner_node.py`
   blend_start_dist_m, blend_hold_max_sec, min_candidates_lookahead_n, num_kappas, spline_scale, kernel_size, smooth_len (7). INFRA: from_bag, measure, save_params, n_loc_wpnts (it mirrors the SM value, which is already counted).
6. Lane change: `$S/planner/lane_change_planner/lane_change_planner/change_avoidance_node.py`, `.../update_waypoints.py`
   evasion_dist, safety_margin, back_to_raceline_before, back_to_raceline_after, obs_traj_tresh, spline_bound_mindist, lane_offset, pred_timeout, max_evasion_start_offset; update_waypoints?, speed_offset (11). INFRA: measure, vis.
7. SQP: `$S/planner/sqp_planner/sqp_planner/sqp_avoidance_node.py`
   evasion_dist, obs_traj_tresh, spline_bound_mindist, lookahead_dist, avoidance_resolution, back_to_raceline_before, back_to_raceline_after, avoid_static_obs? (8). INFRA: measure. (Its own update_waypoints node duplicates 6 and is not counted again.)
8. Controller: `$S/stack_master/config/controller.yaml`, `$S/controller/controller/controller_manager.py`
   L1 (31): t_clip_min, t_clip_max, m_l1, q_l1, speed_lookahead, lat_err_coeff, acc_scaler_for_steer, dec_scaler_for_steer, start_scale_speed, end_scale_speed, downscale_factor, speed_lookahead_for_steer, trailing_gap, trailing_vel_gain, trailing_p_gain, trailing_i_gain, trailing_d_gain, blind_trailing_speed, curvature_factor, speed_factor_for_lat_err, speed_factor_for_curvature, KP, KI, KD, heading_error_thres, steer_gain_for_speed, future_constant, AEB_thres, speed_diff_thres, start_speed, start_curvature_factor.
   FTG (9): ftg_max_lidar_dist, ftg_max_speed, ftg_track_width?, ftg_front_fov_deg, ftg_smooth_deg, ftg_disp_thresh, ftg_bubble_m, ftg_steer_ema, ftg_max_steer?.
   PHYSICAL: wheelbase (not passed to this node in race.launch, so it uses the code default of 0.321, while vehicle_config.yaml says 0.33). INFRA: save_params, save_yaml_path, sim, mapping, measure, drive_topic, state_machine_rate, ftg_debug. The MAP steering-lookup branch was removed in this ROS2 port, so there is no LUT.
9. Detect: `$S/stack_master/config/opponent_tracker_params.yaml` (detect:), `$S/perception/src/detect.cpp`
   min_size_n, min_size_m?, max_size_m?, lambda_deg, sigma?, min_2_points_dist, new_cluster_threshold_m, max_viewing_distance, boundaries_inflation, filter_kernel_size (10). INFRA: rate_detect, measure, from_bag, save_params, map, save_yaml_path.
10. Tracking: same yaml (tracking:), `$S/perception/scripts/multi_tracking.py`
   P_vs, P_d, P_vd, measurment_var_s?, measurment_var_d?, measurment_var_vs?, measurment_var_vd?, process_var_vs, process_var_vd, max_dist, var_pub, aggro_multi, dist_deletion, dist_infront, max_std, min_std, min_nb_meas, noMemoryMode?, publish_static?, ratio_to_glob_path, ttl_dynamic, ttl_static, vs_reset (23). INFRA: save_params, rate_tracking, debug_mode, measure, from_bag, save_yaml_path.
11. Prediction: `$S/prediction/gp_traj_predictor/src/opponent_trajectory.py`, `opp_prediction.py`
   max_opponent_distance; n_time_steps, dt?, save_distance_front, max_expire_counter, speed_offset (6). INFRA: loop_rate. `gaussian_process_opp_traj.py` declares no parameters; its kernel hyperparameters are initial values that the fit re-optimizes.
12. Sector tuners: `$S/stack_master/maps/<map>/speed_scaling.yaml`, `ot_sectors.yaml`
   global_limit; yeet_factor, spline_len, ot_sector_begin (4). INFRA: save_params ×2, save_yaml_path ×2. Per-sector entries are in the table above.
13. Global planner node: `$S/stack_master/config/global_planner_params.yaml`
   safety_width, safety_width_sp, occupancy_grid_threshold? (3). INFRA: rate, test_on_car, required_laps, racecar_version, create_map, create_global_path, map, map_dir, reverse_mapping, show_plots, enable_mintime.
14. Raceline ini: `$S/stack_master/config/SIM/racecar_f110.ini` (identical to the CAR copy)
   stepsize_prep, stepsize_reg, stepsize_interp_after_opt, k_reg?, s_reg, dyn_model_exp, vel_profile_conv_filt_window, iqp_iters_min, iqp_curverror_allowed, v_max? (10).
   PHYSICAL: length, width, mass, dragcoeff, curvlim, g, plus the ggv/ax tables (ggv ax=5.0, ggv ay=4.5, ax_max_machines=5.0, b_ax_max_machines=5.0, all flat across speed: 4 values). INFRA: the 3 csv file names.
   Unused, because mintime is off and the node overrides width_opt with safety_width: curv_calc_opts (4), width_opt ×2, optim_opts_mintime (17), vehicle_params_mintime (18), tire_params_mintime (10), pwr_params_mintime (48).

## Unsure (short)

- Borderline items marked `?` (21): the TUNING count may be inflated by these. They are behaviour toggles (ftg_active, force_GBTRACK, use_force_trailing, update_waypoints, publish_static, noMemoryMode, avoid_static_obs), KF measurement variances (4) and detect sigma (all could be called sensor PHYSICAL), opponent size bounds (min/max_size_m), ftg_max_steer and ftg_track_width (close to physical limits or geometry), v_max 15 (the dynamics file says 20, so it is a chosen cap), k_reg (spline order, structural), prediction dt, occupancy_grid_threshold, and SM n_loc_wpnts (horizon length).
- PHYSICAL items that could be TUNING: the ggv/ax tables are flat constants (5.0 / 4.5 m/s²), so they look hand-picked rather than measured. curvlim 1.5 and volt_threshold are similar.
- I counted loop rates (SM 80 Hz, detect/tracking 40 Hz, opponent_trajectory 25 Hz, planner rates) and the `ot_planner` choice as INFRA. Some would argue they are TUNING.
- Map occupied_thresh/free_thresh: I counted them INFRA because they are the ROS map_server defaults.
- Hidden constants not counted (not ROS params), which would add to the true tuning surface. Examples: the start planner's sampling_dist, spline_scale, post_min/max_dist, kernel_size, evasion_dist, obs_traj_tresh, spline_bound_mindist, width_car; static avoidance's sampling_dist, lookahead and width_car; lane change's clear_after_frames and CCMA windows; opp_prediction's save_distance_back, max_v, min_v, max_a, min_a; SQP's min_radius; the controller's 50 Hz loop; GP kernel initial values. Roughly 25-30 of them.
- SQP is included in the 195. It only runs with `ot_planner:=sqp`.
