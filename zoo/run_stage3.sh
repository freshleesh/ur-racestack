#!/usr/bin/env bash
# Stage-3 runs (after training). 4 episode + 4 rollout threads, nice.
#   tuning seeds 1000-1004 (mpc_obs), robustness seeds 3000-3004, evaluation seeds 0-9.
# Usage: zoo/run_stage3.sh <part> ; part = mpcobs_tune | robust | robust_obsnoise | learn | gen | gen_scaled | leader
set -euo pipefail
cd "$(dirname "$0")/.."
bin=target/unicorn-zoo/release/unicorn-bench
out=results/zoo/stage3
th=(--threads 4 --rollout-threads 4)
TLN='tinylidarnet:{"model":"results/zoo/stage3/learn/tinylidarnet.onnx"}'
PPO='ppo:{"model":"results/zoo/stage3/learn/ppo/ppo_best.onnx","v_min":1.0,"v_max":8.0}'
case "${1:?part}" in
mpcobs_tune)
  nice -n 10 "$bin" "${th[@]}" --seeds 5 --seed-base 1000 --scenarios static,opp0.5 --opp-laps 1 \
    --tracks f,map_test,f1tenth:Spielberg --drivers mpc_obs \
    --driver 'mpc_obs:{"horizon":12}' --driver 'mpc_obs:{"obstacle_margin":0.25}' \
    --driver 'mpc_obs:{"obstacle_influence":3.0}' --driver 'mpc_obs:{"iterations":3}' \
    --driver 'mpc_obs:{"horizon":12,"obstacle_margin":0.25,"iterations":3}' \
    --driver 'mpc_obs:{"horizon":12,"obstacle_influence":3.0,"iterations":3}' \
    --out "$out/tuning_mpc_obs" > "$out/tuning_mpc_obs.log" 2>&1 ;;
robust)
  D=(--drivers map,pp,stanley,mpc,mpc_obs,mppi,mppi_st,ftg,disparity,wall_follow,unicorn --driver "$TLN" --driver "$PPO")
  T=(--tracks f,map_test,f1tenth:Oschersleben --scenarios tt --seeds 5 --seed-base 3000)
  run() { local name=$1; shift; nice -n 10 "$bin" "${th[@]}" "${D[@]}" "${T[@]}" "$@" --out "$out/robust/$name" > "$out/robust/$name.log" 2>&1; }
  mkdir -p "$out/robust"
  run nominal
  run mu1.0 --mu 1.0
  run mu0.7 --mu 0.7
  run mu0.5 --mu 0.5
  run noise0.05 --scan-noise 0.05
  run noise0.10 --scan-noise 0.10
  run delay20 --cmd-delay-ms 20
  run delay40 --cmd-delay-ms 40
  run ctrl25 --ctrl-hz 25 ;;
learn)
  nice -n 10 "$bin" "${th[@]}" --seeds 10 --scenarios tt,static --drivers map,mppi_st,disparity \
    --driver "$TLN" --driver "$PPO" \
    --tracks f,map_test,f1tenth:Oschersleben,f1tenth:Montreal,f1tenth:Spielberg,f1tenth:Zandvoort,f1tenth:SaoPaulo,f1tenth:YasMarina,f1tenth:Spa,f1tenth:Austin,f1tenth:Monza,f1tenth:Sochi \
    --out "$out/learn_eval" > "$out/learn_eval.log" 2>&1 ;;
gen)
  nice -n 10 "$bin" "${th[@]}" --seeds 10 --scenarios tt,static,opp0.5,opp0.7,opp0.9 \
    --drivers unicorn,map,mpc,mpc_obs,mppi_st --driver 'unicorn:{"fixes":"recommended"}' \
    --driver 'unicorn:{"ot_sectors":"all"}' --tracks gen:IMS,gen:Hockenheim \
    --out "$out/gen_tracks" > "$out/gen_tracks.log" 2>&1 ;;
robust_obsnoise)
  D=(--drivers map,pp,stanley,mpc,mpc_obs,mppi,mppi_st,ftg,disparity,wall_follow,unicorn --driver "$TLN" --driver "$PPO")
  T=(--tracks f,map_test,f1tenth:Oschersleben --scenarios tt --seeds 5 --seed-base 3000)
  for n in 0.05 0.10; do
    nice -n 10 "$bin" "${th[@]}" "${D[@]}" "${T[@]}" --obs-noise $n --out "$out/robust/obsnoise$n" > "$out/robust/obsnoise$n.log" 2>&1
  done ;;
gen_scaled)
  nice -n 10 "$bin" "${th[@]}" --seeds 10 --scenarios tt,static,opp0.5 --drivers "" \
    --driver 'unicorn:{"sector_scaling":0.7}' --driver 'map:{"plan_speed_scale":0.7}' \
    --driver 'mpc_obs:{"plan_speed_scale":0.7}' --driver 'mppi_st:{"plan_speed_scale":0.7}' \
    --tracks gen:IMS,gen:Hockenheim --out "$out/gen_tracks_scaled" > "$out/gen_tracks_scaled.log" 2>&1 ;;
leader)
  nice -n 10 "$bin" "${th[@]}" --seeds 10 --scenarios tt,static,opp0.5,opp0.7,opp0.9 \
    --drivers mpc,mpc_obs --driver 'mpc_obs:{"detector":"oracle"}' --driver 'mpc_obs:{"obstacles":"scan"}' \
    --tracks f,map_test,f1tenth:Oschersleben,f1tenth:Montreal \
    --out "$out/mpc_obs" > "$out/mpc_obs.log" 2>&1 ;;
*) echo "unknown part $1" >&2; exit 2 ;;
esac
