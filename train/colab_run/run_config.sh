# Settings shared by the G4 launcher, the Colab side and the Mac launcher.
# Override any of them in the environment, e.g. G4_HOURS=6.5.
RUN_NAME=${RUN_NAME:-rainbow_v5_r4_extend_2m}
TOTAL_STEPS=${TOTAL_STEPS:-2000000}   # must stay the same for the whole run
G4_HOURS=${G4_HOURS:-7.0}             # training time per G4 session (CU ~8.7/h)
G4_WORKERS=${G4_WORKERS:-46}
G4_DEVICE=${G4_DEVICE:-cuda}
MAC_WORKERS=${MAC_WORKERS:-6}
MAC_HOURS=${MAC_HOURS:-168}           # the Mac stops after this or at TOTAL_STEPS
SYNC_MINUTES=${SYNC_MINUTES:-15}      # Colab -> Google Drive backup
DOWNLOAD_MINUTES=${DOWNLOAD_MINUTES:-60}  # Colab -> this Mac backup
DRIVE_SUBDIR="Traffic-Light-ABM/runs"
# Learning settings: identical on every machine (a resume refuses changes).
TRAIN_ARGS=(--scenario lvl --backend python --algorithm rainbow --reward-mode r4
            --state-version v5 --sim-config train/colab_run/sim_config_extend_5s.json
            --gamma 0.99
            --rollout-mode async --learner thread --rollout-decisions 16
            --episode-horizon 8000 --total-steps "$TOTAL_STEPS" --warmup 2000
            --validate-every 250
            # Demand: each episode draws 50-130 % of 2400 veh/h per arm and a
            # 0-20 % heavier Hoang Dao Thuy axis (NW-SE), fixed for the episode.
            --demand-scale-min 0.5 --demand-scale-max 1.3 --axis-imbalance-max 0.2
            # At gamma=0.99 and 1.3x, worst-case R4 return reaches ~-10545: widen C51
            # to [-12000, 0] with the same 40-unit atom spacing (301 atoms).
            --c51-v-min -12000 --c51-atoms 301
            # Kept for shared reward_settings compatibility on resume/eval.
            --queue-feature-scale log)
