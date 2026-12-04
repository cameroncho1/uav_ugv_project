#!/usr/bin/env bash
# Paired localization trials that keep per-sample CSVs. Run in Linux:
#   paper/sim/localization_runs.sh <built repository> <output directory>
set -eo pipefail

ROOT="$(cd "$1" && pwd)"
OUTPUT="$2"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-61}" GZ_PARTITION="${GZ_PARTITION:-paper_localization}"
export ROUTE=long DURATION=91 MEASUREMENT_PROFILE=drift

# Drift profile, one seed, all three GPS cases.
SEEDS=513 "$ROOT/scripts/run_cooperative_trials.sh" "$OUTPUT/drift"

# GPS lost at 10 s, 8 m outlier every tenth relative sample, no UAV observations from 35 to 55 s.
SEEDS="513 514 515" GPS_CASES=off OUTLIER_EVERY=10 DROPOUT_START=35.0 DROPOUT_END=55.0 \
  "$ROOT/scripts/run_cooperative_trials.sh" "$OUTPUT/robust"

echo "localization runs finished"
