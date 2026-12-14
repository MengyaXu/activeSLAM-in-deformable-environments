#!/bin/bash
# Headless demo of "Active SLAM in deformable environments" in GNU Octave.
# For each environment: copy the upstream folder to a work dir, generate the noise
# with getNoise.m, run the EKF with the predetermined path (op=1) and with the local
# active planner (op=2); on the heart also the global (op=21) and combined (op=31)
# planners of global_main.m. Prints a metrics table and "[demo] RESULT: PASS|FAIL".
set -u
REPO=/opt/activeSLAM
N_STEPS=${N_STEPS:-10}
ENVS=${ENVS:-"polygon heart"}
RUN_GLOBAL=${RUN_GLOBAL:-1}
SEED=${SEED:-1}
OUT_DIR=${OUT_DIR:-$(mktemp -d)}
mkdir -p "$OUT_DIR"
OCT="octave-cli --no-gui --quiet --norc"
pass=1
echo "[demo] Octave $(octave-cli --version | head -1 | awk '{print $NF}'), N_STEPS=$N_STEPS, SEED=$SEED, OUT_DIR=$OUT_DIR"

run_case() {  # env_dir main op tag
  local t0=$SECONDS
  echo "[demo] $2 op=$3 ($4) ..."
  if $OCT "$REPO/docker/run_case.m" "$1" "$2" "$3" "$N_STEPS" "$4" > "$1/$4.log" 2>&1; then
    echo "[demo]   done in $((SECONDS - t0)) s"
  else
    echo "[demo]   FAILED after $((SECONDS - t0)) s; last lines of $1/$4.log:"
    tail -5 "$1/$4.log" | sed 's/^/[demo]     /'
    pass=0
  fi
}

for env in $ENVS; do
  work="$OUT_DIR/$env"
  rm -rf "$work"
  cp -r "$REPO/$env environment" "$work"
  mkdir -p "$work/noise" "$work/result" "$work/fig" "$work/video"
  echo "[demo] ===== $env environment ====="
  $OCT "$REPO/docker/gen_noise.m" "$work" "$SEED" 2>&1 | grep '^\[demo\]' || pass=0
  tags="${env}_predetermined ${env}_local"
  run_case "$work" EKF_main.m 1 "${env}_predetermined"
  run_case "$work" EKF_main.m 2 "${env}_local"
  if [ "$env" = heart ] && [ "$RUN_GLOBAL" = 1 ]; then
    run_case "$work" global_main.m 21 "${env}_global"
    run_case "$work" global_main.m 31 "${env}_combined"
    tags="$tags ${env}_global ${env}_combined"
  fi
  # shellcheck disable=SC2086
  $OCT "$REPO/docker/summarize.m" "$work" "$env" $tags
  [ "$(cat "$work/summary_status.txt" 2>/dev/null)" = ok ] || pass=0
done

if [ $pass = 1 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; exit 1; fi
