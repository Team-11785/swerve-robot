#!/usr/bin/env bash
# End-to-end replay check (task C5): drive the sim with a script, replay its log, and compare.
#
# Usage: tools/replay/check_replay.sh            run sim + drive + replay + compare
#        tools/replay/check_replay.sh LOG.wpilog replay and compare an existing log (e.g. a real one)
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
TOOLS_DIR="$REPO_ROOT/tools/replay"
export JAVA_HOME="${JAVA_HOME_OVERRIDE:-$HOME/wpilib/2026/jdk}"
JNI_DIR="$REPO_ROOT/build/jni/release"
WORK_DIR="$(mktemp -d)"
SIM_STARTUP_TIMEOUT_SECS=60
REPLAY_TIMEOUT_SECS=120

build_robot() {
  (cd "$REPO_ROOT" && ./gradlew -q simulateExternalJavaRelease)
  ROBOT_JAR="$(ls "$REPO_ROOT"/build/libs/*.jar | head -1)"
}

# Replaces the current (sub)shell with the robot jar, run in WORK_DIR so its logs/ land there.
# Call it inside ( ... ) so the script itself keeps running. Extra args prefix the command.
run_robot() {
  cd "$WORK_DIR"
  LD_LIBRARY_PATH="$JNI_DIR" exec "$@" "$JAVA_HOME/bin/java" \
    -Djava.library.path="$JNI_DIR" -jar "$ROBOT_JAR"
}

record_sim_log() {
  echo "== Running sim and driving it"
  (HALSIM_EXTENSIONS="$JNI_DIR/libhalsim_ds_socket.so" run_robot) > "$WORK_DIR/sim.out" 2>&1 &
  local robot_pid=$!
  wait_for_startup "$robot_pid"
  python3 -I "$TOOLS_DIR/ds_drive.py"
  kill -TERM "$robot_pid" 2>/dev/null || true
  wait "$robot_pid" 2>/dev/null || true
  SOURCE_LOG="$(ls -t "$WORK_DIR"/logs/*.wpilog | head -1)"
  echo "   recorded $SOURCE_LOG"
}

wait_for_startup() {
  local robot_pid=$1
  for _ in $(seq "$SIM_STARTUP_TIMEOUT_SECS"); do
    grep -q "Robot program startup complete" "$WORK_DIR/sim.out" && return 0
    kill -0 "$robot_pid" 2>/dev/null || { cat "$WORK_DIR/sim.out"; exit 1; }
    sleep 1
  done
  echo "Sim did not start"; kill "$robot_pid"; exit 1
}

replay_log() {
  echo "== Replaying $SOURCE_LOG"
  (ROBOT_SIM_MODE=REPLAY AKIT_LOG_PATH="$SOURCE_LOG" run_robot timeout "$REPLAY_TIMEOUT_SECS") \
    > "$WORK_DIR/replay.out" 2>&1 || true
  REPLAY_LOG="${SOURCE_LOG%.wpilog}_sim.wpilog"
  [[ -f "$REPLAY_LOG" ]] || { echo "Replay wrote no log"; tail -20 "$WORK_DIR/replay.out"; exit 1; }
}

build_robot
if [[ $# -ge 1 ]]; then
  SOURCE_LOG="$(realpath "$1")"
else
  record_sim_log
fi
replay_log
echo "== Comparing"
python3 -I "$TOOLS_DIR/compare_replay.py" "$REPLAY_LOG"
echo "Logs kept in $WORK_DIR"
