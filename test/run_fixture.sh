#!/usr/bin/env bash
#
# Run both gz_double_v_bridge fixtures headless and verify the published
# messages. The world files are documented in ../README.md.
#
# Usage: test/run_fixture.sh [plugin-dir]
#
#   plugin-dir  Directory that contains
#               libpendarlab-gz_double_v_bridge.so. Defaults to <repo>/build,
#               so a normal in-tree build is enough:
#
#                 cmake -S . -B build
#                 cmake --build build -j
#                 test/run_fixture.sh
#
# The script exits 0 only when every check passes.

set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
PLUGIN_DIR="${1:-${REPO_DIR}/build}"
LIBRARY="${PLUGIN_DIR}/libpendarlab-gz_double_v_bridge.so"

if [[ ! -f "${LIBRARY}" ]]; then
  echo "error: ${LIBRARY} not found; build the plugin first" >&2
  exit 1
fi

WORK_DIR="$(mktemp -d)"
SERVER_PID=""
FAILURES=0

export GZ_PARTITION="gz_double_v_bridge_fixture_$$"
export GZ_PLUGIN_PATH="${PLUGIN_DIR}${GZ_PLUGIN_PATH:+:${GZ_PLUGIN_PATH}}"

cleanup() {
  stop_world
  rm -rf "${WORK_DIR}"
}
trap cleanup EXIT

fail() {
  echo "FAIL: $*"
  FAILURES=$((FAILURES + 1))
}

pass() {
  echo "PASS: $*"
}

start_world() {
  local world="$1"
  gz sim -r -s -v 4 "${world}" > "${WORK_DIR}/server.log" 2>&1 &
  SERVER_PID=$!
}

stop_world() {
  # The headless server in Gazebo Harmonic does not always leave its main loop
  # on SIGINT/SIGTERM, so escalate to SIGKILL: the fixture world has no state
  # worth saving.
  if [[ -n "${SERVER_PID}" ]] && kill -0 "${SERVER_PID}" 2>/dev/null; then
    kill "${SERVER_PID}" 2>/dev/null
    local attempt
    for attempt in 1 2 3 4 5; do
      kill -0 "${SERVER_PID}" 2>/dev/null || break
      sleep 0.2
    done
    kill -9 "${SERVER_PID}" 2>/dev/null
    wait "${SERVER_PID}" 2>/dev/null
  fi
  SERVER_PID=""
}

wait_for_topic() {
  local topic="$1"
  local attempt
  for attempt in $(seq 1 150); do
    if gz topic -l 2>/dev/null | grep -Fxq "${topic}"; then
      return 0
    fi
    sleep 0.2
  done
  return 1
}

echo_one() {
  # echo_one <topic> <output-file> [timeout-seconds]: wait for one message.
  timeout "${3:-15}" gz topic -e -t "$1" -n 1 --json-output > "$2" 2>/dev/null
}

publish_double_v() {
  # publish_double_v <topic> <comma-separated data>
  gz topic -t "$1" -m gz.msgs.Double_V -p "data: [$2]" >/dev/null 2>&1
}

check_values() {
  # check_values <motor-json> <servo-json-file>...: compare against the
  # expected fixture values passed as a Python snippet through stdin.
  python3 "$@"
}

########################################
# Fixture: the normal conversion path. #
########################################
run_fixture() {
  echo
  echo "== worlds/double_v_bridge_fixture.sdf"
  start_world "${REPO_DIR}/worlds/double_v_bridge_fixture.sdf"

  local motor_topic="/bridge_test/command/motor_speed"
  local servo0_topic="/model/bridge_test/servo_0"
  local servo1_topic="/model/bridge_test/servo_1"
  local joint_state_topic="/world/double_v_bridge_fixture/model/bridge_test/joint_state"

  if ! wait_for_topic "${motor_topic}"; then
    fail "fixture world never advertised ${motor_topic}"
    return
  fi

  if grep -q "Loaded system.*pendarlab::plugin::gz::DoubleVBridge" \
      "${WORK_DIR}/server.log"; then
    pass "plugin loaded as pendarlab::plugin::gz::DoubleVBridge"
  else
    fail "plugin load line not found in the server log"
  fi

  echo_one "${motor_topic}" "${WORK_DIR}/motor.json" &
  local motor_pid=$!
  echo_one "${servo0_topic}" "${WORK_DIR}/servo_0.json" &
  local servo0_pid=$!
  echo_one "${servo1_topic}" "${WORK_DIR}/servo_1.json" &
  local servo1_pid=$!

  sleep 1
  publish_double_v "/bridge_test/command/raw_actuators" "0.1, 0.2, 0.3, 0.4"
  sleep 2

  wait "${motor_pid}" || true
  wait "${servo0_pid}" || true
  wait "${servo1_pid}" || true

  echo_one "${joint_state_topic}" "${WORK_DIR}/joint_state.json" || true

  stop_world

  check_values "${WORK_DIR}/motor.json" "${WORK_DIR}/servo_0.json" \
      "${WORK_DIR}/servo_1.json" <<'PY'
import json
import sys

with open(sys.argv[1]) as stream:
    motor = json.load(stream)
with open(sys.argv[2]) as stream:
    servo0 = json.load(stream)
with open(sys.argv[3]) as stream:
    servo1 = json.load(stream)

# scale = 1000 2000 3000 4000, offset = 0 1 2 3, data = 0.1 0.2 0.3 0.4
# => scaled = 100 401 902 1603, vel_cmd_map = 2 0 3 1, pos_cmd_map = 1 3
expected_velocity = [902.0, 100.0, 1603.0, 401.0]
errors = []
if [round(value, 6) for value in motor["velocity"]] != expected_velocity:
    errors.append(
        "Actuators.velocity is %s, expected %s"
        % (motor["velocity"], expected_velocity))
if round(servo0["data"], 6) != 401.0:
    errors.append(
        "servo_0 is %s, expected 401" % servo0["data"])
if round(servo1["data"], 6) != 1603.0:
    errors.append(
        "servo_1 is %s, expected 1603" % servo1["data"])

if errors:
    print("FAIL: " + "; ".join(errors))
    sys.exit(1)
PY
  if [[ $? -ne 0 ]]; then
    FAILURES=$((FAILURES + 1))
  else
    pass "permuted vel_cmd_map and pos_cmd_map produce 902/100/1603/401"
    pass "servo_0 = 401 and servo_1 = 1603"
  fi

  # The rotors are driven by MulticopterMotorModel with
  # rotorVelocitySlowdownSim = 10, so their joint velocities are the
  # Actuators.velocity entries divided by 10.
  check_values "${WORK_DIR}/joint_state.json" <<'PY'
import json
import sys

with open(sys.argv[1]) as stream:
    state = json.load(stream)

velocity = {joint["name"]: joint["axis1"]["velocity"]
            for joint in state["joint"] if "axis1" in joint}
expected = {
    "rotor_0_joint": 902.0 / 10.0,
    "rotor_1_joint": 100.0 / 10.0,
    "rotor_2_joint": 1603.0 / 10.0,
    "rotor_3_joint": 401.0 / 10.0,
}
errors = []
for name, value in expected.items():
    actual = velocity.get(name)
    if actual is None or abs(actual - value) > 0.01 * abs(value):
        errors.append("%s is %s, expected %.3f" % (name, actual, value))
if errors:
    print("FAIL: " + "; ".join(errors))
    sys.exit(1)
PY
  if [[ $? -ne 0 ]]; then
    FAILURES=$((FAILURES + 1))
  else
    pass "rotor joints consume the mapped velocity slots"
  fi
}

##############################################
# Edge cases: fallbacks and out-of-range maps. #
##############################################
run_edge_cases() {
  echo
  echo "== worlds/double_v_bridge_edge_cases.sdf"
  start_world "${REPO_DIR}/worlds/double_v_bridge_edge_cases.sdf"

  local motor_topic="/edge_model/command/motor_speed"
  local servo0_topic="/model/edge_model/servo_0"
  local servo1_topic="/model/edge_model/servo_1"

  if ! wait_for_topic "${motor_topic}"; then
    fail "edge-case world never advertised ${motor_topic}"
    return
  fi

  if grep -q "must be attached to a model entity" "${WORK_DIR}/server.log"; then
    pass "world-level instance logs and returns instead of attaching"
  else
    fail "no error for the world-level plugin instance"
  fi

  if grep -q "could not parse <scale> entry \[1\]" "${WORK_DIR}/server.log"; then
    pass "malformed <scale> token falls back with a warning"
  else
    fail "no warning for the malformed <scale> token"
  fi

  echo_one "${motor_topic}" "${WORK_DIR}/edge_motor.json" &
  local motor_pid=$!
  echo_one "${servo0_topic}" "${WORK_DIR}/edge_servo_0.json" &
  local servo0_pid=$!
  echo_one "${servo1_topic}" "${WORK_DIR}/edge_servo_1.json" 5 &
  local servo1_pid=$!

  sleep 1
  publish_double_v "/edge_model/command/raw_actuators" "4, 5, 6"
  sleep 2

  wait "${motor_pid}" || true
  wait "${servo0_pid}" || true
  wait "${servo1_pid}" || true

  stop_world

  # scale = 2 not_a_number => 2 1, offset = 10 => 10 0 0,
  # data = 4 5 6 => scaled = 18 5 6,
  # vel_cmd_map = 0 7 1 => 18 0 5, pos_cmd_map = 1 9 => servo_0 = 5, no
  # servo_1 (channel 9 does not exist).
  check_values "${WORK_DIR}/edge_motor.json" "${WORK_DIR}/edge_servo_0.json" <<'PY'
import json
import sys

with open(sys.argv[1]) as stream:
    motor = json.load(stream)
with open(sys.argv[2]) as stream:
    servo0 = json.load(stream)

errors = []
if [round(value, 6) for value in motor["velocity"]] != [18.0, 0.0, 5.0]:
    errors.append(
        "Actuators.velocity is %s, expected [18, 0, 5]" % motor["velocity"])
if round(servo0["data"], 6) != 5.0:
    errors.append("servo_0 is %s, expected 5" % servo0["data"])
if errors:
    print("FAIL: " + "; ".join(errors))
    sys.exit(1)
PY
  if [[ $? -ne 0 ]]; then
    FAILURES=$((FAILURES + 1))
  else
    pass "short scale/offset fall back to 1.0/0.0"
    pass "out-of-range velocity channel leaves its slot at 0.0"
    pass "out-of-range position channel publishes nothing on servo_1"
  fi

  if [[ -s "${WORK_DIR}/edge_servo_1.json" ]]; then
    fail "servo_1 received $(cat "${WORK_DIR}/edge_servo_1.json") but should stay silent"
  else
    pass "servo_1 stayed silent for the out-of-range channel"
  fi

  if grep -q "refers to input channel 7" "${WORK_DIR}/server.log" &&
      grep -q "refers to input channel 9" "${WORK_DIR}/server.log"; then
    pass "out-of-range indices are reported in the log"
  else
    fail "out-of-range warnings missing from the server log"
  fi
}

run_fixture
run_edge_cases

echo
if [[ ${FAILURES} -eq 0 ]]; then
  echo "All fixture checks passed."
  exit 0
fi

echo "${FAILURES} fixture check(s) failed."
exit 1
