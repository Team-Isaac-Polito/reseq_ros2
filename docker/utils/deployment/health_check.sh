#!/bin/bash
# Report STARTING / READY / FAILED for a running RESE.Q container.
#
# Exit codes:
#   0 = READY
#   1 = STARTING (still converging, retry later)
#   2 = FAILED
set -uo pipefail

WS_ROOT="${WS_ROOT:-/ros2_ws}"
SRC_DIR="${WS_ROOT}/src"
STARTED_AT_FILE="${WS_ROOT}/log/.reseq_started_at"
HEALTH_TIMEOUT="${RESEQ_HEALTH_TIMEOUT:-120}"
CONTROLLER_MANAGER_TIMEOUT="${RESEQ_HEALTH_CM_TIMEOUT:-10}"
CONFIG_FILE="${RESEQ_CONFIG_FILE:-reseq_mk2_can.yaml}"

now="$(date +%s)"
started_at="$(cat "${STARTED_AT_FILE}" 2>/dev/null || echo "${now}")"
case "${started_at}" in
    ''|*[!0-9]*) started_at="${now}" ;;
esac
elapsed=$((now - started_at))
if [ "${elapsed}" -lt 0 ]; then
    elapsed=0
fi

source_if_exists() {
    if [ -f "$1" ]; then
        # shellcheck disable=SC1090
        source "$1"
    fi
}

source_if_exists "${ROS_ROOT:-/opt/ros/${ROS_DISTRO:-humble}}/setup.bash"
source_if_exists "/realsense-ros/install/setup.bash"
source_if_exists "${WS_ROOT}/install/setup.bash"

report() {
    local state="$1"
    shift
    echo "${state}: $* (${elapsed}s/${HEALTH_TIMEOUT}s)"
    case "${state}" in
        READY) exit 0 ;;
        STARTING) exit 1 ;;
        *) exit 2 ;;
    esac
}

waiting_or_failed() {
    local reason="$1"
    if [ "${elapsed}" -ge "${HEALTH_TIMEOUT}" ]; then
        report FAILED "${reason}"
    fi
    report STARTING "${reason}"
}

# The controller manager may not be up yet while the workspace is building or
# ros2_control is starting.
controllers_output=""
if ! controllers_output="$(timeout "${CONTROLLER_MANAGER_TIMEOUT}" ros2 control list_controllers 2>/dev/null)"; then
    waiting_or_failed "controller_manager is not reachable"
fi

declare -A controller_states=()
while IFS= read -r line; do
    line="${line%$'\r'}"
    [ -z "${line}" ] && continue
    name="${line%%[*}"
    if [ "${name}" = "${line}" ]; then
        continue
    fi
    rest="${line#*]}"
    rest="${rest# }"
    status="${rest%% *}"
    controller_states["${name}"]="${status}"
done <<< "${controllers_output}"

# Derive the controllers that must be active from the robot configuration.
num_modules="${RESEQ_HEALTH_NUM_MODULES:-}"
if [ -z "${num_modules}" ]; then
    config_path="${SRC_DIR}/reseq_description/config/mk2/${CONFIG_FILE}"
    if [ -f "${config_path}" ]; then
        num_modules="$(awk -F: '/^num_modules:/{gsub(/[[:space:]"]/, "", $2); print $2; exit}' "${config_path}")"
    fi
fi
case "${num_modules}" in
    ''|*[!0-9]*) num_modules=3 ;;
esac

arm_enabled="${RESEQ_ARM:-true}"
yaw_enabled="${RESEQ_LAUNCH_YAW_CONTROLLERS:-true}"
pitch_enabled="${RESEQ_LAUNCH_PITCH_CONTROLLERS:-true}"

expected_controllers=("joint_state_broadcaster")
for ((i = 1; i <= num_modules; i++)); do
    expected_controllers+=("diff_controller${i}")
done
if [ "${yaw_enabled}" != "false" ] && [ "${num_modules}" -gt 1 ]; then
    for ((i = 2; i <= num_modules; i++)); do
        expected_controllers+=("yaw_controller${i}")
    done
fi
if [ "${pitch_enabled}" != "false" ] && [ "${num_modules}" -gt 1 ]; then
    for ((i = 2; i <= num_modules; i++)); do
        expected_controllers+=("pitch_controller${i}")
    done
fi
for ((i = 1; i <= num_modules; i++)); do
    expected_controllers+=("imu${i}_broadcaster")
done
if [ "${arm_enabled}" != "false" ]; then
    expected_controllers+=("joint_group_velocity_controller")
fi

missing_controllers=()
inactive_controllers=()
for controller in "${expected_controllers[@]}"; do
    status="${controller_states[${controller}]:-}"
    if [ -z "${status}" ]; then
        missing_controllers+=("${controller}")
    elif [ "${status}" != "active" ]; then
        inactive_controllers+=("${controller}=${status}")
    fi
done

# A controller in error is terminal: waiting will not fix it.
for controller in "${!controller_states[@]}"; do
    status="${controller_states[${controller}]}"
    if [ "${status}" = "error" ] || [ "${status}" = "finalized" ]; then
        report FAILED "controller ${controller} is ${status}"
    fi
done

# Hardware must be visible and active. list_hardware_components is available in
# ros2_control Humble and reports the lifecycle state of each component.
hardware_output=""
if ! hardware_output="$(timeout "${CONTROLLER_MANAGER_TIMEOUT}" ros2 control list_hardware_components 2>/dev/null)"; then
    waiting_or_failed "hardware components are not readable through controller_manager"
fi

hardware_total=0
hardware_active=0
hardware_failed=()
while IFS= read -r line; do
    line="${line%$'\r'}"
    if [[ "${line}" =~ label=([^[:space:]]+) ]]; then
        label="${BASH_REMATCH[1]}"
        hardware_total=$((hardware_total + 1))
        case "${label}" in
            active) hardware_active=$((hardware_active + 1)) ;;
            error|finalized) hardware_failed+=("${label}") ;;
        esac
    fi
done <<< "${hardware_output}"

if [ "${#hardware_failed[@]}" -gt 0 ]; then
    report FAILED "hardware component is ${hardware_failed[0]}"
fi
if [ "${hardware_total}" -eq 0 ]; then
    waiting_or_failed "no hardware components reported"
fi
if [ "${hardware_active}" -ne "${hardware_total}" ]; then
    waiting_or_failed "hardware components active ${hardware_active}/${hardware_total}"
fi

if [ "${#missing_controllers[@]}" -gt 0 ]; then
    waiting_or_failed "waiting for controllers: ${missing_controllers[*]}"
fi
if [ "${#inactive_controllers[@]}" -gt 0 ]; then
    waiting_or_failed "controllers not active: ${inactive_controllers[*]}"
fi

report READY "${#expected_controllers[@]}/${#expected_controllers[@]} controllers active, ${hardware_active}/${hardware_total} hardware components active"
