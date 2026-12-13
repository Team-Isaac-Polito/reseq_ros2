#!/bin/bash
set -eo pipefail

WS_ROOT="/ros2_ws"
SRC_DIR="${WS_ROOT}/src"
BUILD_MANIFEST="${WS_ROOT}/build/.build_manifest.json"
RESEQ_ENV="${RESEQ_ENV:-dev}"
RESEQ_MODE="${RESEQ_MODE:-core}"
RESEQ_AUTO_ROSDEP="${RESEQ_AUTO_ROSDEP:-false}"
LOCK_DIR="${WS_ROOT}/.locks"
LOCK_FILE="${LOCK_DIR}/workspace.lock"
STATE_DIR="${WS_ROOT}/log"
STARTED_AT_FILE="${STATE_DIR}/.reseq_started_at"

log() {
    echo "[reseq-entrypoint] $*"
}

source_if_exists() {
    if [ -f "$1" ]; then
        # shellcheck disable=SC1090
        source "$1"
    fi
}

source_base_ros() {
    source_if_exists "${ROS_ROOT:-/opt/ros/humble}/setup.bash"
    source_if_exists "/realsense-ros/install/setup.bash"
}

# Management commands take the host-side lock in reseq.sh. This lock lives in a
# volume shared with the production updater, so a container can never launch
# while build/install is being replaced.
acquire_workspace_lock() {
    mkdir -p "${LOCK_DIR}"
    exec 8>"${LOCK_FILE}"
    if command -v flock >/dev/null 2>&1; then
        if ! flock -s -n 8; then
            log "ERROR: Another operation is modifying the workspace (production update in progress)."
            exit 75
        fi
    else
        log "WARNING: flock is not available; concurrent update protection is disabled."
    fi
}

mark_started() {
    mkdir -p "${STATE_DIR}"
    date +%s > "${STARTED_AT_FILE}"
}

maybe_install_rosdeps() {
    if [ "${RESEQ_AUTO_ROSDEP}" = "true" ]; then
        log "Dependency changes detected; running rosdep install..."
        rosdep install -i --from-path "${SRC_DIR}" --rosdistro "${ROS_DISTRO:-humble}" \
            --skip-keys="librealsense2 realsense2_camera gz_ros2_control ros_gz" \
            -y -t exec -t build
    else
        log "WARNING: package.xml dependency changes detected. If new system/ROS dependencies were added, rebuild the image or run with RESEQ_AUTO_ROSDEP=true."
    fi
}

build_dev_workspace() {
    source_base_ros
    cd "${WS_ROOT}"

    if [ ! -f "${WS_ROOT}/install/setup.bash" ] || [ ! -f "${BUILD_MANIFEST}" ]; then
        log "No prior dev build manifest found; running full colcon build..."
        colcon build --event-handlers=console_direct+
        python3 /usr/local/bin/changed_packages.py save-manifest "${BUILD_MANIFEST}" "${SRC_DIR}"
        return 0
    fi

    local diff_json
    diff_json=$(python3 /usr/local/bin/changed_packages.py diff-manifest "${BUILD_MANIFEST}" "${SRC_DIR}")

    local full_rebuild deps_changed changed_pkgs removed_pkgs
    full_rebuild=$(python3 -c 'import json,sys; print("true" if json.loads(sys.argv[1])["full_rebuild_needed"] else "false")' "${diff_json}")
    deps_changed=$(python3 -c 'import json,sys; print("true" if json.loads(sys.argv[1])["deps_changed"] else "false")' "${diff_json}")
    changed_pkgs=$(python3 -c 'import json,sys; print(" ".join(json.loads(sys.argv[1])["changed_pkgs"]))' "${diff_json}")
    removed_pkgs=$(python3 -c 'import json,sys; print(" ".join(json.loads(sys.argv[1])["removed_pkgs"]))' "${diff_json}")

    if [ "${deps_changed}" = "true" ]; then
        maybe_install_rosdeps
    fi

    if [ "${full_rebuild}" = "true" ]; then
        log "Package removal/rename detected (${removed_pkgs}); cleaning removed artifacts and running full colcon build..."
        # shellcheck disable=SC2086
        python3 /usr/local/bin/changed_packages.py clean-artifacts "${WS_ROOT}" ${removed_pkgs}
        colcon build --event-handlers=console_direct+
        python3 /usr/local/bin/changed_packages.py save-manifest "${BUILD_MANIFEST}" "${SRC_DIR}"
    elif [ -n "${changed_pkgs}" ]; then
        log "Detected changes in packages: ${changed_pkgs}"
        log "Rebuilding affected packages and dependents..."
        # shellcheck disable=SC2086
        colcon build --packages-above ${changed_pkgs} --event-handlers=console_direct+
        python3 /usr/local/bin/changed_packages.py save-manifest "${BUILD_MANIFEST}" "${SRC_DIR}"
    else
        log "No source, file, or package changes detected; skipping colcon build."
    fi
}

# Forward launch arguments from the environment without editing scripts or
# rebuilding the image. For example RESEQ_PASSIVE_YAW=true becomes
# passive_yaw:=true. Only arguments declared by reseq_launch.py are accepted.
LAUNCH_ARG_NAMES=(
    version config_file arm sensors cv cv_mode d_twin slam slam_mode autonomy
    map_file spawn_x spawn_y log_level external_log_level app use_sim_time
    sim_mode arm_max_cartesian_vel arm_max_angular_vel arm_max_joint_vel
    arm_robot_forward_rpy use_moveit launch_yaw_controllers
    launch_pitch_controllers passive_yaw no_body_controllers no_arm_controllers
)

launch_reseq() {
    local -A launch_args=(
        [config_file]="reseq_mk2_can.yaml"
    )

    case "${RESEQ_MODE}" in
        core)
            launch_args[sensors]="false"
            launch_args[cv]="false"
            ;;
        full)
            launch_args[slam]="true"
            launch_args[cv_mode]="3"
            ;;
        *)
            log "ERROR: Invalid RESEQ_MODE='${RESEQ_MODE}'. Expected 'core' or 'full'."
            exit 1
            ;;
    esac

    local name env_name value
    for name in "${LAUNCH_ARG_NAMES[@]}"; do
        env_name="RESEQ_$(printf '%s' "${name}" | tr '[:lower:]' '[:upper:]')"
        value="${!env_name:-}"
        if [ -n "${value}" ]; then
            launch_args["${name}"]="${value}"
        fi
    done

    local launch_cmd=(ros2 launch reseq_ros2 reseq_launch.py)
    local arg_names
    arg_names=$(printf '%s\n' "${!launch_args[@]}" | sort)
    while IFS= read -r name; do
        [ -z "${name}" ] && continue
        launch_cmd+=("${name}:=${launch_args[${name}]}")
    done <<< "${arg_names}"

    log "Launching ${RESEQ_MODE} configuration: ${launch_cmd[*]}"
    exec "${launch_cmd[@]}"
}

acquire_workspace_lock
mark_started

# Allow explicit command override (e.g., docker compose run ... bash)
if [ "$#" -gt 0 ]; then
    source_base_ros
    source_if_exists "${WS_ROOT}/install/setup.bash"
    exec "$@"
fi

case "${RESEQ_ENV}" in
    dev)
        log "Starting in DEVELOPMENT mode (workspace: ${SRC_DIR})"
        build_dev_workspace
        ;;
    prod)
        log "Starting in PRODUCTION mode (using pre-built deployment)"
        if [ ! -f "${WS_ROOT}/install/setup.bash" ]; then
            log "ERROR: Production workspace is not built (${WS_ROOT}/install/setup.bash missing)."
            log "Run './reseq.sh prod update' or rebuild the Docker image first."
            exit 1
        fi
        ;;
    *)
        log "ERROR: Invalid RESEQ_ENV='${RESEQ_ENV}'. Expected 'dev' or 'prod'."
        exit 1
        ;;
esac

source_base_ros
source_if_exists "${WS_ROOT}/install/setup.bash"

launch_reseq
