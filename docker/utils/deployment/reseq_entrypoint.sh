#!/bin/bash
set -eo pipefail

WS_ROOT="/ros2_ws"
SRC_DIR="${WS_ROOT}/src"
BUILD_MANIFEST="${WS_ROOT}/build/.build_manifest.json"
RESEQ_ENV="${RESEQ_ENV:-dev}"
RESEQ_MODE="${RESEQ_MODE:-core}"
RESEQ_AUTO_ROSDEP="${RESEQ_AUTO_ROSDEP:-false}"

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
        for pkg in ${removed_pkgs}; do
            rm -rf "${WS_ROOT}/build/${pkg}" "${WS_ROOT}/install/${pkg}"
        done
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

case "${RESEQ_MODE}" in
    core)
        log "Launching CORE configuration (movement only)..."
        exec ros2 launch reseq_ros2 reseq_launch.py \
            config_file:=reseq_mk2_can.yaml \
            sensors:=false \
            cv:=false
        ;;
    full)
        log "Launching FULL configuration (core + sensors + CV + SLAM)..."
        exec ros2 launch reseq_ros2 reseq_launch.py \
            config_file:=reseq_mk2_can.yaml \
            slam:=true \
            cv_mode:=3
        ;;
    *)
        log "ERROR: Invalid RESEQ_MODE='${RESEQ_MODE}'. Expected 'core' or 'full'."
        exit 1
        ;;
esac
