#!/bin/bash
set -eo pipefail

WS_ROOT="/ros2_ws"
SRC_DIR="${WS_ROOT}/src"
BACKUP_ROOT="/tmp/reseq_prod_backup"
BACKUP_BUILD="${BACKUP_ROOT}/build"
BACKUP_INSTALL="${BACKUP_ROOT}/install"
FORCE_REBUILD="${FORCE_REBUILD:-false}"
RESEQ_AUTO_ROSDEP="${RESEQ_AUTO_ROSDEP:-false}"

log() {
    echo "[reseq-prod-update] $*"
}

source_if_exists() {
    if [ -f "$1" ]; then
        # shellcheck disable=SC1090
        source "$1"
    fi
}

backup_dir_contents() {
    local src_dir="$1"
    local dst_dir="$2"
    rm -rf "${dst_dir}"
    mkdir -p "${dst_dir}"
    if [ -d "${src_dir}" ]; then
        cp -a "${src_dir}/." "${dst_dir}/"
    fi
}

restore_dir_contents() {
    local src_dir="$1"
    local dst_dir="$2"
    mkdir -p "${dst_dir}"
    # Clear volume contents without removing the Docker volume mount point itself
    find "${dst_dir}" -mindepth 1 -maxdepth 1 -exec rm -rf -- {} +
    if [ -d "${src_dir}" ]; then
        cp -a "${src_dir}/." "${dst_dir}/"
    fi
}

if ! git -C "${SRC_DIR}" rev-parse --is-inside-work-tree >/dev/null 2>&1; then
    log "ERROR: ${SRC_DIR} is not a git repository."
    exit 1
fi

PREV_COMMIT=$(git -C "${SRC_DIR}" rev-parse HEAD)
log "Current production commit: ${PREV_COMMIT}"

log "Fetching origin/main..."
if ! git -C "${SRC_DIR}" fetch origin main; then
    log "ERROR: Failed to fetch origin/main. Previous working deployment is untouched."
    exit 1
fi

TARGET_COMMIT=$(git -C "${SRC_DIR}" rev-parse origin/main)
log "Latest origin/main commit: ${TARGET_COMMIT}"

if [ "${PREV_COMMIT}" = "${TARGET_COMMIT}" ] && [ -f "${WS_ROOT}/install/setup.bash" ] && [ "${FORCE_REBUILD}" != "true" ]; then
    log "Production workspace is already up to date at ${TARGET_COMMIT}."
    exit 0
fi

# Snapshot current working build/install contents outside the volume mount points
log "Backing up current build/ and install/..."
backup_dir_contents "${WS_ROOT}/build" "${BACKUP_BUILD}"
backup_dir_contents "${WS_ROOT}/install" "${BACKUP_INSTALL}"

rollback() {
    log "Update failed! Restoring previous working deployment (${PREV_COMMIT})..."
    git -C "${SRC_DIR}" reset --hard "${PREV_COMMIT}" >/dev/null 2>&1 || true
    git -C "${SRC_DIR}" submodule sync --recursive >/dev/null 2>&1 || true
    git -C "${SRC_DIR}" submodule update --init --recursive >/dev/null 2>&1 || true
    restore_dir_contents "${BACKUP_BUILD}" "${WS_ROOT}/build"
    restore_dir_contents "${BACKUP_INSTALL}" "${WS_ROOT}/install"
    rm -rf "${BACKUP_ROOT}"
    log "Previous working deployment restored."
}

trap rollback ERR

log "Checking out origin/main and pinned submodules..."
git -C "${SRC_DIR}" checkout -B main origin/main
git -C "${SRC_DIR}" submodule sync --recursive
git -C "${SRC_DIR}" submodule update --init --recursive

source_if_exists "${ROS_ROOT:-/opt/ros/humble}/setup.bash"
source_if_exists "/realsense-ros/install/setup.bash"

cd "${WS_ROOT}"

if [ ! -f "${WS_ROOT}/install/setup.bash" ] || [ ! -d "${WS_ROOT}/build" ] || [ "${FORCE_REBUILD}" = "true" ]; then
    log "Running full colcon build..."
    colcon build --event-handlers=console_direct+
else
    DIFF_JSON=$(git -C "${SRC_DIR}" diff --name-status -M "${PREV_COMMIT}" "${TARGET_COMMIT}" | python3 /usr/local/bin/changed_packages.py from-git-diff "${SRC_DIR}")
    FULL_REBUILD=$(python3 -c 'import json,sys; print("true" if json.loads(sys.argv[1])["full_rebuild_needed"] else "false")' "${DIFF_JSON}")
    DEPS_CHANGED=$(python3 -c 'import json,sys; print("true" if json.loads(sys.argv[1])["deps_changed"] else "false")' "${DIFF_JSON}")
    CHANGED_PKGS=$(python3 -c 'import json,sys; print(" ".join(json.loads(sys.argv[1])["changed_pkgs"]))' "${DIFF_JSON}")

    if [ "${DEPS_CHANGED}" = "true" ]; then
        if [ "${RESEQ_AUTO_ROSDEP}" = "true" ]; then
            log "Dependency changes detected; running rosdep install..."
            rosdep install -i --from-path "${SRC_DIR}" --rosdistro "${ROS_DISTRO:-humble}" \
                --skip-keys="librealsense2 realsense2_camera gz_ros2_control ros_gz" \
                -y -t exec -t build
        else
            log "WARNING: package.xml dependency changes detected. If new system/ROS dependencies were added, rebuild the image or run with RESEQ_AUTO_ROSDEP=true."
        fi
    fi

    if [ "${FULL_REBUILD}" = "true" ]; then
        log "Package removal/rename detected; running full colcon build..."
        colcon build --event-handlers=console_direct+
    elif [ -n "${CHANGED_PKGS}" ]; then
        log "Changed packages: ${CHANGED_PKGS}"
        log "Incrementally building affected packages and dependents..."
        # shellcheck disable=SC2086
        colcon build --packages-above ${CHANGED_PKGS} --event-handlers=console_direct+
    else
        log "No ROS package source changes detected between ${PREV_COMMIT} and ${TARGET_COMMIT}; skipping colcon build."
    fi
fi

trap - ERR
rm -rf "${BACKUP_ROOT}"
log "Production workspace updated successfully to ${TARGET_COMMIT}."
