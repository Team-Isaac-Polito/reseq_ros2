#!/bin/bash
set -Eeuo pipefail

WS_ROOT="/ros2_ws"
SRC_DIR="${WS_ROOT}/src"
BACKUP_ROOT="${WS_ROOT}/backups"
LOCK_DIR="${WS_ROOT}/.locks"
LOCK_FILE="${LOCK_DIR}/workspace.lock"
FORCE_REBUILD="${FORCE_REBUILD:-false}"
BACKUP_RETAIN="${RESEQ_BACKUP_RETAIN:-3}"
SNAPSHOT=""
UPDATE_IN_PROGRESS="false"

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

restore_snapshot() {
    local snapshot_dir="$1"
    local previous_commit
    previous_commit=$(cat "${snapshot_dir}/commit" 2>/dev/null || true)
    if [ -z "${previous_commit}" ]; then
        log "ERROR: Backup ${snapshot_dir} has no recorded commit."
        return 1
    fi

    log "Restoring commit ${previous_commit} from ${snapshot_dir}..."
    rm -f "${SRC_DIR}/.git/index.lock"
    if ! git -C "${SRC_DIR}" reset --hard "${previous_commit}" >/dev/null 2>&1; then
        log "WARNING: Could not reset ${SRC_DIR} to ${previous_commit}."
    fi
    git -C "${SRC_DIR}" submodule sync --recursive >/dev/null 2>&1 \
        || log "WARNING: Could not sync submodules during rollback."
    git -C "${SRC_DIR}" submodule update --init --recursive >/dev/null 2>&1 \
        || log "WARNING: Could not restore pinned submodules during rollback."
    restore_dir_contents "${snapshot_dir}/build" "${WS_ROOT}/build"
    restore_dir_contents "${snapshot_dir}/install" "${WS_ROOT}/install"
    return 0
}

verify_workspace() {
    local expected_commit="$1"
    local ros_setup="${ROS_ROOT:-/opt/ros/${ROS_DISTRO:-humble}}/setup.bash"

    [ -f "${ros_setup}" ] || return 1
    [ -f "${WS_ROOT}/install/setup.bash" ] || return 1
    [ "$(git -C "${SRC_DIR}" rev-parse HEAD 2>/dev/null)" = "${expected_commit}" ] || return 1

    bash --noprofile --norc -c "
        set -e
        source '${ros_setup}'
        [ -f /realsense-ros/install/setup.bash ] && source /realsense-ros/install/setup.bash || true
        source '${WS_ROOT}/install/setup.bash'
        ros2 pkg prefix reseq_ros2 >/dev/null
    " >/dev/null 2>&1
}

recover_interrupted_update() {
    local snapshot_dirs=()
    local dir
    shopt -s nullglob
    for dir in "${BACKUP_ROOT}"/*; do
        if [ -f "${dir}/.incomplete" ]; then
            snapshot_dirs+=("${dir}")
        fi
    done
    shopt -u nullglob

    if [ "${#snapshot_dirs[@]}" -eq 0 ]; then
        return 0
    fi

    local newest
    newest=$(printf '%s\n' "${snapshot_dirs[@]}" | sort | tail -n 1)
    log "Detected an interrupted production update. Recovering ${newest}..."

    if [ -f "${newest}/.no-previous-deployment" ]; then
        log "WARNING: There was no previous working deployment to restore; a full build will be required."
        rm -f "${newest}/.incomplete"
        touch "${newest}/.failed-no-previous"
    elif ! restore_snapshot "${newest}" || ! verify_workspace "$(cat "${newest}/commit")"; then
        log "ERROR: Automatic recovery failed. Backup is preserved at ${newest}."
        return 1
    else
        rm -f "${newest}/.incomplete"
        touch "${newest}/.rollback-verified"
    fi

    for dir in "${snapshot_dirs[@]}"; do
        if [ "${dir}" != "${newest}" ]; then
            rm -f "${dir}/.incomplete"
            touch "${dir}/.superseded"
        fi
    done
    log "Interrupted update state cleared."
}

prune_backups() {
    local retain="${BACKUP_RETAIN}"
    case "${retain}" in
        ''|*[!0-9]*) retain=3 ;;
    esac
    if [ "${retain}" -lt 1 ]; then
        retain=1
    fi

    local completed=()
    local dir
    shopt -s nullglob
    for dir in "${BACKUP_ROOT}"/*; do
        if [ -f "${dir}/.complete" ]; then
            completed+=("${dir}")
        fi
    done
    shopt -u nullglob

    if [ "${#completed[@]}" -le "${retain}" ]; then
        return 0
    fi

    local sorted=()
    mapfile -t sorted < <(printf '%s\n' "${completed[@]}" | sort -r)
    for dir in "${sorted[@]:${retain}}"; do
        log "Pruning old backup ${dir}..."
        rm -rf "${dir}"
    done
}

check_image_dependencies() {
    log "package.xml dependency changes detected; checking the runtime image..."
    local rosdep_log="/tmp/reseq_rosdep_check.log"
    if command -v rosdep >/dev/null 2>&1 && rosdep check \
        --from-path "${SRC_DIR}" \
        --rosdistro "${ROS_DISTRO:-humble}" \
        --ignore-src \
        --skip-keys="librealsense2 realsense2_camera gz_ros2_control ros_gz" \
        -t exec -t build \
        >"${rosdep_log}" 2>&1; then
        log "All newly declared dependencies are already present in the runtime image."
        return 0
    fi

    log "ERROR: The runtime image does not satisfy the updated dependencies."
    log "An incremental update cannot install system/ROS packages into the runtime container."
    log "Rebuild the image and retry the update:"
    log "    ./reseq.sh build"
    log "    ./reseq.sh prod update"
    if [ -s "${rosdep_log}" ]; then
        log "rosdep reported:"
        tail -n 20 "${rosdep_log}" | sed 's/^/[reseq-prod-update]   /'
    fi
    return 42
}

on_error() {
    local rc="$1"
    trap - ERR INT TERM HUP
    set +e

    log "Production update failed (exit ${rc})."
    if [ "${UPDATE_IN_PROGRESS}" = "true" ] && [ -n "${SNAPSHOT}" ] && [ -d "${SNAPSHOT}" ]; then
        if [ -f "${SNAPSHOT}/.no-previous-deployment" ]; then
            log "No previous working deployment exists to roll back to; a full build will be required."
            rm -f "${SNAPSHOT}/.incomplete"
            touch "${SNAPSHOT}/.failed-no-previous"
        else
            local previous_commit
            previous_commit=$(cat "${SNAPSHOT}/commit" 2>/dev/null || true)
            log "Rolling back to the previous working deployment (${previous_commit})..."
            if restore_snapshot "${SNAPSHOT}" && verify_workspace "${previous_commit}"; then
                rm -f "${SNAPSHOT}/.incomplete"
                touch "${SNAPSHOT}/.rollback-verified"
                log "Previous working deployment restored and verified. Backup kept at ${SNAPSHOT}."
            else
                log "ERROR: Rollback verification failed. Backup preserved at ${SNAPSHOT}; the next update will retry recovery."
            fi
        fi
    else
        log "No workspace changes were made before the failure."
    fi
    exit "${rc}"
}
trap 'on_error $?' ERR
trap 'on_error 130' INT TERM HUP

if ! git -C "${SRC_DIR}" rev-parse --is-inside-work-tree >/dev/null 2>&1; then
    log "ERROR: ${SRC_DIR} is not a git repository."
    exit 1
fi

mkdir -p "${BACKUP_ROOT}" "${LOCK_DIR}"
exec 8>"${LOCK_FILE}"
if command -v flock >/dev/null 2>&1 && ! flock -x -n 8; then
    log "ERROR: Another operation is using the workspace (container running or another update in progress)."
    exit 75
fi

if ! recover_interrupted_update; then
    log "ERROR: Refusing to start a new update until the interrupted backup is recovered."
    trap - ERR INT TERM HUP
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

NEED_FULL_REBUILD="false"
if [ "${FORCE_REBUILD}" = "true" ] || [ ! -f "${WS_ROOT}/install/setup.bash" ] || [ ! -d "${WS_ROOT}/build" ] || ! verify_workspace "${PREV_COMMIT}"; then
    NEED_FULL_REBUILD="true"
fi

if [ "${PREV_COMMIT}" = "${TARGET_COMMIT}" ] && [ "${NEED_FULL_REBUILD}" = "false" ]; then
    log "Production workspace is already up to date at ${TARGET_COMMIT}."
    exit 0
fi

# Keep a persistent snapshot in a volume. Only mark it incomplete once the
# backup itself is complete, so an interruption during the copy is not treated
# as a restorable deployment.
SNAPSHOT="${BACKUP_ROOT}/$(date -u +%Y%m%dT%H%M%SZ)-${PREV_COMMIT:0:12}-$$"
log "Creating persistent backup at ${SNAPSHOT}..."
mkdir -p "${SNAPSHOT}"
echo "${PREV_COMMIT}" > "${SNAPSHOT}/commit"
python3 /usr/local/bin/changed_packages.py list-packages "${SRC_DIR}" > "${SNAPSHOT}/packages.json"
if [ ! -f "${WS_ROOT}/install/setup.bash" ]; then
    touch "${SNAPSHOT}/.no-previous-deployment"
fi
backup_dir_contents "${WS_ROOT}/build" "${SNAPSHOT}/build"
backup_dir_contents "${WS_ROOT}/install" "${SNAPSHOT}/install"
touch "${SNAPSHOT}/.incomplete"
UPDATE_IN_PROGRESS="true"

log "Checking out origin/main and pinned submodules..."
git -C "${SRC_DIR}" checkout -B main origin/main
git -C "${SRC_DIR}" submodule sync --recursive
git -C "${SRC_DIR}" submodule update --init --recursive

source_if_exists "${ROS_ROOT:-/opt/ros/humble}/setup.bash"
source_if_exists "/realsense-ros/install/setup.bash"

cd "${WS_ROOT}"

DIFF_LINES=$(git -C "${SRC_DIR}" diff --name-status -M "${PREV_COMMIT}" "${TARGET_COMMIT}")
DIFF_JSON=$(printf '%s\n' "${DIFF_LINES}" | python3 /usr/local/bin/changed_packages.py \
    from-git-diff "${SRC_DIR}" --removed-manifest "${SNAPSHOT}/packages.json")
FULL_REBUILD=$(python3 -c 'import json,sys; print("true" if json.loads(sys.argv[1])["full_rebuild_needed"] else "false")' "${DIFF_JSON}")
DEPS_CHANGED=$(python3 -c 'import json,sys; print("true" if json.loads(sys.argv[1])["deps_changed"] else "false")' "${DIFF_JSON}")
CHANGED_PKGS=$(python3 -c 'import json,sys; print(" ".join(json.loads(sys.argv[1])["changed_pkgs"]))' "${DIFF_JSON}")
REMOVED_PKGS=$(python3 -c 'import json,sys; print(" ".join(json.loads(sys.argv[1])["removed_pkgs"]))' "${DIFF_JSON}")

if [ "${DEPS_CHANGED}" = "true" ]; then
    # A temporary updater cannot add packages to the runtime image.
    check_image_dependencies
fi

# shellcheck disable=SC2086
python3 /usr/local/bin/changed_packages.py clean-artifacts "${WS_ROOT}" ${REMOVED_PKGS}

if [ "${NEED_FULL_REBUILD}" = "true" ] || [ "${FULL_REBUILD}" = "true" ]; then
    log "Running full colcon build..."
    colcon build --event-handlers=console_direct+
elif [ -n "${CHANGED_PKGS}" ]; then
    log "Changed packages: ${CHANGED_PKGS}"
    log "Incrementally building affected packages and dependents..."
    # shellcheck disable=SC2086
    colcon build --packages-above ${CHANGED_PKGS} --event-handlers=console_direct+
else
    log "No ROS package source changes detected between ${PREV_COMMIT} and ${TARGET_COMMIT}; skipping colcon build."
fi

if ! verify_workspace "${TARGET_COMMIT}"; then
    log "ERROR: Updated workspace failed verification; rolling back."
    false
fi

UPDATE_IN_PROGRESS="false"
trap - ERR INT TERM HUP
rm -f "${SNAPSHOT}/.incomplete"
touch "${SNAPSHOT}/.complete"
prune_backups
log "Production workspace updated successfully to ${TARGET_COMMIT}."
