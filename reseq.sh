#!/bin/bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${SCRIPT_DIR}"

ENV_FILE="${SCRIPT_DIR}/.env"
CONTAINER_NAME="reseq"
LOCK_FILE="${SCRIPT_DIR}/.reseq.lock"

usage() {
    cat <<EOF
Usage: ./reseq.sh <command> [args]

Launch modes (persistent, non-interactive via docker compose up -d):
  dev core       Local workspace bind mount + incremental build, movement only
  dev full       Local workspace bind mount + incremental build, core + sensors + CV + SLAM
  prod core      Isolated production workspace (no fetch/build on start), movement only
  prod full      Isolated production workspace (no fetch/build on start), core + sensors + CV + SLAM

Management commands:
  prod update    Fetch latest origin/main + pinned submodules and incrementally build prod
  update         Alias for 'prod update'
  build          Rebuild the reseq:orin Docker image
  start          Start using the currently persisted .env configuration
  stop           Stop the running reseq container gracefully
  restart        Restart the running reseq container
  status         Show persisted mode configuration and container status
  health         Report STARTING, READY or FAILED (exit 0/1/2)
  logs           Follow container logs
  shell          Open an interactive bash shell in the running container
  help, -h       Show this help message

Concurrent management commands are serialized with flock. A production update
also takes an exclusive workspace lock, so a container cannot start against a
workspace that is being rebuilt.

Launch arguments can be overridden from .env, for example:
  RESEQ_PASSIVE_YAW=true
EOF
}

acquire_lock() {
    if ! command -v flock >/dev/null 2>&1; then
        echo "[reseq] WARNING: flock is unavailable; concurrent management commands are not protected." >&2
        return 0
    fi
    exec 9>"${LOCK_FILE}"
    if ! flock -n 9; then
        echo "[reseq] ERROR: Another management command is already running (lock: ${LOCK_FILE})." >&2
        exit 75
    fi
}

set_env_var() {
    local key="$1"
    local val="$2"
    touch "${ENV_FILE}"
    if grep -qE "^${key}=" "${ENV_FILE}"; then
        sed -i "s|^${key}=.*|${key}=${val}|" "${ENV_FILE}"
    else
        echo "${key}=${val}" >> "${ENV_FILE}"
    fi
}

get_env_var() {
    local key="$1"
    local default_val="$2"
    if [ -f "${ENV_FILE}" ]; then
        local val
        val=$(grep -E "^${key}=" "${ENV_FILE}" | tail -n 1 | cut -d= -f2- || true)
        if [ -n "${val}" ]; then
            echo "${val}"
            return 0
        fi
    fi
    echo "${default_val}"
}

running_service() {
    docker inspect -f '{{index .Config.Labels "com.docker.compose.service"}}' "${CONTAINER_NAME}" 2>/dev/null || true
}

active_profile() {
    local service
    service=$(running_service)
    if [ -n "${service}" ] && [ "${service}" != "reseq" ]; then
        echo "${service#reseq-}"
    else
        get_env_var "COMPOSE_PROFILES" "dev"
    fi
}

stop_all() {
    docker compose --profile "$(active_profile)" down
}

start_mode() {
    local env_name="$1"
    local mode_name="$2"
    local target_service="reseq-${env_name}"
    local current_service
    current_service=$(running_service)

    if [ -n "${current_service}" ] && [ "${current_service}" != "${target_service}" ]; then
        echo "[reseq] Stopping conflicting '${current_service}' container before switching to '${target_service}'..."
        stop_all
    fi

    set_env_var "COMPOSE_PROFILES" "${env_name}"
    set_env_var "RESEQ_MODE" "${mode_name}"

    echo "[reseq] Starting ${env_name} (${mode_name})..."
    docker compose --profile "${env_name}" up -d
    echo "[reseq] Active: env=${env_name}, mode=${mode_name}"
    echo "[reseq] Useful commands: ./reseq.sh logs | ./reseq.sh status | ./reseq.sh stop"
}

prod_update() {
    local current_service
    current_service=$(running_service)
    local was_prod_running="false"

    if [ "${current_service}" = "reseq-prod" ]; then
        was_prod_running="true"
        echo "[reseq] Stopping running production container before updating..."
        stop_all
    fi

    echo "[reseq] Updating isolated production workspace from origin/main..."
    local update_rc=0
    docker compose --profile prod-update run --rm reseq-prod-update || update_rc=$?

    if [ "${update_rc}" -eq 42 ]; then
        echo "[reseq] The image must be rebuilt for the new dependencies: ./reseq.sh build" >&2
    fi

    if [ "${was_prod_running}" = "true" ]; then
        echo "[reseq] Restarting production container..."
        docker compose --profile prod up -d
    fi

    return "${update_rc}"
}

health() {
    if ! docker inspect "${CONTAINER_NAME}" >/dev/null 2>&1; then
        echo "reseq health: FAILED (container '${CONTAINER_NAME}' does not exist)"
        return 2
    fi

    local status restarts exit_code health_rc
    status=$(docker inspect -f '{{.State.Status}}' "${CONTAINER_NAME}" 2>/dev/null || echo "unknown")
    restarts=$(docker inspect -f '{{.RestartCount}}' "${CONTAINER_NAME}" 2>/dev/null || echo "0")

    case "${status}" in
        running)
            set +e
            docker exec "${CONTAINER_NAME}" /health_check.sh
            health_rc=$?
            set -e
            if [ "${health_rc}" -eq 126 ] || [ "${health_rc}" -eq 127 ]; then
                echo "reseq health: FAILED (health check is missing from the image; run ./reseq.sh build)"
                return 2
            fi
            return "${health_rc}"
            ;;
        restarting)
            if [ "${restarts:-0}" -gt 3 ]; then
                echo "reseq health: FAILED (container is crash-looping; restart count ${restarts})"
                return 2
            fi
            echo "reseq health: STARTING (container is restarting; restart count ${restarts})"
            return 1
            ;;
        created|paused)
            echo "reseq health: STARTING (container is ${status})"
            return 1
            ;;
        exited|dead)
            exit_code=$(docker inspect -f '{{.State.ExitCode}}' "${CONTAINER_NAME}" 2>/dev/null || echo "unknown")
            echo "reseq health: FAILED (container is ${status}; exit code ${exit_code})"
            return 2
            ;;
        *)
            echo "reseq health: FAILED (unexpected container status '${status}')"
            return 2
            ;;
    esac
}

if [ "$#" -lt 1 ]; then
    usage
    exit 1
fi

case "$1" in
    health|status|logs|shell|help|-h|--help) ;;
    *) acquire_lock ;;
esac

case "$1" in
    dev|prod)
        if [ "$#" -ne 2 ]; then
            echo "[reseq] ERROR: Expected a mode after '$1' (core | full${1:+ | update})." >&2
            usage
            exit 1
        fi
        case "$2" in
            core|full)
                start_mode "$1" "$2"
                ;;
            update)
                if [ "$1" != "prod" ]; then
                    echo "[reseq] ERROR: 'update' is only supported for 'prod' (dev uses your local workspace)." >&2
                    exit 1
                fi
                prod_update
                ;;
            *)
                echo "[reseq] ERROR: Unknown subcommand '$1 $2'." >&2
                usage
                exit 1
                ;;
        esac
        ;;
    update)
        prod_update
        ;;
    build)
        echo "[reseq] Rebuilding reseq:orin Docker image..."
        docker compose --profile dev build
        ;;
    start)
        env_name=$(get_env_var "COMPOSE_PROFILES" "dev")
        mode_name=$(get_env_var "RESEQ_MODE" "core")
        start_mode "${env_name}" "${mode_name}"
        ;;
    stop)
        echo "[reseq] Stopping reseq container..."
        stop_all
        ;;
    restart)
        env_name=$(get_env_var "COMPOSE_PROFILES" "dev")
        echo "[reseq] Restarting reseq (${env_name})..."
        docker compose --profile "${env_name}" restart
        ;;
    status)
        env_name=$(get_env_var "COMPOSE_PROFILES" "unset")
        mode_name=$(get_env_var "RESEQ_MODE" "unset")
        echo "Configured (.env): COMPOSE_PROFILES=${env_name}, RESEQ_MODE=${mode_name}"
        docker compose --profile "$(active_profile)" ps
        ;;
    health)
        health
        ;;
    logs)
        docker compose --profile "$(active_profile)" logs -f
        ;;
    shell)
        docker exec -it "${CONTAINER_NAME}" bash
        ;;
    help|-h|--help)
        usage
        ;;
    *)
        echo "[reseq] ERROR: Unknown command '$1'." >&2
        usage
        exit 1
        ;;
esac
