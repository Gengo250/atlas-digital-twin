#!/usr/bin/env bash
# ATLAS Digital Twin task runner (Phase 14). One entry point for the whole application:
#
#   infrastructure/atlas.sh setup           Python venv (Gateway deps), vision env (uv), web packages (npm)
#   infrastructure/atlas.sh init            generate .env (secrets) once; render storage credentials
#   infrastructure/atlas.sh infra-up        operational DB, object storage, Prometheus, Grafana (+ Mosaico)
#   infrastructure/atlas.sh migrate         apply operational database migrations (Alembic)
#   infrastructure/atlas.sh create-admin U  create (or reset) an ADMIN user; password read from the terminal
#   infrastructure/atlas.sh seed-dev        development users admin/operador/visualizador; generated passwords go to
#                                           .dev-credentials.json (mode 600, git-ignored), never to the terminal
#   infrastructure/atlas.sh cli ARGS...     operational CLI with the .env connection (check, current, register-model ...)
#   infrastructure/atlas.sh build           colcon build (with .venv) + web bundle
#   infrastructure/atlas.sh start           lite runtime (engine + 3 Nav2 + Gateway) in the background
#   infrastructure/atlas.sh perception [P]  perception service in the background: all 11 cameras registered (8 fixed,
#                                           3 onboard), inference per profile P = low | standard | full (default
#                                           ATLAS_PERCEPTION_PROFILE or standard) and the operators' saved settings
#   infrastructure/atlas.sh cameras         camera catalogue of the running perception service (state per camera)
#   infrastructure/atlas.sh web             frontend dev server (http://127.0.0.1:5173)
#   infrastructure/atlas.sh status | health  processes, containers, endpoints
#   infrastructure/atlas.sh test            unit/integration suites (engine, scene, routing, navigation, recorder, Gateway, vision, web)
#   infrastructure/atlas.sh e2e [DIR]       30-step browser E2E on the live stack (screenshots + report in DIR)
#   infrastructure/atlas.sh stop            stop the processes started by this script (own process groups only)
#   infrastructure/atlas.sh infra-down      stop containers (volumes are kept; never `down -v`)
#   infrastructure/atlas.sh backup [DIR]    pg_dump of the operational DB + object-store export
#   infrastructure/atlas.sh restore FILE    restore an operational DB dump (asks for confirmation)
#   infrastructure/atlas.sh logs NAME       tail a process log (runtime | perception | web)
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OPS="$ROOT/infrastructure/operations"
RUN="$ROOT/.runtime/atlas"
ENV_FILE="$ROOT/.env"
mkdir -p "$RUN"
export PATH="$ROOT/.tools/node_modules/node/bin:$ROOT/.tools/uv/bin:$PATH"

die() { echo "atlas: $*" >&2; exit 1; }
load_env() {
  [[ -f "$ENV_FILE" ]] || die "missing $ENV_FILE: run 'infrastructure/atlas.sh init' first"
  set -a; source "$ENV_FILE"; set +a
  # Derived connection settings of the Gateway / perception service (secrets stay in .env only).
  export TWIN_DATABASE_URL="${TWIN_DATABASE_URL:-postgresql+psycopg://atlas:${ATLAS_DB_PASSWORD}@127.0.0.1:${ATLAS_DB_PORT:-5433}/atlas_ops}"
  export TWIN_OBJECT_STORE_ENDPOINT="${TWIN_OBJECT_STORE_ENDPOINT:-127.0.0.1:${ATLAS_S3_PORT:-9000}}"
  export TWIN_OBJECT_STORE_ACCESS_KEY="${TWIN_OBJECT_STORE_ACCESS_KEY:-$ATLAS_S3_ACCESS_KEY}"
  export TWIN_OBJECT_STORE_SECRET_KEY="${TWIN_OBJECT_STORE_SECRET_KEY:-$ATLAS_S3_SECRET_KEY}"
}
# ROS + .venv environment. install/ is sourced only when it exists: `build` runs it on a fresh clone, before any
# colcon build. Commands that import the workspace packages call need_build first.
ros_env() {
  [[ -f "$ROOT/.venv/bin/activate" ]] || die "missing $ROOT/.venv: run 'infrastructure/atlas.sh setup' first"
  set +u; source /opt/ros/jazzy/setup.bash
  if [[ -f "$ROOT/install/setup.bash" ]]; then source "$ROOT/install/setup.bash"; fi
  source "$ROOT/.venv/bin/activate"; set -u
}
need_build() {
  [[ -f "$ROOT/install/setup.bash" ]] || die "workspace not built: run 'infrastructure/atlas.sh build' first"
}
compose() { docker compose --project-directory "$OPS" -f "$OPS/compose.yaml" --env-file "$ENV_FILE" "$@"; }
start_bg() {   # name, command... : own session (process group) so stop kills only what we started
  local name="$1"; shift
  if [[ -f "$RUN/$name.pid" ]] && kill -0 "$(cat "$RUN/$name.pid")" 2>/dev/null; then echo "$name already running"; return; fi
  setsid bash -c "$*" > "$RUN/$name.log" 2>&1 < /dev/null &
  echo $! > "$RUN/$name.pid"; echo "$name started (pgid $(cat "$RUN/$name.pid"), log $RUN/$name.log)"
}
stop_bg() {
  local name="$1" pid
  [[ -f "$RUN/$name.pid" ]] || return 0
  pid="$(cat "$RUN/$name.pid")"
  if kill -0 "$pid" 2>/dev/null; then
    kill -INT -- "-$pid" 2>/dev/null || true
    for _ in $(seq 1 30); do kill -0 "$pid" 2>/dev/null || break; sleep 1; done
    kill -TERM -- "-$pid" 2>/dev/null || true
  fi
  rm -f "$RUN/$name.pid"; echo "$name stopped"
}

cmd="${1:-help}"; shift || true
case "$cmd" in
  setup)
    command -v uv >/dev/null || die "uv not found (expected in $ROOT/.tools/uv/bin or on PATH)"
    # ROS 2 Python packages come from the system (rclpy etc.): the venv sees system site-packages.
    [[ -x "$ROOT/.venv/bin/python" ]] || uv venv --system-site-packages --python /usr/bin/python3 "$ROOT/.venv"
    uv pip install --python "$ROOT/.venv/bin/python" -r "$ROOT/src/digital_twin_gateway/requirements.txt"
    (cd "$ROOT/vision" && uv sync)
    (cd "$ROOT/web/digital-twin" && npm ci)
    ;;
  init)
    if [[ -f "$ENV_FILE" ]]; then echo "$ENV_FILE exists: keeping its secrets"; else
      gen() { python3 -c 'import secrets; print(secrets.token_urlsafe(32))'; }
      umask 077
      cat > "$ENV_FILE" <<EOF
# ATLAS local environment (generated by infrastructure/atlas.sh init; never commit this file)
ATLAS_DB_PASSWORD=$(gen)
ATLAS_DB_PORT=5433
ATLAS_S3_ACCESS_KEY=atlas$(python3 -c 'import secrets; print(secrets.token_hex(6))')
ATLAS_S3_SECRET_KEY=$(gen)
ATLAS_S3_PORT=9000
ATLAS_GRAFANA_PASSWORD=$(gen)
ATLAS_GRAFANA_PORT=3000
ATLAS_ENVIRONMENT=development
TWIN_AUTH_MODE=required
TWIN_SERVICE_TOKEN=$(gen)$(gen)
TWIN_OBJECT_STORE_BUCKET=atlas-media
TWIN_PERCEPTION_URL=http://127.0.0.1:8100
EOF
      echo "wrote $ENV_FILE"
    fi
    load_env
    mkdir -p "$OPS/.runtime"
    python3 - "$OPS/.runtime/s3.json" <<'PY'
import json, os, sys
json.dump({"identities": [{"name": "atlas", "credentials": [{"accessKey": os.environ["ATLAS_S3_ACCESS_KEY"],
           "secretKey": os.environ["ATLAS_S3_SECRET_KEY"]}], "actions": ["Admin", "Read", "Write", "List", "Tagging"]}]},
          open(sys.argv[1], "w"))
PY
    chmod 600 "$OPS/.runtime/s3.json"; echo "rendered $OPS/.runtime/s3.json"
    ;;
  infra-up)
    load_env; compose up -d --wait
    if [[ -f "$ROOT/infrastructure/mosaico/.env" ]]; then (cd "$ROOT/infrastructure/mosaico" && docker compose up -d --wait) || echo "Mosaico not started"; fi
    compose ps
    ;;
  infra-down) load_env; compose stop; (cd "$ROOT/infrastructure/mosaico" && docker compose stop) || true ;;
  migrate)
    need_build; load_env; ros_env
    python -m digital_twin_gateway.ops.cli migrate
    ;;
  create-admin)
    need_build; load_env; ros_env
    [[ $# -ge 1 ]] || die "usage: atlas.sh create-admin USERNAME"
    python -m digital_twin_gateway.ops.cli create-user "$1" --role ADMIN
    ;;
  seed-dev) need_build; load_env; ros_env; python -m digital_twin_gateway.ops.cli seed-dev ;;
  cli) need_build; load_env; ros_env; python -m digital_twin_gateway.ops.cli "$@" ;;
  build)
    ros_env
    (cd "$ROOT" && python -m colcon build --symlink-install)
    (cd "$ROOT/web/digital-twin" && npm run build)
    ;;
  start)
    need_build; load_env
    start_bg runtime "set +u; source /opt/ros/jazzy/setup.bash; source '$ROOT/install/setup.bash'; source '$ROOT/.venv/bin/activate'; set -u; exec ros2 launch amr_lite_sim lite_navigation.launch.py ${ATLAS_LAUNCH_ARGS:-}"
    ;;
  perception)
    need_build; load_env
    # OpenMP worker threads (libgomp, loaded by PyTorch) busy-wait between operations: with the default one per core
    # the service took 3.5 cores for 4 sources and the engine fell to RTF 0.80; with 2, about 2 cores and RTF 1.0 (F13.4).
    # Cameras are registered from the catalogue whatever runs (Phase 15): no --sources needed. ATLAS_PERCEPTION_ARGS
    # stays for development pins (e.g. --sources fixed:cam_06 fixes the inference set; registration is unchanged).
    profile="${1:-${ATLAS_PERCEPTION_PROFILE:-standard}}"
    [[ "$profile" =~ ^[a-z_]+$ ]] || die "invalid profile '$profile'"
    start_bg perception "set +u; source /opt/ros/jazzy/setup.bash; source '$ROOT/install/setup.bash'; set -u; cd '$ROOT/vision'; export OMP_NUM_THREADS=${ATLAS_PERCEPTION_OMP_THREADS:-2}; exec uv run python scripts/serve_perception.py --profile $profile ${ATLAS_PERCEPTION_ARGS:-}"
    ;;
  cameras)
    curl -s --max-time 3 http://127.0.0.1:8100/api/v1/perception/health | python3 -c '
import json, sys
h = json.load(sys.stdin)
print(json.dumps({k: h[k] for k in h if k in ("ready", "profile", "sources", "registered", "gateway_sync", "inference_sources")}, ensure_ascii=False, indent=1))' \
      || die "perception service not running (atlas.sh perception)"
    ;;
  web) start_bg web "cd '$ROOT/web/digital-twin'; exec npm run dev" ;;
  stop) for n in web perception runtime; do stop_bg "$n"; done ;;
  status)
    for n in runtime perception web; do
      if [[ -f "$RUN/$n.pid" ]] && kill -0 "$(cat "$RUN/$n.pid")" 2>/dev/null; then echo "$n: running (pgid $(cat "$RUN/$n.pid"))"; else echo "$n: stopped"; fi
    done
    [[ -f "$ENV_FILE" ]] && { load_env; compose ps --format 'table {{.Service}}\t{{.Status}}'; } || true
    ;;
  health)
    for url in http://127.0.0.1:8000/api/v1/health http://127.0.0.1:8000/api/v1/ready http://127.0.0.1:8100/api/v1/perception/health \
               http://127.0.0.1:9090/-/ready http://127.0.0.1:3000/api/health; do
      code=$(curl -s -o /dev/null -w '%{http_code}' --max-time 3 "$url" || true); echo "$code $url"
    done
    ;;
  backup)
    load_env; dir="${1:-$ROOT/.runtime/backups}"; mkdir -p "$dir"; stamp=$(date -u +%Y%m%dT%H%M%SZ)
    compose exec -T database pg_dump -U atlas -d atlas_ops -Fc > "$dir/atlas_ops_$stamp.dump"
    sha256sum "$dir/atlas_ops_$stamp.dump" > "$dir/atlas_ops_$stamp.dump.sha256"
    docker run --rm -v atlas-operations_ops_objects:/data:ro -v "$dir":/backup alpine:3.20 tar -C /data -czf "/backup/atlas_objects_$stamp.tgz" . \
      && sha256sum "$dir/atlas_objects_$stamp.tgz" > "$dir/atlas_objects_$stamp.tgz.sha256" || echo "object-store export skipped"
    echo "backup written to $dir ($stamp)"
    ;;
  restore)
    load_env; [[ $# -ge 1 && -f "$1" ]] || die "usage: atlas.sh restore FILE.dump"
    read -r -p "Restore $1 over the operational database atlas_ops (current data is replaced)? type RESTORE: " answer
    [[ "$answer" == RESTORE ]] || die "aborted"
    compose exec -T database pg_restore -U atlas -d atlas_ops --clean --if-exists --no-owner < "$1"
    echo "restored $1"
    ;;
  test)
    need_build; ros_env
    # Own ROS domain: test nodes (command guards, Gateway runtimes) must neither appear in the live graph nor see
    # the live one (a lingering test /cmd_vel publisher failed test_ros_runtime, F14.1).
    export ROS_DOMAIN_ID="${ATLAS_TEST_ROS_DOMAIN_ID:-89}"
    (cd "$ROOT/src/amr_lite_sim" && python -m pytest -q test)
    (cd "$ROOT/src/atlas_scene" && python -m pytest -q test)
    (cd "$ROOT/src/amr_route_planner" && python -m pytest -q test)
    (cd "$ROOT/src/amr_navigation" && python -m pytest -q test)
    (cd "$ROOT/src/digital_twin_recorder" && python -m pytest -q test)   # Mosaico integration tests skip without Mosaico
    (cd "$ROOT/src/digital_twin_gateway" && PYTHONPATH="$PWD:$ROOT/src/atlas_scene:${PYTHONPATH:-}" python -m pytest -q test)
    (cd "$ROOT/vision" && CUDA_VISIBLE_DEVICES= uv run python -m pytest -q tests)
    (cd "$ROOT/web/digital-twin" && npx tsc --noEmit && npx vitest run)
    ;;
  e2e)
    dir="$(realpath -m "${1:-$ROOT/evidence/e2e}")"     # the test runs in web/digital-twin: make the path absolute
    curl -sf -o /dev/null --max-time 3 http://127.0.0.1:8000/api/v1/health || die "Gateway not running (atlas.sh start)"
    curl -sf -o /dev/null --max-time 3 http://127.0.0.1:5173/ops.html || die "web dev server not running (atlas.sh web)"
    (cd "$ROOT/web/digital-twin" && ATLAS_E2E_EVIDENCE_DIR="$dir" npx playwright test test/ops_e2e.browser.ts --reporter=line)
    ;;
  logs) tail -n 100 -f "$RUN/${1:?name}.log" ;;
  *) sed -n '2,26p' "$0" ;;
esac
