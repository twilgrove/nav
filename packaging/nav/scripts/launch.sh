#!/bin/bash
set -euo pipefail

NAME=nav
NAV_ROOT=/opt/nav
SELF=$NAV_ROOT/scripts/launch.sh
PID_FILE=/tmp/nav-launch.pid
STOP_TIMEOUT=5

members() {
  ps -eo pid=,pgid= | awk -v g="$1" '$2 == g {print $1}'
}

kill_group() {
  local q
  for q in $(members "$1"); do
    if grep -qa /opt/ "/proc/$q/cmdline" 2>/dev/null; then
      kill "-$2" "$q" 2>/dev/null || true
    fi
  done
}

case "${1:-}" in
  start)
    . "$NAV_ROOT/config/nav.env.default"
    [ -f "$NAV_ROOT/config/nav.env" ] && . "$NAV_ROOT/config/nav.env"
    if [ "${NAV_LOG_KEEP_DAYS:-0}" -gt 0 ]; then
      find "$NAV_ROOT/log" -mindepth 1 -maxdepth 1 -type d -mtime +"$NAV_LOG_KEEP_DAYS" -exec rm -rf {} + 2>/dev/null || true
    fi
    exec docker exec -e PYTHONUNBUFFERED=1 "$NAME" "$SELF" _run "$NAV_LAUNCH"
    ;;
  stop)
    docker exec "$NAME" "$SELF" _stop || true
    ;;
  _run)
    if old=$(cat "$PID_FILE" 2>/dev/null); then
      kill_group "$old" KILL
    fi
    export ROS_LOG_DIR=$NAV_ROOT/log/$(date +%F)/$(date +%H-%M-%S)
    mkdir -p "$ROS_LOG_DIR"
    echo $$ > "$PID_FILE"
    set +u
    source /opt/ros/humble/setup.bash
    source "$NAV_ROOT/install/setup.bash"
    exec ros2 launch $2
    ;;
  _stop)
    p=$(cat "$PID_FILE" 2>/dev/null) || exit 0
    rm -f "$PID_FILE"
    kill -INT "$p" 2>/dev/null || true
    for _ in $(seq $((STOP_TIMEOUT * 10))); do
      [ -z "$(members "$p")" ] && exit 0
      sleep 0.1
    done
    kill_group "$p" KILL
    ;;
  *)
    echo "usage: $0 start|stop" >&2
    exit 2
    ;;
esac
