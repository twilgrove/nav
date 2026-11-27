#!/bin/bash
set -euo pipefail

NAME=nav
NAV_ROOT=/opt/nav
. "$NAV_ROOT/config/image.env"
. "$NAV_ROOT/config/nav.env.default"
[ -f "$NAV_ROOT/config/nav.env" ] && . "$NAV_ROOT/config/nav.env"
NAV_HOME=${NAV_HOME:-$(getent passwd 1000 | cut -d: -f6)}

pull() {
  if [ -n "${NAV_REGISTRY_MIRROR:-}" ] && [[ "$NAV_IMAGE" == ghcr.io/* ]]; then
    local mirror="$NAV_REGISTRY_MIRROR/${NAV_IMAGE#ghcr.io/}"
    if docker pull "$mirror"; then
      docker tag "$mirror" "$NAV_IMAGE"
      docker rmi "$mirror" >/dev/null 2>&1 || true
      return 0
    fi
  fi
  docker pull "$NAV_IMAGE"
}

start() {
  until docker image inspect "$NAV_IMAGE" >/dev/null 2>&1 || pull; do
    sleep 10
  done
  if [ -z "$NAV_HOME" ] || [ ! -d "$NAV_HOME" ]; then
    echo "NAV_HOME '$NAV_HOME' is not a directory, set it in $NAV_ROOT/config/nav.env" >&2
    exit 1
  fi
  docker rm -f "$NAME" >/dev/null 2>&1 || true
  mkdir -p "$NAV_ROOT/log"
  local env=() v
  for v in ROS_DOMAIN_ID RMW_IMPLEMENTATION ROS_LOCALHOST_ONLY; do
    [ -n "${!v:-}" ] && env+=(-e "$v=${!v}")
  done
  docker run -d --name "$NAME" --privileged \
    --network host --ipc host --pid host \
    -v /dev:/dev \
    -v "$NAV_ROOT":"$NAV_ROOT" \
    -v "$NAV_HOME":/data \
    -v /etc/localtime:/etc/localtime:ro \
    -w /data \
    -e COLCON_DEFAULTS_FILE="$NAV_ROOT/config/colcon-defaults.yaml" \
    -e COLCON_LOG_PATH="$NAV_ROOT/build/log" \
    "${env[@]}" \
    ${NAV_DOCKER_ARGS:-} \
    "$NAV_IMAGE" \
    bash -c "printf 'source /opt/ros/humble/setup.bash\nsource $NAV_ROOT/install/setup.bash\n' >> /etc/bash.bashrc && exec sleep infinity" >/dev/null
  docker images --format '{{.Repository}}:{{.Tag}}' "${NAV_IMAGE%:*}" \
    | grep -vxF "$NAV_IMAGE" | xargs -r docker rmi >/dev/null 2>&1 || true
}

case "${1:-}" in
  start) start ;;
  wait) exec docker wait "$NAME" ;;
  stop) docker rm -f "$NAME" >/dev/null 2>&1 || true ;;
  *) echo "usage: $0 start|wait|stop" >&2; exit 2 ;;
esac
