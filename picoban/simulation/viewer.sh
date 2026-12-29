#!/bin/sh
set -eu
cd "$(dirname "$0")"
: "${DISPLAY:?X11 or XWayland required}"
command -v xauth >/dev/null || { echo 'Install xauth on the host.' >&2; exit 1; }
export HOST_UID="$(id -u)" HOST_GID="$(id -g)"
PICOBAN_AUTH=$(mktemp)
export PICOBAN_AUTH
trap 'rm -f "$PICOBAN_AUTH"' EXIT
xauth nlist "$DISPLAY" | sed 's/^..../ffff/' | xauth -f "$PICOBAN_AUTH" nmerge -
test -s "$PICOBAN_AUTH" || { echo 'No X11 cookie for DISPLAY.' >&2; exit 1; }
docker compose -f compose.yaml -f compose.viewer.yaml run --rm sim python run.py --viewer "$@"
