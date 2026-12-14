#!/usr/bin/env bash
# 启动命名地点导航服务。默认 socket 与语音仓 voice.local.toml 保持一致。
set -euo pipefail

ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
SOCKET="${MRS_NAV_SOCKET:-$HOME/openflex_all/.runtime/nav-service.sock}"
PLACES="${MRS_NAV_PLACES:-$ROOT/openflex_ws/src/openflex_integrated/openflex_nav_service/config/places.yaml}"

if [ ! -f "$PLACES" ]; then
    echo "地点表不存在：$PLACES" >&2
    exit 1
fi

set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
if [ -f "$HOME/openflex_all/openflex_ws/install/setup.bash" ]; then
    # shellcheck disable=SC1091
    source "$HOME/openflex_all/openflex_ws/install/setup.bash"
fi
# shellcheck disable=SC1091
source "$ROOT/openflex_ws/install/setup.bash"
set -u

mkdir -p "$(dirname "$SOCKET")"
chmod 700 "$(dirname "$SOCKET")" 2>/dev/null || true

echo "导航服务 socket：$SOCKET"
echo "地点表：$PLACES"
exec ros2 run openflex_nav_service nav_service --ros-args \
    -p socket_path:="$SOCKET" \
    -p places_file:="$PLACES"
