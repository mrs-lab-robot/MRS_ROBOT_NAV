#!/usr/bin/env bash
# 构建导航仓。默认只构建导航服务；加 --all 同时构建 RTAB-Map 导航栈。
set -euo pipefail

ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"

set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
if [ -f "$HOME/openflex_all/openflex_ws/install/setup.bash" ]; then
    # shellcheck disable=SC1091
    source "$HOME/openflex_all/openflex_ws/install/setup.bash"
fi
set -u

echo "== 构建 openflex_nav_service =="
(
    cd "$ROOT/openflex_ws"
    colcon build --packages-select openflex_nav_service
)

if [ "${1:-}" = "--all" ]; then
    echo "== 构建 openflex_rtabmap =="
    (
        cd "$ROOT/openflex_rtabmap_ws"
        colcon build --packages-select openflex_rtabmap
    )
fi

echo
echo "构建完成。加载环境："
echo "  source $ROOT/openflex_ws/install/setup.bash"
if [ "${1:-}" = "--all" ]; then
    echo "  source $ROOT/openflex_rtabmap_ws/install/setup.bash"
fi
