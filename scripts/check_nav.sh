#!/usr/bin/env bash
# 检查导航服务状态和地点表。
set -euo pipefail

SOCKET="${MRS_NAV_SOCKET:-$HOME/openflex_all/.runtime/nav-service.sock}"

echo "socket：$SOCKET"
if [ ! -S "$SOCKET" ]; then
    echo "导航服务没有启动：socket 不存在" >&2
    exit 1
fi

echo
echo "== /status =="
curl -s --unix-socket "$SOCKET" http://localhost/status
echo
echo
echo "== /places =="
curl -s --unix-socket "$SOCKET" http://localhost/places
echo
