#!/usr/bin/env bash
# Reliable desktop launcher for the MRS control console.
# - normalises the ROS / Qt / X11 session environment
# - brings an existing window to the front instead of silently starting a duplicate
# - writes the GUI output to ~/.cache/openflex_gui/launch-*.log
set -u

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-2}"
export QT_QPA_PLATFORM="${QT_QPA_PLATFORM:-xcb}"

uid_num="$(id -u)"
if [ -z "${XDG_RUNTIME_DIR:-}" ] && [ -d "/run/user/$uid_num" ]; then
    export XDG_RUNTIME_DIR="/run/user/$uid_num"
fi
if [ -z "${DBUS_SESSION_BUS_ADDRESS:-}" ] && [ -n "${XDG_RUNTIME_DIR:-}" ] \
    && [ -S "$XDG_RUNTIME_DIR/bus" ]; then
    export DBUS_SESSION_BUS_ADDRESS="unix:path=$XDG_RUNTIME_DIR/bus"
fi
if [ -z "${DISPLAY:-}" ]; then
    export DISPLAY="${MRS_GUI_DISPLAY:-:0}"
fi
if [ -z "${XAUTHORITY:-}" ]; then
    for candidate in "${XDG_RUNTIME_DIR:-}/gdm/Xauthority" "$HOME/.Xauthority"; do
        if [ -f "$candidate" ]; then
            export XAUTHORITY="$candidate"
            break
        fi
    done
fi

log_dir="$HOME/.cache/openflex_gui"
mkdir -p "$log_dir"
log_file="$log_dir/launch-$(date +%Y%m%d-%H%M%S).log"

# A previous click may have opened the window on another workspace or behind
# the terminal.  Activate it instead of starting another process.
if command -v xdotool >/dev/null 2>&1; then
    window_id="$(xdotool search --name "MRS_Robot VR 全身控制上位机" 2>/dev/null | head -1 || true)"
    if [ -n "$window_id" ]; then
        xdotool windowactivate "$window_id" 2>/dev/null \
            || xdotool windowmap "$window_id" 2>/dev/null \
            || true
        echo "MRS console window activated (id=$window_id)" >&2
        exit 0
    fi
fi

install_dir="$HOME/openflex_all/openflex_ws/install/setup.bash"
if [ ! -f "$install_dir" ]; then
    echo "未找到 openflex_ws/install/setup.bash: $install_dir" | tee -a "$log_file" >&2
    exit 1
fi

# ROS setup scripts reference optional variables and abort under nounset.
set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash || exit 1
# shellcheck disable=SC1091
source "$install_dir" || exit 1
set -u

echo "Starting MRS console; log: $log_file" >&2
exec ros2 run openflex_gui openflex_gui >"$log_file" 2>&1
