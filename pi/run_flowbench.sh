#!/bin/sh
# Start the flow bench app: what the desktop icon and autostart run.
#
# Does nothing if the app is already running, since two copies would split the ESP32's data
# between them. Anything the app prints (errors included) goes to ~/flowbench_app.log, because
# started from an icon there's no terminal to show it.
LOG="$HOME/flowbench_app.log"
if pgrep -f "python3 -m flowbench$" >/dev/null; then
    echo "$(date '+%F %T')  already running, not starting another" >>"$LOG"
    exit 0
fi
cd "$(dirname "$0")" || exit 1
echo "$(date '+%F %T')  starting" >>"$LOG"
exec python3 -m flowbench >>"$LOG" 2>&1
