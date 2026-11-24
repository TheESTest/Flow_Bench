#!/bin/sh
# Start the flow bench app: what the desktop icon and autostart run.
#
# Starts no second copy if the app is already running, since two copies would split the ESP32's
# data between them; it says so in a small window instead, so a tap on the icon is never met with
# nothing. Anything the app prints (errors included) goes to ~/flowbench_app.log, because started
# from an icon there's no terminal to show it.
LOG="$HOME/flowbench_app.log"
if pgrep -f "python3 -m flowbench$" >/dev/null; then
    echo "$(date '+%F %T')  already running, not starting another" >>"$LOG"
    python3 -c 'import tkinter as tk; from tkinter import messagebox; r = tk.Tk(); r.withdraw(); messagebox.showinfo("Flow Bench", "Flow Bench is already running.\n\nTo restart it, close it first (the X at its top right, then OK), then open it again.")' >/dev/null 2>&1 &
    exit 0
fi
cd "$(dirname "$0")" || exit 1
echo "$(date '+%F %T')  starting" >>"$LOG"
exec python3 -m flowbench >>"$LOG" 2>&1
