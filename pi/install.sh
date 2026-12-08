#!/usr/bin/env bash
# Set up the flow bench app on a Raspberry Pi 4 or 5 (Raspberry Pi OS with desktop), in one go.
# In a terminal on the Pi:
#
#   curl -fsSL https://raw.githubusercontent.com/TheESTest/Flow_Bench/main/pi/install.sh | bash
#
# or, from a copy of the repository:   ~/flowbench/pi/install.sh
#
# It installs the packages the app needs (with apt: Raspberry Pi OS blocks system-wide pip) and
# esptool in ~/.venvs/esptool (SYSTEM > FLASH uses it), downloads the app to ~/flowbench or updates
# it, lets this user open the board's USB serial port, and puts a Flow Bench icon on the desktop and
# in the menu. Safe to run again. Run it as yourself, not with sudo: it asks for sudo where it needs
# it, and the app's files must belong to you or its updates can't replace them.
#
#   --autostart   also start the app whenever the Pi starts     (piped: ... | bash -s -- --autostart)
#
# Uploading test data also needs a GitHub token (README: Updates and data sharing). Nothing else does.

set -Eeuo pipefail

REPO_URL="https://github.com/TheESTest/Flow_Bench.git"
DEST="$HOME/flowbench"
VENV="$HOME/.venvs/esptool"
PACKAGES=(git python3-serial python3-yaml python3-matplotlib python3-tk python3-venv)

say() { printf '\n== %s\n' "$*"; }

# Everything runs inside main, so that bash has read the whole script before any of it runs: piped
# from curl, a command that reads its input would otherwise swallow the rest of the script.
main() {
    local autostart=0 arg
    for arg in "$@"; do
        case "$arg" in
            --autostart) autostart=1 ;;
            *) echo "Unknown option: $arg (the only option is --autostart)" >&2; exit 2 ;;
        esac
    done
    if [ "$(id -u)" -eq 0 ]; then
        echo "Run this as your normal user, not with sudo or as root: it asks for sudo itself." >&2
        exit 1
    fi
    trap 'echo; echo "Setup stopped before finishing (line $LINENO). Check the Pi is online, then run it again: it picks up where it left off." >&2' ERR

    local me
    me="$(id -un)"
    echo "Flow bench setup on $(tr -d '\0' 2>/dev/null </proc/device-tree/model || uname -m), for user $me"

    say "Installing the packages the app needs (a few minutes)"
    sudo apt-get update </dev/null
    sudo env DEBIAN_FRONTEND=noninteractive apt-get install -y "${PACKAGES[@]}" </dev/null

    say "Installing esptool, which flashes the board's firmware"
    if [ -x "$VENV/bin/esptool" ] || [ -x "$VENV/bin/esptool.py" ]; then
        echo "Already installed"
    else
        python3 -m venv "$VENV"
        "$VENV/bin/pip" install --quiet "esptool>=4.8" </dev/null
    fi

    say "Downloading the flow bench app to $DEST"
    if [ -d "$DEST/.git" ]; then
        git -C "$DEST" pull --ff-only </dev/null \
            || echo "Couldn't update it with git. That's fine: the app's SYSTEM screen installs its own updates."
    elif [ -e "$DEST" ]; then
        echo "$DEST already exists but isn't a copy of the flow bench repository. Rename it, then run this again." >&2
        exit 1
    else
        git clone "$REPO_URL" "$DEST" </dev/null
    fi

    say "Checking Python can load what the app uses"
    # The first import also builds matplotlib's font cache, so the app's first start isn't slow.
    python3 -c 'import serial, yaml, tkinter, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot' </dev/null
    echo "OK"

    local reboot=0
    say "Letting $me use the board's USB serial port"
    if id -nG "$me" | grep -qw dialout; then
        echo "Already allowed"
    else
        sudo usermod -aG dialout "$me"
        reboot=1
    fi

    say "Adding the Flow Bench icon to the desktop and the menu"
    local desktop launcher
    desktop="$(xdg-user-dir DESKTOP 2>/dev/null || true)"
    if [ -z "$desktop" ] || [ "$desktop" = "$HOME" ]; then
        desktop="$HOME/Desktop"
    fi
    mkdir -p "$desktop" "$HOME/.local/share/applications"
    # The repository's launcher, its icon path pointed at this user's home folder.
    launcher="$(sed "s#/home/flowbench#$HOME#g" "$DEST/pi/flowbench.desktop")"
    printf '%s\n' "$launcher" >"$desktop/flowbench.desktop"
    printf '%s\n' "$launcher" >"$HOME/.local/share/applications/flowbench.desktop"
    chmod +x "$desktop/flowbench.desktop" "$HOME/.local/share/applications/flowbench.desktop"
    echo "$desktop/flowbench.desktop"
    if [ "$autostart" = 1 ]; then
        mkdir -p "$HOME/.config/autostart"
        printf '%s\n' "$launcher" >"$HOME/.config/autostart/flowbench.desktop"
        echo "It also starts with the Pi: $HOME/.config/autostart/flowbench.desktop"
    fi

    local version
    version="$(sed -n 's/^__version__ = "\(.*\)"$/\1/p' "$DEST/pi/flowbench/__init__.py")"
    trap - ERR
    echo
    echo "Done: Flow Bench ${version:-app} is installed."
    if [ "$reboot" = 1 ]; then
        echo "Restart the Pi once, so the app can use the board's USB port:   sudo reboot"
        echo "Then double-click Flow Bench on the desktop."
    else
        echo "Double-click Flow Bench on the desktop to start it."
    fi
}

main "$@"
