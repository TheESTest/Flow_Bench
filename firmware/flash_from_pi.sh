#!/usr/bin/env bash
# Flash the flow bench PCB from the Raspberry Pi — no PlatformIO needed.
#
#   ./flash_from_pi.sh                       the app image (a normal update: the bootloader stays)
#   ./flash_from_pi.sh --factory             the full image at 0x0: a blank or damaged board
#   ./flash_from_pi.sh [--factory] /dev/ttyUSB0
#
# Writes the images in release/ (tools/publish_release.py makes them). The app's SYSTEM > FLASH
# FIRMWARE does the same with the newest release from GitHub; this is for when the app can't.
set -euo pipefail
cd "$(dirname "$0")"

FACTORY=0
if [ "${1:-}" = "--factory" ]; then FACTORY=1; shift; fi

VENV="$HOME/.venvs/esptool"
if [ ! -x "$VENV/bin/esptool" ] && [ ! -x "$VENV/bin/esptool.py" ]; then
    echo "Installing esptool (one time)..."
    python3 -m venv "$VENV"
    "$VENV/bin/pip" install -q "esptool>=4.8"
fi
ESPTOOL="$VENV/bin/esptool"
[ -x "$ESPTOOL" ] || ESPTOOL="$VENV/bin/esptool.py"

PORT="${1:-}"
if [ -z "$PORT" ]; then
    # The PCB's CP2102N (10c4) first, then an Espressif native-USB board (303a).
    for want in 10c4 303a; do
        for dev in /dev/ttyUSB* /dev/ttyACM*; do
            [ -e "$dev" ] || continue
            vid=$(udevadm info -q property -n "$dev" | sed -n 's/^ID_VENDOR_ID=//p')
            if [ "$vid" = "$want" ]; then PORT="$dev"; break 2; fi
        done
    done
fi
if [ -z "$PORT" ]; then
    echo "No board found. Is the USB-C cable a data cable? (lsusb should list a CP2102N.)" >&2
    exit 1
fi

# Anything holding the port (the flow bench app, the probe, a serial monitor) would fight
# esptool for it, so stop exactly those processes for the flash.
if fuser -s "$PORT" 2>/dev/null; then
    echo "Stopping what's using $PORT; restart the flow bench app afterwards."
    fuser -k -TERM "$PORT" >/dev/null 2>&1 || true
    sleep 1
fi

if [ "$FACTORY" = 1 ]; then IMG=release/flowbench-fw-factory.bin; OFFSET=0x0
else IMG=release/flowbench-fw.bin; OFFSET=0x10000; fi
[ -f "$IMG" ] || { echo "Missing $IMG — git pull, or run tools/publish_release.py on the PC." >&2; exit 1; }

echo "Flashing $IMG at $OFFSET on $PORT ..."
"$ESPTOOL" --chip esp32s3 --port "$PORT" --baud 921600 --before default_reset --after hard_reset \
    write_flash --flash_mode keep --flash_freq keep --flash_size keep "$OFFSET" "$IMG"
echo "Done. The board restarts on its own."
