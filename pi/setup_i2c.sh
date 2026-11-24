#!/usr/bin/env bash
# Turn on the Pi's I2C pins for the ESP32's backup link: pins 3 (SDA) and 5 (SCL), /dev/i2c-1.
# The same on a Pi 4 and a Pi 5. Uses sudo to edit the boot config; reboot when it says so.
#
#   ~/flowbench/pi/setup_i2c.sh
#
# 400 kHz: at the default 100 kHz the link works too, but its 10 samples a second keep the bus
# about half busy; at 400 kHz, about 15 %. The ESP32 never stretches the clock, so the Pi 4's
# clock-stretching bug doesn't come into it.
set -euo pipefail

CFG=/boot/firmware/config.txt            # Raspberry Pi OS bookworm and later
[ -f "$CFG" ] || CFG=/boot/config.txt    # bullseye and earlier
changed=0

echo "This is a $(tr -d '\0' </proc/device-tree/model 2>/dev/null || echo 'Raspberry Pi'); boot config $CFG"

if ! grep -qE '^[[:space:]]*dtparam=i2c_arm=on' "$CFG"; then
    sudo raspi-config nonint do_i2c 0    # dtparam=i2c_arm=on, and the i2c-dev module at boot
    changed=1
fi

if ! grep -qE '^[[:space:]]*dtparam=i2c_arm_baudrate=' "$CFG"; then
    # Under [all], in case the file ends inside a [cm4]/[pi4]-style section.
    printf '\n[all]\n# Flow bench: the ESP32 backup link on pins 3 and 5\ndtparam=i2c_arm_baudrate=400000\n' \
        | sudo tee -a "$CFG" >/dev/null
    changed=1
fi

if ! id -nG "$USER" | grep -qw i2c; then
    sudo usermod -aG i2c "$USER"         # /dev/i2c-* without sudo (the app never runs as root)
    changed=1
fi

if [ "$changed" = 1 ]; then
    echo "Done. Reboot for it to take effect:  sudo reboot"
else
    echo "Already set up: $(grep -E '^[[:space:]]*dtparam=i2c_arm' "$CFG" | tr '\n' ' ')"
    ls -l /dev/i2c-1 2>/dev/null || echo "but /dev/i2c-1 is missing: reboot"
fi
