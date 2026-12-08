#!/usr/bin/env bash
# setup_device.sh -- load sisusbvga and make /dev/sisusbvga* usable.
set -euo pipefail

# Free the device from the desktop service.
systemctl --user stop sisusb-output.service 2>/dev/null || true

if ! lsmod | grep -q '^sisusbvga '; then
    sudo modprobe sisusbvga
fi

# No device node: reset the bridge.
if ! compgen -G '/dev/sisusbvga*' >/dev/null; then
    echo "resetting 0711:0900"
    sudo usbreset 0711:0900
    sleep 1
fi

sudo chgrp video /dev/sisusbvga* 2>/dev/null || true
sudo chmod 0660 /dev/sisusbvga* 2>/dev/null || true
ls -l /dev/sisusbvga*
