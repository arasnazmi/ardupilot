#!/bin/bash
#
# Installs the Linux side of the ArduPilot firmware on the MCU R5F of a
# T3 Gemstone O1, from the host:
#
#   r5f-spi-release   unbinds MCU_MCSPI0 from Linux so the firmware reaches
#                     the IMU and barometer
#   r5f-pwm-clocks    opens the EHRPWM0/1 clocks the motor outputs run on
#   gem-storaged      persists the firmware's parameters to
#                     /home/gemstone/gem_storage.bin
#   uEnv.txt          the motor PWM overlays (the file is backed up first)
#
# With FIRMWARE set, also installs that ELF as /lib/firmware/arducopter-r5f.elf
# and makes it the image Linux boots on the MCU R5F; the stock image is kept
# as j722s-mcu-r5f0_0-fw.distrib. Without it the R5F boot image is untouched.
#
# Usage: [BOARD_PASS=...] [FIRMWARE=build/GemstoneO1R5F/bin/arducopter] \
#            gemstone/r5f/install-r5f-board.sh [user@host]
#
# Without BOARD_PASS, ssh and sudo ask interactively. Idempotent. Nothing
# takes effect until the board reboots.

set -euo pipefail

BOARD=${1:-gemstone@192.168.7.2}
DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
FILES=(r5f-spi-release.service r5f-pwm-clocks.service r5f-pwm-clocks.sh
       gem-storaged.service gem_storaged.py install-r5f-board-remote.sh)
REMOTE_DIR=/tmp/r5f-setup

if [ -n "${FIRMWARE:-}" ] && [ ! -f "$FIRMWARE" ]; then
    echo "FIRMWARE=$FIRMWARE: no such file" >&2
    exit 1
fi

if [ -n "${BOARD_PASS:-}" ]; then
    # sshpass -e reads SSHPASS, which keeps the password off the command line.
    export SSHPASS=$BOARD_PASS
    SSH=(sshpass -e ssh -o ConnectTimeout=10)
    SCP=(sshpass -e scp -o ConnectTimeout=10)
else
    SSH=(ssh -o ConnectTimeout=10)
    SCP=(scp -o ConnectTimeout=10)
fi

echo "[install-r5f] copying files to $BOARD"
"${SSH[@]}" "$BOARD" "rm -rf $REMOTE_DIR && mkdir -p $REMOTE_DIR"
(cd "$DIR" && "${SCP[@]}" "${FILES[@]}" "$BOARD:$REMOTE_DIR/")
if [ -n "${FIRMWARE:-}" ]; then
    "${SCP[@]}" "$FIRMWARE" "$BOARD:$REMOTE_DIR/arducopter-r5f.elf"
fi

echo "[install-r5f] installing"
if [ -n "${BOARD_PASS:-}" ]; then
    # The password reaches sudo on stdin; the script itself reads nothing.
    "${SSH[@]}" "$BOARD" "sudo -S -p '' bash $REMOTE_DIR/install-r5f-board-remote.sh" <<< "$BOARD_PASS"
else
    "${SSH[@]}" -t "$BOARD" "sudo bash $REMOTE_DIR/install-r5f-board-remote.sh"
fi
"${SSH[@]}" "$BOARD" "rm -rf $REMOTE_DIR"

cat <<'EOF'
[install-r5f] done.

Reboot the board (sudo reboot) for the overlays and services to take effect.
The reboot restarts the MCU R5F too, which then boots j722s-mcu-r5f0_0-fw:
ArduPilot, if FIRMWARE was given now or on an earlier run.
EOF
