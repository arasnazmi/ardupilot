#!/bin/bash
#
# Board half of install-r5f-board.sh. Runs on the board as root, from the
# directory the host copied the files into. Idempotent.

set -euo pipefail

SRC=$(cd "$(dirname "$0")" && pwd)
UENV=/boot/uEnv.txt
OVERLAY_DIR=/boot/overlays

# Motor outputs (AP_HAL_ChibiOS_K3/RCOutput.h): EHRPWM0 A/B on header pins
# 29 and 8, EHRPWM1 A/B on pins 31 and 33. The EHRPWM0 overlay also turns
# MAIN_UART1 into an RX-only pin group, which is what iBus on pin 10 needs.
PWM_OVERLAYS="k3-am67a-t3-gem-o1-pwm-epwm0-gpio5-gpio14.dtbo k3-am67a-t3-gem-o1-pwm-epwm1-gpio6-gpio13.dtbo"

for o in $PWM_OVERLAYS; do
    if [ ! -f "$OVERLAY_DIR/$o" ]; then
        echo "missing overlay $OVERLAY_DIR/$o" >&2
        exit 1
    fi
done
if [ ! -f "$UENV" ]; then
    echo "missing $UENV" >&2
    exit 1
fi

# Every other k3-am67a-t3-gem-o1-pwm-* overlay is dropped: they mux the same
# PWM modules, or the same pads, another way. The rest are kept in order.
old=$(sed -n 's/^overlays=//p' "$UENV")
new=""
for o in $old; do
    case "$o" in
        k3-am67a-t3-gem-o1-pwm-*) ;;
        *) new="$new $o" ;;
    esac
done
new=$(echo $new $PWM_OVERLAYS)

if [ "$new" != "$old" ]; then
    backup="$UENV.bak-$(date +%Y%m%d-%H%M%S)"
    cp -p "$UENV" "$backup"
    if grep -q '^overlays=' "$UENV"; then
        sed -i "s|^overlays=.*|overlays=$new|" "$UENV"
    else
        echo "overlays=$new" >> "$UENV"
    fi
    echo "uEnv.txt backed up to $backup"
    echo "uEnv.txt overlays: $old"
    echo "                -> $new"
else
    echo "uEnv.txt overlays already set: $new"
fi

install -D -m 0644 "$SRC/r5f-spi-release.service" /etc/systemd/system/r5f-spi-release.service
install -D -m 0644 "$SRC/r5f-pwm-clocks.service" /etc/systemd/system/r5f-pwm-clocks.service
install -D -m 0644 "$SRC/gem-storaged.service" /etc/systemd/system/gem-storaged.service
install -D -m 0755 "$SRC/r5f-pwm-clocks.sh" /usr/local/sbin/r5f-pwm-clocks.sh
install -D -m 0644 "$SRC/gem_storaged.py" /home/gemstone/gem_storaged.py

# The R5F boot image, only when the host sent one. Linux boots
# j722s-mcu-r5f0_0-fw on the MCU R5F at every boot; it becomes a link to the
# ArduPilot ELF, and the stock image is diverted to .distrib the way
# t3-edgeai-firmware diverts the images it replaces, so that a package
# shipping the file later cannot overwrite the link.
FW_DIR=/lib/firmware
FW_LINK=$FW_DIR/j722s-mcu-r5f0_0-fw
if [ -f "$SRC/arducopter-r5f.elf" ]; then
    install -D -m 0644 "$SRC/arducopter-r5f.elf" "$FW_DIR/arducopter-r5f.elf"
    if ! dpkg-divert --list "$FW_LINK" | grep -q .; then
        dpkg-divert --local --rename --divert "$FW_LINK.distrib" --add "$FW_LINK"
    fi
    ln -sfn arducopter-r5f.elf "$FW_LINK"
    echo "R5F boot image: $FW_LINK -> arducopter-r5f.elf (stock image: $FW_LINK.distrib)"
fi

systemctl daemon-reload
systemctl enable r5f-spi-release.service r5f-pwm-clocks.service gem-storaged.service

# ArduPilot running on Linux drives SPI0 too. r5f-spi-release.service
# conflicts with it, so whichever starts second stops the other.
for s in arducopter arduplane ardurover ardusub; do
    if systemctl is-enabled --quiet "$s.service" 2>/dev/null; then
        echo "WARNING: $s.service (ArduPilot on Linux) is enabled and conflicts with the R5F setup" >&2
    fi
done

sync
echo "installed: r5f-spi-release r5f-pwm-clocks gem-storaged (enabled, start at next boot)"
