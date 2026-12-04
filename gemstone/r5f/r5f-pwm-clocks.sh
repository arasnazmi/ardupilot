#!/bin/sh
#
# Opens the EHRPWM0/EHRPWM1 time-base clocks for the ArduPilot firmware on the
# MCU R5F.
#
# Linux enables a module's epwm_tbclk gate only while one of its own outputs
# is enabled, and the firmware will not start a PWM peripheral whose counter
# is not running (RCOutput::ensure_peripheral()). So output 0 of each module
# is enabled here at an idle 1000 us pulse, 50 Hz. Once the firmware starts
# the peripheral it owns the registers and restores them if they change.
#
# The pwmchip number depends on which PWM overlays are loaded, so the chips
# are found by their device address, not by number.

set -u

find_chip() {
    for c in /sys/class/pwm/pwmchip*; do
        [ -e "$c/device" ] || continue
        if [ "$(basename "$(readlink -f "$c/device")")" = "$1" ]; then
            echo "$c"
            return 0
        fi
    done
    return 1
}

status=0
for dev in 23000000.pwm 23010000.pwm; do
    # The chips appear when the PWM driver probes, which can be after this
    # unit starts.
    chip=""
    i=0
    while [ $i -lt 100 ]; do
        chip=$(find_chip "$dev") && break
        sleep 0.1
        i=$((i + 1))
    done
    if [ -z "$chip" ]; then
        echo "r5f-pwm-clocks: no pwmchip for $dev" >&2
        status=1
        continue
    fi

    [ -d "$chip/pwm0" ] || echo 0 > "$chip/export"
    i=0
    while [ ! -w "$chip/pwm0/period" ] && [ $i -lt 20 ]; do
        sleep 0.1
        i=$((i + 1))
    done

    if echo 20000000 > "$chip/pwm0/period" &&
        echo 1000000 > "$chip/pwm0/duty_cycle" &&
        echo 1 > "$chip/pwm0/enable"; then
        echo "r5f-pwm-clocks: $dev ($(basename "$chip")) enabled at idle"
    else
        echo "r5f-pwm-clocks: $dev ($(basename "$chip")) enable FAILED" >&2
        status=1
    fi
done
exit $status
