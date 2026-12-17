#!/usr/bin/env bash
# Compile the hardware build of both source files (against stub headers) for several option combinations.
# The option defaults are read from ../Kconfig, so a new option is covered automatically.
set -uo pipefail
cd "$(dirname "$0")"
CC=${CC:-gcc}
COMMON="-DCONFIG_ZMK_USB=1 -std=gnu11 -Wall -Wextra -Werror -Wno-unused-parameter -DCONFIG_ZMK_LOG_LEVEL=4 -DCONFIG_USB_HID_DEVICE_COUNT=2 -DCONFIG_HID_INTERRUPT_EP_MPS=64 -Istub -I../include -fsyntax-only"
fail=0
try() { # try "<name>" [overrides...]
    local name="$1"; shift
    local flags; flags=$(python3 kconfig_defaults.py "$@")
    local out=""
    out+=$($CC $COMMON $flags ../src/input_touchpad_synaptics_ps2.c 2>&1)
    if ! echo " $flags " | grep -q "_PTP=1 "; then :; else out+=$($CC $COMMON $flags ../src/touchpad_ptp.c 2>&1); fi
    if [ -z "$out" ]; then echo "  ok   $name"; else echo "  FAIL $name"; echo "$out" | head -8; fail=1; fi
}
echo "== build matrix"
try "defaults"
try "PTP off" PTP=n
try "mouse scroll not natural, no axis lock" NATURAL_SCROLL=n SCROLL_AXIS_LOCK=n
try "no lift delay" LIFT_DELAY_PACKETS=0
try "longest lift delay" LIFT_DELAY_PACKETS=4
try "typing guard off" TYPING_GUARD_MS=0
try "frames on second-finger packets" PTP_FRAME_ON_AGM=y
try "log every packet" LOG_INTERVAL_MS=0
try "recovery off" RECOVERY=n
try "pad stays on while the host sleeps" OFF_WHILE_HOST_ASLEEP=n
try "off without sleep mode" SLEEP_WHEN_OFF=n
try "off holds the pad in reset" OFF_HOLDS_RESET=y
try "typing guard also in PTP mode" PTP_TYPING_GUARD=y
try "no synthetic third finger" PTP_THIRD_FINGER=n
try "other HID device name" PTP_HID_DEVICE=\"HID_2\"
try "PTP off, recovery off" PTP=n RECOVERY=n
exit $fail
