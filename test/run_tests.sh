#!/usr/bin/env bash
# Host-side tests: the gesture/PTP logic and the report descriptor run on a PC, no hardware needed.
# Usage: ./run_tests.sh      (needs gcc; the descriptor check also needs `pip install hid-tools`)
set -euo pipefail
cd "$(dirname "$0")"
CC=${CC:-gcc}
FLAGS="-std=gnu11 -Wall -Wextra -Wno-unused-parameter -Wno-unused-function -Wno-misleading-indentation -Istub -I../include"
fail=0
check() { # check "<description>" "<grep pattern>" "<file>"
    if grep -q -- "$2" "$3"; then echo "  ok   $1"; else echo "  FAIL $1"; fail=1; fi
}

echo "== gesture logic, PTP frames (frames on every second-finger packet: off)"
$CC $FLAGS -DAGMFRAMES=0 -o harness0 harness.c
./harness0 > out0.txt
check "init sequence: mode 0xC5, then advanced gesture mode" "INIT rc=0 mode=0xC5 agm_arg=0x03 reporting=1" out0.txt
check "tap gives a left click" "tap -> left click" out0.txt
check "two-finger tap gives a right click" "two-finger tap -> right click" out0.txt
check "no mouse events in PTP mode" "mouse events while in PTP mode: cursor=(0,0) wheel=0" out0.txt
check "no premature lift of the second contact" "premature lifts of contact 1: 0" out0.txt
check "flickering three-finger flag does not create a third contact" "frames with a third contact: 0 of" out0.txt
check "pad reset answer asks for a restart" "reinit_req=1 (must be 1)" out0.txt
check "reset bytes inside a packet do not" "reinit_req=0 (must be 0)" out0.txt
check "stalled pad is detected only after the silence" "stalled after 100 ms: 0, after 400 ms: 1" out0.txt
check "no false alarm without a finger on the pad" "finger up, silence 5 s: 0" out0.txt
check "restart succeeds" "restart ok=1" out0.txt
check "host is told that all fingers are up after a restart" "all contacts up after the restart: 1" out0.txt
check "restarts are rate limited" "due right after a restart: 0" out0.txt
check "packet loss is flagged" "queue overflow flagged: 1" out0.txt
check "no cursor jump after packet loss" "after the loss: 0 (must be 0)" out0.txt
check "contacts are paired by the best total distance" "point at 2090 -> id0 (must be 0), point at 2200 -> id1" out0.txt
check "second contact keeps its id when the first finger leaves" "id0 up  .*\[id1 DOWN" out0.txt
check "switching off: F5, sleep mode, held button released" "off: F5 sent=1, mode=0xCD, is_off=1, left button held before=1 after=0" out0.txt
check "switching off under a finger makes no tap click" "left clicks made by switching off under a finger: 0" out0.txt
check "switching on: mode, second finger, reporting" "on: mode=0xC5 agm_arg=0x03 reporting=1 running=1 is_off=0" out0.txt
check "the host sleeping does not change the user's choice" "host asleep: want_off=1, user enabled=1" out0.txt

echo "== gesture logic, PTP frames on every second-finger packet: on"
$CC $FLAGS -DAGMFRAMES=1 -o harness1 harness.c
./harness1 > out1.txt
check "still no premature lift" "premature lifts of contact 1: 0" out1.txt

echo "== build matrix (hardware build, -Werror)"
./check_build_matrix.sh || fail=1

echo "== report descriptor"
$CC $FLAGS -o ptp_test ptp_test.c
./ptp_test > outp.txt
check "feature report: 3 contacts, discrete pad" "max-count feature (2): 05 23" outp.txt
check "frame is 20 bytes" "frame (20 bytes)" outp.txt
if python3 -c "import hidtools" 2>/dev/null; then
    ./ptp_test hex > desc.hex
    python3 - <<'PY'
from hidtools.hid import ReportDescriptor
rd = ReportDescriptor.from_bytes(bytes.fromhex(open('desc.hex').read().strip()))
fields = list(rd.input_reports[1])
bad = [f for f in fields[:18]
       if not ((f.usage_page_name == "Digitizers" and f.usage_name in ("Confidence", "Tip Switch", "Contact Id", "Undefined"))
               or (f.usage_page_name == "Generic Desktop" and f.usage_name in ("X", "Y")))]
size = sum(f.size * f.count for f in fields)
assert not bad, "contact fields with a wrong usage page: %s" % bad
assert size == 152, size
print("  ok   descriptor parses, all three contacts use Digitizers usages, report is 19 bytes + id")
PY
else
    echo "  skip descriptor parse (pip install hid-tools)"
fi
rm -f out0.txt out1.txt outp.txt desc.hex harness0 harness1 ptp_test
[ $fail = 0 ] && echo "ALL TESTS PASSED" || { echo "TESTS FAILED"; exit 1; }
