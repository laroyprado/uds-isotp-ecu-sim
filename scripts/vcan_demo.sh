#!/usr/bin/env bash
# Runs ecu_sim and uds_cli against each other on a SocketCAN interface (default vcan0) and checks the
# answers. The interface must exist already:
#   sudo ip link add dev vcan0 type vcan && sudo ip link set up vcan0
# usage: scripts/vcan_demo.sh [build_dir] [interface]
set -euo pipefail
BUILD=${1:-build}
IF=${2:-vcan0}
LOGDIR=$(mktemp -d)

"$BUILD/ecu_sim" --bus "$IF" --duration 20 --dtc P0217=09 --log "$LOGDIR/ecu.candump" > "$LOGDIR/ecu.txt" &
ECU=$!
sleep 0.5
set +e
"$BUILD/uds_cli" --bus "$IF" --log "$LOGDIR/tester.candump" --script "$(dirname "$0")/../examples/demo-session.txt" > "$LOGDIR/cli.txt"
STATUS=$?
set -e
kill -INT "$ECU" 2>/dev/null || true
wait "$ECU" 2>/dev/null || true

cat "$LOGDIR/cli.txt"
fail=0
expect() {
    if grep -q -- "$1" "$LOGDIR/cli.txt"; then echo "ok    $2"; else echo "FAIL  $2"; fail=1; fi
}
expect '<- 62 F1 90 55 44 53' "identification read"
expect '<- 50 03 00 32 01 F4' "extended session"
expect '<- 67 02' "security access unlocked"
expect '1 x response pending' "slow write answered with response pending"
expect '<- 6E 02 00' "write accepted"
expect 'P0217-00  status 0x09' "DTC listed"
expect 'negative: requestOutOfRange' "unknown DID refused"
expect 'negative: serviceNotSupported' "unknown service refused"
expect '<- 51 01' "reset answered"
expect '<- 62 F1 86 01' "back in the default session after the reset"
[ "$STATUS" -eq 0 ] || { echo "FAIL  uds_cli exit status $STATUS"; fail=1; }
cp "$LOGDIR/tester.candump" "${VCAN_DEMO_LOG:-/dev/null}" 2>/dev/null || true
exit $fail
