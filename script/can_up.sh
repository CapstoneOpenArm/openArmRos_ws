#!/usr/bin/env bash
# can_up.sh — OpenArm CAN bring-up + bus health test
#
# Usage: sudo ./scripts/can_up.sh [--classic]
#   default   : CAN-FD, 1 Mbps arbitration / 5 Mbps data (OpenArm config)
#   --classic : classic CAN @ 1 Mbps — fallback if motors are not FD-configured
#
# Per interface (can0, can1) this script:
#   1. down -> configure -> up, and verifies the link state
#   2. PAUSES so you can power the 24 V motor supply (tests need live motors)
#   3. listens passively for 2 s (any spontaneous traffic?)
#   4. ACK test: background candump + `cansend 123#DEADBEEF`
#        frame echoed back   => another node ACKed it  => bus alive  (PASS)
#        no echo + degraded  => nobody on the bus      => FAIL + triage hints
#   5. resets the interface if the test degraded its state
#
# CAN state cheat-sheet:  ERROR-ACTIVE = healthy | ERROR-WARNING = healing/struggling
#                         ERROR-PASSIVE = backed off (no ACKs) | BUS-OFF = dead, re-up needed

set -u

BITRATE=1000000
DBITRATE=5000000
FD_MODE=1
[[ "${1:-}" == "--classic" ]] && FD_MODE=0

TEST_ID="123"
TEST_PAYLOAD="DEADBEEF"
LISTEN_SECS=2

if [[ $EUID -ne 0 ]]; then echo "Run with sudo."; exit 1; fi
command -v candump >/dev/null 2>&1 || { echo "can-utils missing: sudo apt install can-utils"; exit 1; }

PASS_LIST=(); FAIL_LIST=(); SKIP_LIST=()

get_state() {
    ip -details link show "$1" 2>/dev/null | grep -oE 'state (ERROR-[A-Z]+|BUS-OFF)' | awk '{print $2}'
}

config_iface() {
    local i="$1"
    ip link set "$i" down 2>/dev/null || true
    if [[ $FD_MODE -eq 1 ]]; then
        ip link set "$i" type can bitrate "$BITRATE" dbitrate "$DBITRATE" fd on
    else
        ip link set "$i" type can bitrate "$BITRATE"
    fi
    ip link set up "$i"
}

# ---------------------------------------------------------------- 1. bring-up
MODE_DESC=$([[ $FD_MODE -eq 1 ]] && echo "CAN-FD ${BITRATE}/${DBITRATE}" || echo "classic CAN ${BITRATE}")
echo "=== CAN bring-up ($MODE_DESC) ==="

IFACES=()
for IFACE in can0 can1; do
    if ! ip link show "$IFACE" &>/dev/null; then
        echo ">> $IFACE: not present (skipping)"
        SKIP_LIST+=("$IFACE")
        continue
    fi
    echo ">> $IFACE: configuring"
    config_iface "$IFACE"
    STATE=$(get_state "$IFACE")
    MTU=$(ip link show "$IFACE" | grep -oE 'mtu [0-9]+' | awk '{print $2}')
    echo "   state=${STATE:-unknown} mtu=${MTU:-?}  (want ERROR-ACTIVE; mtu 72=FD, 16=classic)"
    IFACES+=("$IFACE")
done

[[ ${#IFACES[@]} -eq 0 ]] && { echo "No CAN interfaces found — is the USB adapter plugged in? (dmesg | grep -i -e pcan -e can)"; exit 1; }

# ------------------------------------------------------------ 2. power pause
echo
echo "=============================================================="
echo " Interfaces are up. NOW power on the 24 V motor supply."
echo "   * arm supported / clamped        * e-stop within reach"
echo " (Bus tests below need powered motors to ACK frames.)"
echo "=============================================================="
read -rp " Press Enter when the supply is ON... "

# ------------------------------------------------------- 3+4. per-iface tests
for IFACE in "${IFACES[@]}"; do
    echo
    echo "=== Testing $IFACE ==="

    # --- passive listen
    echo ">> Listening ${LISTEN_SECS}s for spontaneous traffic..."
    CAP_PASSIVE=$(mktemp)
    timeout "$LISTEN_SECS" candump "$IFACE" > "$CAP_PASSIVE" 2>/dev/null || true
    N_FRAMES=$(wc -l < "$CAP_PASSIVE")
    if [[ "$N_FRAMES" -gt 0 ]]; then
        echo "   $N_FRAMES frame(s) seen (bus already chatty):"
        head -5 "$CAP_PASSIVE" | sed 's/^/   /'
    else
        echo "   silent (normal for idle Damiao motors — they answer when queried)"
    fi
    rm -f "$CAP_PASSIVE"

    # --- ACK test (single-terminal: candump backgrounded with timeout)
    echo ">> ACK test: sending ${TEST_ID}#${TEST_PAYLOAD}"
    CAP_ACK=$(mktemp)
    timeout 2 candump "$IFACE" > "$CAP_ACK" 2>/dev/null &
    CDPID=$!
    sleep 0.3                          # let candump attach first
    cansend "$IFACE" "${TEST_ID}#${TEST_PAYLOAD}" 2>/dev/null || true
    wait "$CDPID" 2>/dev/null || true

    STATE=$(get_state "$IFACE")
    if tr -d ' ' < "$CAP_ACK" | grep -q "$TEST_PAYLOAD"; then
        ECHOED=1
    else
        ECHOED=0
    fi
    rm -f "$CAP_ACK"

    # --- verdict
    if [[ $ECHOED -eq 1 && "$STATE" == "ERROR-ACTIVE" ]]; then
        echo "   PASS — frame ACKed by another node; state ERROR-ACTIVE. Bus healthy."
        PASS_LIST+=("$IFACE")
    elif [[ $ECHOED -eq 1 ]]; then
        echo "   PASS (recovering) — frame ACKed, state=${STATE:-?}; resetting interface."
        config_iface "$IFACE"
        PASS_LIST+=("$IFACE")
    else
        echo "   FAIL — no ACK (state=${STATE:-?}). Nobody is listening on $IFACE."
        echo "   Triage, in order:"
        echo "     1. Motor LEDs on? (24 V supply actually live)"
        echo "     2. Breakout plugged into the OTHER DB9 port? (labels may not match canN)"
        echo "     3. Swap CANH <-> CANL at the breakout"
        echo "     4. Termination: power off, ~60 ohms across H-L (120 = one end missing)"
        echo "     5. Re-run with --classic in case motors aren't FD-configured"
        echo "     6. Check the OpenArm pre-shipment sheet for the exact bitrates"
        config_iface "$IFACE"   # reset error counters left by retransmissions
        FAIL_LIST+=("$IFACE")
    fi
done

# ------------------------------------------------------------------ summary
echo
echo "=== Summary ==="
[[ ${#PASS_LIST[@]} -gt 0 ]] && echo "  PASS : ${PASS_LIST[*]}"
[[ ${#FAIL_LIST[@]} -gt 0 ]] && echo "  FAIL : ${FAIL_LIST[*]}"
[[ ${#SKIP_LIST[@]} -gt 0 ]] && echo "  SKIP : ${SKIP_LIST[*]} (not present)"
echo
if [[ ${#PASS_LIST[@]} -gt 0 ]]; then
    echo "Next: talk to the motors —  lerobot-setup-can --mode=test --interfaces=$(IFS=,; echo "${PASS_LIST[*]}")"
fi
[[ ${#FAIL_LIST[@]} -gt 0 ]] && exit 1
exit 0
