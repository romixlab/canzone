#!/usr/bin/env bash
# Board <-> board HIL runner (FEATURES.md Q5a): B129A (STLink) and B135B (J-Link) on one CAN bus.
#
#   hil/run-bus.sh [scenario ...]      scenarios: frames_129_to_135 frames_135_to_129 soak_129_to_135 soak_135_to_129 standby_quiet ack_missing
#                                      ids_129_to_135 ids_135_to_129 ids_129_to_135_filtered ids_135_to_129_filtered
#                                      ttcan (experiment, about 80 s, only when named: B135B is the time master)
#                                      tdc_129 tdc_135 (sweeps of the delay compensation, about 40 s each, only when named)
#                                      pause_129 pause_135 (waits of the other board with and without the transmit pause, only when named)
#                                      single_wire_129_to_135 single_wire_135_to_129 single_wire_contend (the second controllers
#                                      on one open-drain wire, only when named)
#
# `ttcan` alone leaves the relay of B135B as it is, all other scenarios connect its terminator first.
# Each scenario starts the receiving board first (it waits up to 30 s for its first frame) and starts the sender once the receiver logged RX READY.
# Probes are picked by name; override with B129_PROBE / B135_PROBE (`VID:PID:SERIAL` from `probe-rs list`).
# Pass = both sides exit 0. Logs go to hil/bus-logs/.
set -u
cd "$(dirname "$0")"
export PATH="$HOME/.cargo/bin:$PATH"

pick() { probe-rs list | grep -i -- "$1" | head -1 | sed -E 's/.*-- ([0-9A-Fa-f]{4}:[0-9A-Fa-f]{4}:[^ ]+).*/\1/'; }
B129_PROBE=${B129_PROBE:-$(pick 'stlink')}
B135_PROBE=${B135_PROBE:-$(pick 'j-link')}
[ -n "$B129_PROBE" ] || { echo "no STLink for B129A (probe-rs list)"; exit 2; }
[ -n "$B135_PROBE" ] || { echo "no J-Link for B135B (probe-rs list)"; exit 2; }
echo "B129A probe $B129_PROBE, B135B probe $B135_PROBE"

mkdir -p bus-logs
export CARGO_TARGET_THUMBV6M_NONE_EABI_RUNNER="probe-rs run --chip STM32G0B1CEUx --probe $B129_PROBE"
export CARGO_TARGET_THUMBV7EM_NONE_EABIHF_RUNNER="probe-rs run --chip STM32H725IGKx --probe $B135_PROBE"

# Build both first so flashing starts right after (the receiver's wait is counted from its own start).
(cd b129 && cargo test --test bus --test id_sweep_bus --test ttcan_bus --test tdc_bus --test tx_pause_bus --test single_wire_bus --no-run -q) || exit 2
(cd b135 && cargo test --test bus --test id_sweep_bus --test ttcan_bus --test tdc_bus --test tx_pause_bus --test single_wire_bus --no-run -q) || exit 2

# A board keeps running its last test after probe-rs exits (a sender retries unACKed frames forever), so reset
# both before every run: the other side must not see leftovers.
reset_boards() {
  probe-rs reset --chip STM32G0B1CEUx --probe "$B129_PROBE" >/dev/null 2>&1
  probe-rs reset --chip STM32H725IGKx --probe "$B135_PROBE" >/dev/null 2>&1
}

run() { # board test log, of the test binary $suite
  (cd "$1" && cargo test --test "${suite:-bus}" -q -- "$2") >"bus-logs/$3.log" 2>&1
}

# Ends the receiver with cargo and probe-rs, which would keep the probe. It runs in a process group of its own.
rx=
stop_receiver() {
  [ -n "$rx" ] || return 0
  kill -- "-$rx" 2>/dev/null
  wait "$rx" 2>/dev/null
  rx=
}
trap stop_receiver EXIT

# $1 scenario, $2 receiver board, $3 receiver test, $4 sender board, $5 sender test, $6 optional second sender
# test (the board is reset in between, the receiver keeps listening)
scenario() {
  echo "== $1"
  reset_boards
  rm -f "bus-logs/$1.rx.log" # RX READY of an earlier run would start the sender too early
  set -m # a process group for the receiver, see stop_receiver
  run "$2" "$3" "$1.rx" </dev/null & rx=$!
  set +m
  # The sender may only start once the receiver is flashed and listening, or it gives up before anyone ACKs.
  for _ in $(seq 120); do grep -q "RX READY" "bus-logs/$1.rx.log" 2>/dev/null && break; sleep 0.5; done
  grep -q "RX READY" "bus-logs/$1.rx.log" || { echo "FAIL $1: receiver never became ready"; stop_receiver; failed=1; return; }
  run "$4" "$5" "$1.tx"; tx=$?
  if [ -n "${6:-}" ]; then
    probe-rs reset --chip STM32G0B1CEUx --probe "$B129_PROBE" >/dev/null 2>&1
    run "$4" "$6" "$1.tx2"; tx2=$?; [ $tx -eq 0 ] && tx=$tx2
  fi
  wait $rx; rxs=$?; rx=
  if [ $tx -eq 0 ] && [ $rxs -eq 0 ]; then echo "PASS $1"; else echo "FAIL $1 (sender $tx, receiver $rxs), see hil/bus-logs/$1.*.log"; failed=1; fi
}

failed=0
reset_boards
# The relay latches, but set it explicitly: B129A has no terminator.
[ "$*" = ttcan ] || (cd b135 && cargo test --test bus -q -- terminate_on) >bus-logs/terminate_on.log 2>&1 || { echo "FAIL terminate_on"; exit 1; }

all="frames_129_to_135 frames_135_to_129 soak_129_to_135 soak_135_to_129 standby_quiet ack_missing ids_129_to_135 ids_135_to_129 ids_129_to_135_filtered ids_135_to_129_filtered"
for s in ${@:-$all}; do
  case $s in
    frames_129_to_135) scenario $s b135 receive_frames b129 send_frames ;;
    frames_135_to_129) scenario $s b129 receive_frames b135 send_frames ;;
    soak_129_to_135)   scenario $s b135 receive_soak b129 send_soak ;;
    soak_135_to_129)   scenario $s b129 receive_soak b135 send_soak ;;
    standby_quiet)     scenario $s b135 expect_silence b129 send_in_standby send_awake ;;
    ack_missing)       echo "== $s"; reset_boards; run b129 no_ack $s && echo "PASS $s" || { echo "FAIL $s, see hil/bus-logs/$s.log"; failed=1; } ;;
    ids_129_to_135)    suite=id_sweep_bus scenario $s b135 receive_every_id b129 send_ids ;;
    ids_135_to_129)    suite=id_sweep_bus scenario $s b129 receive_every_id b135 send_ids ;;
    ids_129_to_135_filtered) suite=id_sweep_bus scenario $s b135 receive_through_filters b129 send_ids ;;
    ids_135_to_129_filtered) suite=id_sweep_bus scenario $s b129 receive_through_filters b135 send_ids ;;
    ttcan)             suite=ttcan_bus scenario $s b129 follow b135 lead ;;
    tdc_129) for r in 2m 4m 8m; do suite=tdc_bus scenario ${s}_$r b135 listen_$r b129 sweep_$r; done ;;
    tdc_135) for r in 2m 4m 8m; do suite=tdc_bus scenario ${s}_$r b129 listen_$r b135 sweep_$r; done ;;
    pause_129) for p in without with; do suite=tx_pause_bus scenario ${s}_$p b135 wait b129 flood_${p}_pause; done ;;
    pause_135) for p in without with; do suite=tx_pause_bus scenario ${s}_$p b129 wait b135 flood_${p}_pause; done ;;
    single_wire_129_to_135) suite=single_wire_bus scenario $s b135 listen_known b129 send_known ;;
    single_wire_135_to_129) suite=single_wire_bus scenario $s b129 listen_known b135 send_known ;;
    single_wire_contend) suite=single_wire_bus scenario $s b135 contend_with_other b129 contend_with_other ;;
    *) echo "unknown scenario $s"; failed=1 ;;
  esac
done
exit $failed
