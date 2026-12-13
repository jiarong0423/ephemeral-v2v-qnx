#!/usr/bin/env bash
# j24_round4_host_rehearsal.sh [workdir] - host rehearsal of the round-4 rows with the host cc (J24C_REHEARSAL=1), no QNX, no QEMU:
#   1. compile every J24C program for the host (includes kevdump and v2v-netbridge);
#   2. gate_kill_traced, 2 trials on the host emulation: the [PROCT] line must appear twice (the trace markers are no-ops here);
#   3. net_peer_stale, 4 trials: "v2v-j23b nettx" (car A, its own name space) and the harness (car B) talk over UDP on 127.0.0.1,
#      judged by tools/net_verify.py --host-rehearsal.
# Shows the code paths and the analyzer on real program output. Host timings mean nothing for QNX.
set -u
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
W="${1:-/tmp/j24_round4_reh}"
rm -rf "$W"; mkdir -p "$W/bin" "$W/a/ns" "$W/net/pair1"
if ! (cd "$ROOT/j24c" && J24C_REHEARSAL=1 J24C_BUILD_ROOT="$W/build" bash scripts/j24c_compile.sh reh > "$W/compile.out" 2>&1); then
  tail -n 20 "$W/compile.out"; tail -n 20 "$W/build/reh/compile.log" 2>/dev/null
  echo "ROUND4 HOST REHEARSAL FAIL (compile)"; exit 1
fi
for f in "$W"/build/reh/*-aarch64; do n="$(basename "$f")"; cp "$f" "$W/bin/${n%-aarch64}"; done
J23B_MODE=host "$W/bin/test_j23b_proc" "$W/bin" "$W/tr" --tag reh --trials 2 --only gate_kill_traced > "$W/traced.out" 2>&1
TP="$(grep -c '^\[PROCT\] gate_kill_traced' "$W/traced.out")"
grep '^\[PROCT\]' "$W/traced.out"
"$W/bin/v2v-j23b" provision "$W/a" > /dev/null
(cd "$W" && J23B_NS="$W/a/ns" J23B_TYPE=j23b_test_t "$W/bin/v2v-j23b" nettx --dir "$W/a" --bin "$W/bin/v2v-j23b" --bind-port 47001 \
   --x 8000 --max-s 180 --ident type > "$W/net/pair1/a.serial.log" 2>&1) &
AP=$!
sleep 1
J23B_MODE=host J24N_PEER_IP=127.0.0.1 J24N_PEER_PORT=47001 J24N_BIND_PORT=47002 J24N_DROP=0 J24N_DUP=0 J24N_REORDER=0 \
  "$W/bin/test_j23b_proc" "$W/bin" "$W/b" --tag reh --trials 4 --only net_peer_stale > "$W/net/pair1/b.serial.log" 2>&1
"$W/bin/v2v-netbridge" ctl --dst 127.0.0.1 --port 47001 --kind bye > /dev/null
wait "$AP"
grep -E 'NTX-(KILL|POST|STATS)' "$W/net/pair1/a.serial.log" | tail -n 9
python3 -I "$ROOT/tools/net_verify.py" "$W/net" --pairs 1 --trials 4 --host-rehearsal | tee "$W/net_verify.out"
NV="$(tail -n 1 "$W/net_verify.out" | awk '{print $3}')"
if [ "$TP" = 2 ] && [ "$NV" = PASS ]; then echo "ROUND4 HOST REHEARSAL PASS traced_proct=$TP net=$NV"; exit 0; fi
echo "ROUND4 HOST REHEARSAL FAIL traced_proct=$TP net=$NV (logs in $W)"; exit 1
