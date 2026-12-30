#!/bin/bash
# Runs the whole firmware as a Linux program against a real broker, including a broker outage.
# Needs mosquitto and mosquitto-clients, and port 1883 free.
#   bash firmware/tests/system.sh build/zephyr/zephyr.exe
set -eu
exe=$1
conf=$(dirname "$0")/../../broker/mosquitto.conf
tmp=$(mktemp -d)
node= broker=
cleanup() {
	status=$?
	kill $node $broker 2>/dev/null || true
	[ $status -eq 0 ] || cat "$tmp/node.log"
	rm -rf "$tmp"
}
trap cleanup EXIT

start_broker() { mosquitto -c "$conf" 2>/dev/null & broker=$!; sleep 1; }
# expect <topic> <pattern> <seconds>: wait for one message and check it
expect() {
	msg=$(mosquitto_sub -t "$1" -C 1 -W "$3") || { echo "FAIL: nothing on $1"; exit 1; }
	echo "$1 $msg"
	echo "$msg" | grep -Eq "$2" || { echo "FAIL: expected $2"; exit 1; }
}

start_broker
"$exe" > "$tmp/node.log" 2>&1 & node=$!
expect sensors/gyro '"x":' 20
expect sensors/temperature '"temperature":' 5
expect sensors/status '"online":true' 5
expect sensors/motion '"seq":[0-9]+,"age_ms":[0-9]{1,3}}' 25   # a simulated jolt comes every 15 s

echo "broker outage"
kill $broker; wait $broker || true
sleep 20
kill -STOP $node      # hold the node until we are listening, or we could miss the message
start_broker
(sleep 2; kill -CONT $node) &
expect sensors/motion '"age_ms":[0-9]{4,}}' 20                 # kept during the outage, delivered late

echo "node dies"
kill -9 $node; wait $node 2>/dev/null || true; node=
sleep 2
expect sensors/status '"online":false' 5                       # sent by the broker, retained
echo OK
