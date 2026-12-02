#!/bin/sh
set -eu

container=microros-pi
device=$(docker inspect --format '{{range .HostConfig.Devices}}{{.PathOnHost}}{{end}}' "$container")
case "$device" in
    /dev/x3-microros|/dev/serial/by-path/*) ;;
    *) echo "Map microros-pi to the board's physical USB path first." >&2; exit 1 ;;
esac

for attempt in $(seq 1 20); do
    if [ -c "$device" ]; then
        if [ "$(docker inspect --format '{{.State.Running}}' "$container")" = true ]; then
            exit 0
        fi
        if docker start "$container"; then
            exit 0
        fi
    fi
    sleep 1
done
echo "MicroROS serial device or Agent unavailable." >&2
exit 1
