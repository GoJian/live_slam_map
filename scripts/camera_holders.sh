#!/usr/bin/env bash
# Print "pid name" for each process (other than $1, if given) that has a RealSense open: its USB
# device node or its video nodes (found through sysfs by Intel's vendor id 8086). Nothing printed:
# the camera is free (or none is connected). Only processes of this user are visible without root,
# which covers flight_recorder and the console.
set -u
skip="${1:-}"
nodes=()
for d in /sys/bus/usb/devices/*; do
  [ "$(cat "$d/idVendor" 2>/dev/null)" = 8086 ] || continue
  grep -qi realsense "$d/product" 2>/dev/null || continue
  nodes+=("$(printf '/dev/bus/usb/%03d/%03d' "$(cat "$d/busnum")" "$(cat "$d/devnum")")")
  for v in /sys/class/video4linux/video*; do
    case "$(readlink -f "$v/device")" in "$(readlink -f "$d")"/*) nodes+=("/dev/$(basename "$v")") ;; esac
  done
done
[ ${#nodes[@]} -gt 0 ] || exit 0
for pid in $(fuser "${nodes[@]}" 2>/dev/null | tr -s ' ' '\n' | grep -o '[0-9]*' | sort -un); do
  [ "$pid" = "$skip" ] && continue
  echo "$pid $(cat /proc/$pid/comm 2>/dev/null)"
done
