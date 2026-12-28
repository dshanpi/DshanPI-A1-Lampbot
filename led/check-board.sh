#!/bin/bash
# Read-only Armbian preflight. Run as root to see open serial devices.
set -eu
cd "$(dirname "$0")"
dt=/sys/firmware/devicetree/base
read_dt() { tr '\0' '\n' < "$1"; }
echo "Model: $(read_dt "$dt/model")"
echo "Kernel: $(uname -r)"
read_dt "$dt/compatible" | grep -qx 'rockchip,rk3576' || exit 1
for node in uart4 spi2 spi2m1_csn0 spi2m1_pins; do
    path=$(read_dt "$dt/__symbols__/$node")
    echo "$node $path"
    test -d "$dt$path"
    if [ -f "$dt$path/status" ]; then read_dt "$dt$path/status"; fi
done
if [ -e /dev/ttyS4 ]; then
    command -v fuser >/dev/null
    if fuser -v /dev/ttyS4 || grep -Eq '(console|earlycon)=ttyS4' /proc/cmdline; then
        echo 'UART4 busy' >&2
        exit 1
    fi
fi
for d in /sys/bus/spi/devices/spi2.*; do
    [ -e "$d" ] || continue
    echo "$d"
    read_dt "$d/of_node/compatible" | grep -Fx 'dshanpi-a1,ws2812' || exit 1
done
grep -E '^(overlays|user_overlays|fdtfile)=' /boot/armbianEnv.txt || true
test -f /boot/armbianEnv.txt
test -e "/lib/modules/$(uname -r)/build/Makefile"
test "$(cat "/lib/modules/$(uname -r)/build/include/config/kernel.release")" = "$(uname -r)"
for tool in dtc make gcc python3 armbian-add-overlay; do command -v "$tool"; done
echo 'Preflight done. Verify board model, wiring and UART4 use before applying.'
