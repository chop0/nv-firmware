#!/bin/sh
# Debug config's `target remote | ...`: flash with J-Link, leave the core halted, serve GDB on stdio with RTT in the Console.
# J-Link tools here because probe-rs 0.29 hung attaching to the RP2350 through this J-Link.
set -eu
cd "$(dirname "$0")/.."
export PATH="/usr/local/bin:/usr/bin:/bin:$PATH"  # GUI-launched IDEs don't get /usr/local/bin, where the J-Link tools live
exec 2>target/jlink-debug.log  # GDB hides our stderr; look here if the connection closes
dev="-device RP2350_M33_0 -if SWD -speed 4000"
elf=target/thumbv8m.main-none-eabihf/debug/nv-firmware
# Stale sessions from a killed IDE run would hold the probe.
pkill -f 'JLinkGDBServer.*-port 2331' 2>/dev/null || true
tmp=$(mktemp -d); trap 'rm -rf "$tmp"' EXIT
ln -s "$PWD/$elf" "$tmp/fw.elf"  # JLinkExe only accepts files ending in .elf
# Same recipe as nv-centre's jlink.sh: sane clocks for the flash loader, then flash and reset+halt.
printf "connect\nh\nw4 0x400e8000 0x00FABAA0\nw4 0x4001303C 1\nloadfile $tmp/fw.elf\nr\nh\nq\n" > "$tmp/flash.jlink"
JLinkExe $dev -autoconnect 1 -NoGui 1 -CommandFile "$tmp/flash.jlink" > "$tmp/flash.log" 2>&1 || true
grep -Eq "Flash download: Total|Contents already match" "$tmp/flash.log" || { cat "$tmp/flash.log" >&2; exit 1; }
# -singlerun: exit when GDB disconnects. RTT on 19022 so a stray JLinkRTTClient (19021) can't grab it.
JLinkGDBServer $dev -port 2331 -rtttelnetport 19022 -jlinkscriptfile .run/rtt.JLinkScript -nogui -noir -singlerun </dev/null >"$tmp/srv.log" 2>&1 &
srv=$!
i=0; until grep -q "Waiting for GDB connection" "$tmp/srv.log"; do i=$((i+1)); [ $i -gt 50 ] && { cat "$tmp/srv.log" >&2; kill $srv; exit 1; }; sleep 0.1; done
exec 3<&0  # sh gives background jobs /dev/null as stdin unless told otherwise
python3 .run/gdb-rtt-bridge.py 2331 19022 <&3 & bridge=$!
# GDB / the IDE only signal us, so take the J-Link session down with us.
trap 'kill $bridge $srv 2>/dev/null; rm -rf "$tmp"' EXIT INT TERM HUP
wait $bridge
