#!/usr/bin/env bash
# One-time Bluetooth Serial Port Profile (SPP) setup on the Pi base, so the Unity laptop can open
# the Pi as a COM port. See SETUP.md section 5.
#
# What it does:
#   1. installs bluez (rfcomm/sdptool) if missing
#   2. runs bluetoothd in --compat mode (sdptool needs the legacy SDP socket) and registers the
#      Serial Port service on RFCOMM channel 1 every time bluetoothd starts (systemd drop-in)
#   3. names the adapter, powers it on and makes it discoverable + pairable
#   4. opens a pairing window with a NoInputNoOutput agent: pair from Windows during it
#   5. trusts every paired device so it can reconnect without prompts
#   6. with --service: installs syndex-rfcomm.service, which keeps `rfcomm watch hci0 1` running
#
# Usage:  sudo base/scripts/bt_spp_setup.sh [--name SynDex-Base] [--pair-seconds 120] [--service]
#
# For: Base (Raspberry Pi 5, Raspberry Pi OS Bookworm)

set -euo pipefail

NAME="SynDex-Base"
PAIR_SECONDS=120
INSTALL_SERVICE=0

while [[ $# -gt 0 ]]; do
  case "$1" in
    --name) NAME="$2"; shift 2 ;;
    --pair-seconds) PAIR_SECONDS="$2"; shift 2 ;;
    --service) INSTALL_SERVICE=1; shift ;;
    -h|--help) sed -n '2,19p' "$0"; exit 0 ;;
    *) echo "unknown option: $1" >&2; exit 2 ;;
  esac
done

if [[ $EUID -ne 0 ]]; then
  echo "run with sudo" >&2
  exit 1
fi

echo "== 1/6 packages"
if ! command -v rfcomm >/dev/null || ! command -v sdptool >/dev/null; then
  apt-get update
  apt-get install -y bluez
fi

echo "== 2/6 bluetoothd --compat + SPP record on channel 1"
BLUETOOTHD=""
for p in /usr/libexec/bluetooth/bluetoothd /usr/lib/bluetooth/bluetoothd; do
  [[ -x "$p" ]] && BLUETOOTHD="$p" && break
done
if [[ -z "$BLUETOOTHD" ]]; then
  echo "bluetoothd not found" >&2
  exit 1
fi
mkdir -p /etc/systemd/system/bluetooth.service.d
cat > /etc/systemd/system/bluetooth.service.d/syndex-spp.conf <<EOF
# Added by syndex base/scripts/bt_spp_setup.sh
[Service]
ExecStart=
ExecStart=$BLUETOOTHD --compat
# Register the Serial Port service (RFCOMM channel 1) once bluetoothd is up.
ExecStartPost=/bin/sh -c 'sleep 1; chmod 777 /var/run/sdp; /usr/bin/sdptool add --channel=1 SP'
EOF
systemctl daemon-reload
systemctl restart bluetooth
sleep 2

if sdptool browse local 2>/dev/null | grep -q "Serial Port"; then
  echo "   Serial Port service registered"
else
  echo "   WARNING: Serial Port service not visible in 'sdptool browse local'" >&2
fi

echo "== 3/6 adapter: name '$NAME', powered, discoverable, pairable"
rfkill unblock bluetooth || true
bluetoothctl system-alias "$NAME" >/dev/null
bluetoothctl power on >/dev/null
bluetoothctl discoverable-timeout 0 >/dev/null
bluetoothctl discoverable on >/dev/null
bluetoothctl pairable on >/dev/null

echo "== 4/6 pairing window (${PAIR_SECONDS}s)"
echo "   On the Windows laptop: Settings > Bluetooth & devices > Add device > Bluetooth,"
echo "   pick '$NAME'. Accept any prompt on the laptop."
{
  echo "agent NoInputNoOutput"
  echo "default-agent"
  sleep "$PAIR_SECONDS"
  echo "quit"
} | bluetoothctl >/dev/null 2>&1 || true

echo "== 5/6 trusting paired devices"
PAIRED=$(bluetoothctl devices Paired 2>/dev/null || bluetoothctl paired-devices 2>/dev/null || true)
if [[ -z "$PAIRED" ]]; then
  echo "   no paired devices yet: re-run this script and pair during the window"
else
  while read -r _ mac rest; do
    [[ -n "$mac" ]] || continue
    bluetoothctl trust "$mac" >/dev/null && echo "   trusted $mac ($rest)"
  done <<< "$PAIRED"
fi

if [[ $INSTALL_SERVICE -eq 1 ]]; then
  echo "== 6/6 syndex-rfcomm.service (rfcomm watch hci0 1 on boot)"
  cat > /etc/systemd/system/syndex-rfcomm.service <<'EOF'
[Unit]
Description=SynDex Bluetooth serial listener (creates /dev/rfcomm0 when Unity connects)
After=bluetooth.service
Requires=bluetooth.service

[Service]
ExecStart=/usr/bin/rfcomm watch hci0 1
Restart=always
RestartSec=2

[Install]
WantedBy=multi-user.target
EOF
  systemctl daemon-reload
  systemctl enable --now syndex-rfcomm.service
  echo "   enabled: /dev/rfcomm0 appears whenever the laptop opens its COM port"
else
  echo "== 6/6 next step"
  echo "   Run: sudo rfcomm watch hci0 1     (or re-run this script with --service)"
fi

echo
echo "Done. On Windows: More Bluetooth settings > COM Ports: note the *Outgoing* port for"
echo "'$NAME' (add one with Add... > Outgoing if missing). Use it in Unity / bt_serial_test_client."
echo "Then on the Pi:  base/build/syndex_imu_bridge --fake   (your user must be in the dialout group)"
