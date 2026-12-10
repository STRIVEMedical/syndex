# SynDex base: Raspberry Pi 5 setup

> **Status: skeleton.** Anything not yet verified on the real hardware is marked **TODO**. The goal
> is that any team member can rebuild the base from a blank SD card by following this file (firmware
> plan item 1.12). `setup.sh` in this folder will automate it step by step.

The base is a Raspberry Pi 5 running the C++ program in `base/` (built with CMake, not PlatformIO),
with two OV9281 global-shutter IR cameras on the CAM0 and CAM1 ports. It hosts its own WiFi access
point for the two handles only; the Unity laptop keeps its own WiFi and connects to the Pi over
Bluetooth serial (section 5).

## 1. OS version to flash

- Raspberry Pi OS, 64-bit, flashed with Raspberry Pi Imager. The Pi 5 needs Bookworm or newer.
- **TODO:** pin the exact image/version the team uses (and whether Desktop or Lite).
- **TODO:** hostname, username, SSH enabled, and how the Pi is reached before its own AP exists.

## 2. Camera overlays (`/boot/firmware/config.txt`)

Add the OV9281 overlay for each CSI port, then reboot:

```
dtoverlay=ov9281,cam0
dtoverlay=ov9281,cam1
```

- **TODO:** verify on hardware that these two lines are enough with our exact OV9281 modules, and
  whether `camera_auto_detect=0` is also needed.
- **TODO:** confirm cable type with electrical (the Pi 5 CSI connectors are 22-pin).
- **TODO:** if the modules expose a hardware sync/trigger pin, document how it is wired.
- Mechanical: the cameras sit 4 cm apart (center to center), facing straight up.

## 3. Packages to install

```
sudo apt update
sudo apt install -y cmake build-essential pkg-config libcamera-dev libopencv-dev
```

- `pkg-config` is needed so CMake can find libcamera.
- `rpicam-apps` (provides `rpicam-hello`) ships with Raspberry Pi OS. **TODO:** confirm on our image.
- **TODO:** record the OpenCV version that `libopencv-dev` installs on our image.

Build the base program (from the repo root):

```
cmake -S base -B base/build
cmake --build base/build
```

This produces `syndex_base` and `syndex_calibrate` in `base/build/`.

## 4. WiFi access point (handles only)

The Pi hosts its own network for the two handles so they never depend on venue WiFi. The Unity
laptop does not join it. It must be 2.4 GHz (the ESP32-S3 handles are 2.4 GHz only). Starting
point with NetworkManager (Bookworm):

```
sudo nmcli device wifi hotspot ifname wlan0 con-name SynDexAP ssid <SSID> band bg channel <CHANNEL> password <PASSWORD>
sudo nmcli connection modify SynDexAP ipv4.addresses <PI_ADDRESS>/24
sudo nmcli connection modify SynDexAP connection.autoconnect yes
```

- **TODO:** choose SSID, password, channel and the Pi's fixed address (handles connect to that
  fixed address), then verify these commands on the Pi 5.
- **TODO:** DHCP/addressing for the handles.
- **TODO:** developers join the Pi's access point to push handle OTA updates; end users never need to.

## 5. Bluetooth serial link to the laptop

The Unity laptop talks to the Pi over Bluetooth Classic serial (SPP/RFCOMM). On Windows the Pi
shows up as a COM port. The link carries plain text lines (`IMU ...`, `POS ...`, `ERR ...` from the
Pi, `CMD <id>` from Unity; full protocol in `base/include/unity_link.h`). The V1-style binary
framing + CRC is not used on this link yet.

Code: `base/src/unity_link.cpp` (Pi side) and, in the Unity repo (`Software`, Simulator-based
branch), `Assets/Scripts/Bluetooth/` (see `unity/README.md`).

### 5.1 One-time setup on the Pi

```
sudo base/scripts/bt_spp_setup.sh --service
```

This installs BlueZ if needed, runs `bluetoothd --compat`, registers the Serial Port service on
RFCOMM channel 1, makes the Pi discoverable as `SynDex-Base`, opens a 120 s pairing window, and
(with `--service`) enables `syndex-rfcomm.service`, which keeps `rfcomm watch hci0 1` running so
`/dev/rfcomm0` appears whenever the laptop connects. Without `--service`, run
`sudo rfcomm watch hci0 1` by hand before each test.

Your user must be in the `dialout` group to open `/dev/rfcomm0` (`sudo usermod -aG dialout $USER`,
then log out and in).

### 5.2 Pair the Windows laptop

1. While the script's pairing window is open: Settings > Bluetooth & devices > Add device >
   Bluetooth > `SynDex-Base`.
2. Settings > Bluetooth & devices > Devices > More Bluetooth settings > COM Ports. Note the
   **Outgoing** port for `SynDex-Base` (if there is none: Add... > Outgoing > SynDex-Base > Serial
   Port). Unity and the test client open this port; opening it is what makes Windows connect.
3. Only one program can hold the COM port: close the test client before starting Unity, and
   vice versa.

### 5.3 Test, in stages

Build first: `cmake -S base -B base/build && cmake --build base/build`.

1. **Link only, no handle:** on the Pi run `base/build/syndex_imu_bridge --fake` (two fake handles,
   50 Hz each). On the laptop run `python tools/bt_serial_test_client.py --port COM5 --cmd 1`
   (`pip install pyserial`): both handles should show ~50 Hz and the Pi should print `got CMD 1`.
   Then close the client and press Play in Unity (Simulator branch; see `unity/README.md`).
2. **Full IMU path:** flash the handle with the `handle-imu-link-test` env (joins `SynDexAP`), then
   on the Pi run `base/build/syndex_imu_bridge` (no `--fake`). No handle hardware? Run
   `python3 tools/fake_handle.py --id 0 --host <Pi IP>` from any machine on `SynDexAP` (or on the Pi
   itself with the default `--host 127.0.0.1`) to exercise the real UDP path.

While no handle is sending, the bridge sends `ERR no handle data` every 2 s, so Unity can tell
"Bluetooth up, handle down" apart from "Bluetooth down".

Local test without any Bluetooth (any Linux machine): `socat pty,raw,echo=0,link=/tmp/rfcomm0
pty,raw,echo=0,link=/tmp/laptop`, then `syndex_imu_bridge --port /tmp/rfcomm0` and
`bt_serial_test_client.py --port /tmp/laptop`.

- Fallback (note only, not built): if Bluetooth is too slow, the laptop joins the Pi's network
  with a USB WiFi adapter and the Unity link uses UDP instead.

## 6. Run the base program as a systemd service on boot

Skeleton unit (`/etc/systemd/system/syndex-base.service`):

```
[Unit]
Description=SynDex base program
After=network-online.target
Wants=network-online.target

[Service]
ExecStart=/opt/syndex/base/build/syndex_base
Restart=on-failure
RestartSec=2

[Install]
WantedBy=multi-user.target
```

Enable with `sudo systemctl daemon-reload && sudo systemctl enable --now syndex-base`.

- **TODO:** final install path, user, working directory.
- **TODO:** hardware watchdog (`WatchdogSec`), read-only/overlay root filesystem so pulling power
  does not corrupt the SD card (firmware plan items 17.3 and 17.7).

## 7. Verification

- `rpicam-hello --list-cameras` must list **2 cameras** (one per CSI port).
- `cmake --build base/build` finishes without errors.
- **TODO:** a handle can join the access point and reach the Pi's fixed address.
- **TODO:** the laptop pairs with the Pi and a COM port appears.
- **TODO:** measure Unity-link latency with the handle WiFi access point and Bluetooth both active
  (they share the Pi's radio).
- **TODO:** `syndex_base` starts on boot and is restarted after a crash.
