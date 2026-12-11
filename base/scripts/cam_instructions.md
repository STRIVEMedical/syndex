# Pi camera: live view on a Windows or Linux PC

How to see the OV9281 camera feed from the Pi on your PC, over an Ethernet cable.

> **Status:** tested on 2026-12-11 with a **Raspberry Pi 4** (`SyndexBasejohn`) and a **Linux** PC,
> using `cam_stream.sh` through the SSH tunnel (step 5B) and the low-lag viewer settings. The Windows
> steps and the direct-IP route (5A) haven't been run on hardware yet. Please fix this file if anything
> differs.

You need:
- The Pi with the camera(s) connected, powered over USB-C.
- An Ethernet cable from your PC to the Pi.
- A video player on your PC. **ffplay** has the least lag. It comes with FFmpeg: on Linux,
  `sudo apt install ffmpeg`; on Windows, `winget install Gyan.FFmpeg`. VLC
  ([videolan.org](https://www.videolan.org/)) also works with the settings in step 5.
- The Pi password for `strivemed` (ask the team).

**How many cameras?** A **Pi 4** has one camera connector, so you get one camera. A **Pi 5** has two
(CAM0 and CAM1). Check which board you have with `cat /proc/device-tree/model` once you're logged in.

## 1. Put your PC on the Pi's network

The Pi's Ethernet has a **fixed address: `192.168.137.15`**. Your PC's Ethernet port needs an address
on the same network. Use **`192.168.137.1`**, and never `.15`.

### Windows

Option 1, PowerShell **as admin**:

```powershell
Get-NetAdapter                                   # note the Ethernet adapter's Name, e.g. "Ethernet"
netsh interface ipv4 set address name="Ethernet" static 192.168.137.1 255.255.255.0
```

To undo it later: `netsh interface ipv4 set address name="Ethernet" dhcp`.

Option 2, Settings: **Network & internet ▸ Ethernet ▸ IP assignment ▸ Edit ▸ Manual ▸ IPv4 on**, IP
`192.168.137.1`, subnet mask `255.255.255.0`, leave the gateway empty.

(Sharing your Wi-Fi to the Ethernet port with Windows *Internet Connection Sharing* also gives the PC
`192.168.137.1`, and gives the Pi internet access too. Either way works.)

### Linux (NetworkManager)

```bash
nmcli device                                     # note the Ethernet device, e.g. eth0 or enp0s31f6
sudo nmcli con add type ethernet ifname <ETH> con-name syndex-pi \
     ipv4.method manual ipv4.addresses 192.168.137.1/24
sudo nmcli con up syndex-pi
```

If that Ethernet port already had another connection active, it switches over. To switch back, run
`nmcli con up <old-name>`.

### Check

```bash
ping 192.168.137.15
```

Replies mean you're connected. If you get none, wait a minute for the Pi to finish booting, then check the cable.

## 2. Log in to the Pi

Same on Windows (PowerShell) and Linux:

```bash
ssh strivemed@192.168.137.15
```

`ssh strivemed@SyndexBasejohn.local` also works once step 1 is done.

**Linux fallback** if IPv4 isn't working: the Pi always answers on its IPv6 link-local address. This
address is specific to the `SyndexBasejohn` board.

```bash
ssh strivemed@fe80::8aa2:9eff:fe78:7daf%<ETH>    # e.g. %enp0s31f6
```

## 3. Camera config (one time per SD card)

Check what's set now:

```bash
grep -nE 'camera_auto_detect|ov9281' /boot/firmware/config.txt
```

You should see the lines below. If you do, skip to step 4.

**Pi 4 (one camera):**
```
camera_auto_detect=0
dtoverlay=ov9281,arducam
```

**Pi 5 (two cameras):**
```
camera_auto_detect=0
dtoverlay=ov9281,arducam
dtoverlay=ov9281,cam0,arducam
```

The `arducam` option is required. Without it the camera is still *listed*, but it never sends
frames, and the player shows nothing.

If the lines are missing or different:

```bash
sudo nano /boot/firmware/config.txt
```

1. Set `camera_auto_detect=0`.
2. Put the `dtoverlay=ov9281…` line(s) under the **last** `[all]` line, at the bottom of the file.
3. Save and exit (Ctrl+O, Enter, Ctrl+X), then run `sudo reboot`, wait about 30 s and SSH in again.

## 4. Check that the camera really streams

```bash
rpicam-hello --list-cameras
timeout 20 rpicam-vid --camera 0 -t 2000 -n -o /tmp/test.h264; ls -l /tmp/test.h264
```

- The first command should list `0 : ov9281 [1280x800 10-bit MONO]` (and a `1 :` on a Pi 5).
- The second should finish in about 2 s and produce a file of a few hundred KB. If it hangs for 20 s
  and no file appears, go back to step 3.

## 5. Watch the stream

The stream runs from [`cam_stream.sh`](cam_stream.sh) on the Pi. It is set up for low lag (60 fps, each
frame sent as soon as it's encoded), restarts after each viewer so you can close and reopen the player,
and replaces any old stream still holding the port.

**Get the script onto the Pi** (once). Either `git pull` in the repo on the Pi, or copy it from your PC
(run this from the repo folder, on Windows or Linux):

```bash
scp base/scripts/cam_stream.sh strivemed@192.168.137.15:~/
ssh strivemed@192.168.137.15 "chmod +x ~/cam_stream.sh"
```

The commands below use `~/cam_stream.sh`. Use `~/syndex/base/scripts/cam_stream.sh` instead if you
pulled the repo.

### 5A. Direct (simplest)

On the Pi (Ctrl+C stops it):

```bash
~/cam_stream.sh
```

On the PC, open the stream with one of these players. Use `192.168.137.15` as the address.

### 5B. Through an SSH tunnel (works whenever SSH works)

This is the tested route. It also works over the Linux IPv6 fallback in step 2. Run it on the PC; it
starts the stream on the Pi and forwards it to your PC:

```bash
ssh -t -L 8888:localhost:8888 strivemed@192.168.137.15 "~/cam_stream.sh"
```

Leave it running and open the stream with one of these players. Use `127.0.0.1` as the address.
Keep `-t`: with it, Ctrl+C in this window also stops the stream on the Pi.

### Players (low lag)

Replace `ADDR` with `192.168.137.15` (5A) or `127.0.0.1` (5B).

**ffplay** (best, Windows or Linux):

```bash
ffplay -fflags nobuffer -flags low_delay -framedrop -probesize 32 -analyzeduration 0 -vf setpts=N/60 tcp://ADDR:8888
```

**VLC on Linux:**

```bash
vlc --network-caching=100 --h264-fps=60 --clock-jitter=0 tcp/h264://ADDR:8888
```

**VLC on Windows** (PowerShell):

```powershell
& "C:\Program Files\VideoLAN\VLC\vlc.exe" --network-caching=100 --h264-fps=60 --clock-jitter=0 tcp/h264://ADDR:8888
```

**mpv** (Linux): `mpv --profile=low-latency --untimed --no-cache tcp://ADDR:8888`

Don't open the stream in VLC with its default settings (**Media ▸ Open Network Stream**). VLC then
buffers 1 s and assumes 25 fps for a 60 fps stream, so frames pile up into seconds of lag.

The first picture takes about 2 s to appear, because the camera only starts when a player connects.
After that, the view should stay live. If you change `--fps` on the script, change the `60` in
`setpts=N/60` and `--h264-fps` to match.

### Second camera (Pi 5)

Run a second stream on another port, then open `ADDR:8889` in a second player:

```bash
~/cam_stream.sh --camera 1 --port 8889
```

For the tunnel, add `-L 8889:localhost:8889` to the `ssh` command.

### Why it's gray

The picture is grayscale by design: the OV9281 is a mono (black-and-white) sensor and has no color
information to show. Color would need different camera modules, such as the OV9782.

## Troubleshooting

| Symptom | Check |
|---|---|
| `ssh: … No route to host` or a timeout | Your PC isn't on `192.168.137.x` (step 1). Run `ipconfig` (Windows) or `ip -br addr` (Linux) and look at the Ethernet adapter. On Linux, try the IPv6 fallback in step 2. |
| `sudo` asks for a password | Use the `strivemed` password. Only the config edit and `reboot` need it. |
| Camera listed, but the test in step 4 hangs and `dmesg \| grep "stream on failed"` shows errors | `arducam` is missing from the `dtoverlay` line (step 3). Fix it and reboot. |
| `rpicam-hello --list-cameras` lists nothing | Check the ribbon cable's orientation and seating with the Pi powered **off**, then check the config in step 3. |
| Player opens but plays nothing / closes at once | Check that `cam_stream.sh` is still running on the Pi and that `:8888` is in the address. Wait about 2 s after reopening the player, while the stream restarts. |
| Picture lags by a second or more | You're using a player with default settings. Use one of the commands in "Players (low lag)". |
| `failed to bind listen socket` repeats on the Pi | Something else holds port 8888, such as an old `rpicam-vid` started by hand. Run `pkill rpicam-vid` on the Pi, then start `cam_stream.sh` again. |
| `Failed to open camera` / `device busy` | Another `rpicam-*` process is still holding the camera. Run `pkill rpicam-vid` on the Pi and try again. |
| A wall of `update.go` / Gtk / Qt warnings when starting VLC on Linux | Harmless noise from the snap package of VLC. Ignore it. |
