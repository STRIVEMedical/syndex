# Unity side of the Pi <-> Unity Bluetooth link

The Unity scripts are in the Unity project repo (`STRIVEMedical/Software`), on the branch based on
`Simulator` (`simulator-bluetooth-imu`), under `Assets/Scripts/Bluetooth/`:

| File | Role |
|------|------|
| `PiLinkProtocol.cs` | Parses the text lines below. Plain C#, no UnityEngine dependency. |
| `BluetoothRemoteReader.cs` | Opens the Pi's Outgoing COM port on a background thread and reconnects if the link drops. Raises `OnImuSample`, `OnPiError` and `OnConnectionChanged`, and sends `CMD <id>`. It still moves `armRoot` from `POS` and `x,y,z` lines. |
| `ImuPopupOverlay.cs` | UI Toolkit overlay with the link status, one live card per handle, and toast pop-ups. F8 toggles it. Has a mock-data mode for testing without the Pi. |
| `ImuOrientationVisualizer.cs` | Rotates a cube (or any Transform) with one handle's orientation. T tares (sets the current pose as zero). |
| `Editor/BluetoothImuSetupMenu.cs` | Adds the menu item **STRIVE > Bluetooth > Add IMU Link to Open Scene**. |

The Unity project must use Player > Api Compatibility Level = .NET Framework. The project already does.

## Protocol

Text lines ending in `\n`. Full details are in `base/include/unity_link.h`.

```
Pi -> Unity   IMU <handle> <seq> <roll> <pitch> <yaw> <w> <x> <y> <z>   degrees, then quaternion
Pi -> Unity   POS <x> <y> <z>
Pi -> Unity   ERR <message>          e.g. "ERR no handle data" every 2 s while no handle is sending
Unity -> Pi   CMD <id>
```

Quaternion frame: the BNO085 rotation vector (right-handed, Z up). Unity converts it with
`new Quaternion(-x, -z, -y, w)`.

## Test

Full steps are in `base/SETUP.md` section 5. In short:

1. On the Pi, run `syndex_imu_bridge --fake`.
2. On the laptop, run `python tools/bt_serial_test_client.py --port COM5` to check the link, then close it. Only one program can hold the COM port at a time.
3. In Unity, set `BluetoothRemoteReader.portName` to the same COM port and press Play.
