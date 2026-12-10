// Bluetooth Classic serial (SPP/RFCOMM) link to the Unity laptop; on Windows the Pi shows up as a
// COM port. Sends the newest handle position each cycle and receives commands from Unity.
//
// Protocol (simple text lines, '\n' terminated):
//   Pi -> Unity:  "POS x y z"      handle position
//   Pi -> Unity:  "IMU <handle> <seq> <roll> <pitch> <yaw> <w> <x> <y> <z>"
//                                  handle IMU orientation (degrees, then raw quaternion)
//   Unity -> Pi:  "CMD <id>"       command with an integer id
//   Pi -> Unity:  "ERR <message>"  error report (optional)
// The V1-style binary framing (serial_framing.h) is NOT used by this link yet; switch to it later
// if CRC protection is needed. Fallback if Bluetooth is too slow: the laptop joins the Pi's
// network with a USB WiFi adapter and this link runs over UDP instead.
//
// Pi setup: run base/scripts/bt_spp_setup.sh once, then `sudo rfcomm watch hci0 1` must be
// running so /dev/rfcomm0 appears once Unity connects (see SETUP.md section 5).
// Unity side: Assets/Scripts/Bluetooth/ in the Unity project (see unity/README.md).
//
// For: Base (Raspberry Pi 5)

#ifndef UNITY_LINK_H
#define UNITY_LINK_H

// Use a different serial device instead of /dev/rfcomm0 (e.g. a socat pty for local testing).
// Call before unityLinkBegin(); the string must stay valid for the program's lifetime.
void unityLinkSetPort(const char* path);

// Open the serial device (default /dev/rfcomm0; non-blocking, raw). Returns false if it does not
// exist yet.
bool unityLinkBegin();

// Wait until the serial device can be opened (the laptop has connected), or time out.
bool unityLinkWaitForConnection(int timeoutMs = 30000);

// Send the newest handle position. Returns false if not connected or the write failed.
// TODO: take the pose type once pose.h defines it.
bool unityLinkSendPose(float x, float y, float z);

// Send one handle's IMU orientation as an "IMU ..." line. quat is w, x, y, z.
bool unityLinkSendImu(unsigned handleId, unsigned seq, float roll, float pitch, float yaw,
                      const float quat[4]);

// Send "ERR <message>" to Unity.
bool unityLinkSendError(const char* message);

// Read incoming bytes, split into lines, and dispatch complete commands. Call every cycle.
void unityLinkPoll();

// Whether the laptop is currently connected.
bool unityLinkIsConnected();

// Register a callback that runs when a "CMD <id>" line arrives.
void unityLinkOnCommand(void (*callback)(int id));

// Register a callback that runs when the laptop disconnects.
void unityLinkOnDisconnect(void (*callback)());

#endif
