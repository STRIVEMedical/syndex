// Bench test for the full IMU path: BNO085 -> ESP32 handle (UART) -> Pi (UDP over SynDexAP)
// -> laptop (Bluetooth serial). Forwards every handle state packet as an "IMU ..." line on the
// Unity link (see unity_link.h) and prints a summary locally. While Bluetooth is connected but no
// handle is sending, it sends "ERR no handle data" every 2 s so the laptop can tell the two links
// apart.
//
// Usage: syndex_imu_bridge [--fake] [--port PATH] [--print-hz N]
//   --fake        no handle needed: generate smooth rotating orientations for handles 0 and 1 at
//                 50 Hz instead of listening on UDP (stage-1 test of the Bluetooth -> Unity leg)
//   --port PATH   serial device to use instead of /dev/rfcomm0 (e.g. a socat pty for local tests)
//   --print-hz N  console print rate per handle (default 2; 0 = silent). Data to Unity is always
//                 forwarded at full rate.
//
// Handle: flash the handle-imu-link-test env (or run tools/fake_handle.py).
// Pi: `sudo rfcomm watch hci0 1` must be running (see SETUP.md section 5).
//
// For: Base (Raspberry Pi 5)

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <thread>

#include "handle_link.h"
#include "unity_link.h"

using steady = std::chrono::steady_clock;

namespace
{

// Same quaternion -> degrees conversion as handle/src/imu.cpp and base/handle_link_test.cpp.
void toEulerDeg(const float q[4], float &roll, float &pitch, float &yaw)
{
    const double w = q[0], x = q[1], y = q[2], z = q[3];
    const double toDeg = 180.0 / 3.14159265358979323846;
    roll = static_cast<float>(std::atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y)) * toDeg);
    pitch = static_cast<float>(std::asin(std::clamp(2.0 * (w * y - z * x), -1.0, 1.0)) * toDeg);
    yaw = static_cast<float>(std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)) * toDeg);
}

// Euler (rad, ZYX: yaw then pitch then roll) -> quaternion w, x, y, z. Inverse of toEulerDeg.
void fromEulerRad(double roll, double pitch, double yaw, float q[4])
{
    const double cr = std::cos(roll * 0.5), sr = std::sin(roll * 0.5);
    const double cp = std::cos(pitch * 0.5), sp = std::sin(pitch * 0.5);
    const double cy = std::cos(yaw * 0.5), sy = std::sin(yaw * 0.5);
    q[0] = static_cast<float>(cr * cp * cy + sr * sp * sy);
    q[1] = static_cast<float>(sr * cp * cy - cr * sp * sy);
    q[2] = static_cast<float>(cr * sp * cy + sr * cp * sy);
    q[3] = static_cast<float>(cr * cp * sy - sr * sp * cy);
}

// Smooth, bounded motion that is easy to recognise in Unity: slow yaw spin, rocking roll/pitch.
// Handle 1 runs at a different speed/phase so the two cubes are clearly distinct.
void fakeOrientation(uint8_t id, double t, float q[4])
{
    const double k = (id == 0) ? 1.0 : -0.7;
    const double phase = id * 1.3;
    const double deg = 3.14159265358979323846 / 180.0;
    double roll = 30.0 * deg * std::sin(0.9 * t + phase);
    double pitch = 20.0 * deg * std::sin(0.6 * t + 2.0 * phase);
    double yaw = k * 0.5 * t; // rad, wraps naturally through atan2
    fromEulerRad(roll, pitch, yaw, q);
}

void onDisconnect() { std::printf("Bluetooth: laptop disconnected\n"); }
void onCommand(int id) { std::printf("Bluetooth: got CMD %d from Unity\n", id); }

void usage(const char *argv0)
{
    std::fprintf(stderr, "usage: %s [--fake] [--port PATH] [--print-hz N]\n", argv0);
}

} // namespace

int main(int argc, char **argv)
{
    bool fake = false;
    double printHz = 2.0;
    const char *port = "/dev/rfcomm0";

    for (int i = 1; i < argc; ++i)
    {
        if (std::strcmp(argv[i], "--fake") == 0)
            fake = true;
        else if (std::strcmp(argv[i], "--port") == 0 && i + 1 < argc)
            port = argv[++i];
        else if (std::strcmp(argv[i], "--print-hz") == 0 && i + 1 < argc)
            printHz = std::atof(argv[++i]);
        else
        {
            usage(argv[0]);
            return 2;
        }
    }

    unityLinkSetPort(port);
    unityLinkOnDisconnect(onDisconnect);
    unityLinkOnCommand(onCommand);

    if (fake)
        std::printf("FAKE mode: generating IMU data for %u handles at 50 Hz, forwarding to %s\n",
                    NUM_HANDLES, port);
    else
    {
        if (!handle_link_init())
            return 1;
        std::printf("Listening for handles on UDP %u, forwarding to %s\n", BASE_PORT, port);
    }

    const auto printPeriod = printHz > 0 ? std::chrono::duration<double>(1.0 / printHz)
                                         : std::chrono::duration<double>(0);
    steady::time_point lastPrint[NUM_HANDLES] = {};
    unsigned fakeSeq[NUM_HANDLES] = {};
    bool wasConnected = false;
    const auto start = steady::now();
    auto lastData = steady::now();
    auto lastWaitMsg = steady::now();
    auto nextFake = steady::now();

    for (;;)
    {
        if (fake)
            std::this_thread::sleep_until(nextFake);
        else
            handle_link_poll(20);

        // Pick up the Bluetooth link whenever the laptop connects (non-blocking).
        if (!unityLinkIsConnected())
            unityLinkBegin();
        if (unityLinkIsConnected() && !wasConnected)
            std::printf("Bluetooth: laptop connected\n");
        wasConnected = unityLinkIsConnected();

        for (uint8_t id = 0; id < NUM_HANDLES; ++id)
        {
            unsigned handleId, seq;
            float quat[4];

            if (fake)
            {
                if (steady::now() < nextFake)
                    continue;
                double t = std::chrono::duration<double>(steady::now() - start).count();
                fakeOrientation(id, t, quat);
                handleId = id;
                seq = fakeSeq[id]++ & 0xFFFF; // wraps like the real 16-bit seq
            }
            else
            {
                handleStatePayload st;
                if (!handle_link_get_state(id, st))
                    continue;
                // Copy out of the packed struct before using the values (avoids unaligned access).
                for (int i = 0; i < 4; ++i)
                    quat[i] = st.quat[i];
                handleId = st.meta.handleId;
                seq = st.meta.seq;
            }
            lastData = steady::now();

            float roll, pitch, yaw;
            toEulerDeg(quat, roll, pitch, yaw);
            unityLinkSendImu(handleId, seq, roll, pitch, yaw, quat);

            if (printHz > 0 && steady::now() - lastPrint[id] >= printPeriod)
            {
                lastPrint[id] = steady::now();
                std::printf("handle %u seq %u roll=%.1f pitch=%.1f yaw=%.1f  bt=%s\n", handleId, seq,
                            roll, pitch, yaw, unityLinkIsConnected() ? "up" : "down");
            }
        }
        if (fake && steady::now() >= nextFake)
            nextFake += std::chrono::milliseconds(20); // 50 Hz

        auto now = steady::now();
        if (now - lastData > std::chrono::seconds(2) && now - lastWaitMsg > std::chrono::seconds(2))
        {
            lastWaitMsg = now;
            unityLinkSendError("no handle data");
            std::printf("no handle data  bt=%s\n", unityLinkIsConnected() ? "up" : "down");
        }

        unityLinkPoll(); // read any CMD lines and detect a dropped laptop
        std::fflush(stdout);
    }
}
