// Arduino setup()/loop() entry point for the handle firmware: initializes the IMU, trigger, IR
// LED, vibration motor and base link, then runs the main loop.
//
// For: Handle ESP32-S3

#include <Arduino.h>

#include "main.h"
#include "imu.h"

void setup() {
    Serial.begin(115200);
    delay(1000);

    if (!initIMU()) {
        Serial.println("BNO085 initialization failed");
        while (true) {
            delay(1000);
        }
    }
    Serial.println("BNO085 connected");

    // TODO: initialize trigger, IR LED, vibration motor and base link.
}

void loop() {
    updateIMU();

    static unsigned long lastPrint = 0;
    if (imuHasOrientation() && millis() - lastPrint >= 100) {
        lastPrint = millis();
        ImuOrientation angles = getIMUOrientation();
        Serial.printf("Roll: %.2f  Pitch: %.2f  Yaw: %.2f\n",
                      angles.roll, angles.pitch, angles.yaw);
    }

    // TODO: read remaining sensors, send state to the base, service the link and OTA.
}
