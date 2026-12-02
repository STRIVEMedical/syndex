#include <Arduino.h>
#include "imu.h"

#define BNO_RX_PIN 16  // ESP32 RX <- BNO085 "SDA"
#define BNO_TX_PIN 17  // ESP32 TX -> BNO085 "SCL"

static bool imuOk = false;

// Raw check: does the BNO085 send anything at all? In UART-SHTP mode it sends
// frames starting/ending with 0x7E right after power-up/reset.
static void probeUart(uint32_t baud) {
    HardwareSerial probe(2);
    probe.setRxBufferSize(1024);
    probe.begin(baud, SERIAL_8N1, BNO_RX_PIN, BNO_TX_PIN);
    unsigned long start = millis();
    int bytes = 0, first = -1;
    while (millis() - start < 1500) {
        while (probe.available()) {
            int b = probe.read();
            if (first < 0) first = b;
            bytes++;
        }
    }
    probe.end();
    Serial.printf("probe @%lu baud: %d bytes (first=0x%02X)\n", (unsigned long)baud, bytes, first < 0 ? 0 : first);
}

void setup() {
    Serial.begin(115200);
    delay(2000);
    Serial.println("starting");

    // idle RX level: sensor TX idles high when it is alive and in UART mode
    // Pull test: a floating (unconnected) pin follows the internal pull (up=1, down=0).
    // A pin driven by the sensor reads the same either way.
    const int pins[] = {BNO_RX_PIN, BNO_TX_PIN};
    for (int pin : pins) {
        pinMode(pin, INPUT_PULLUP);
        delay(20);
        int up = digitalRead(pin);
        pinMode(pin, INPUT_PULLDOWN);
        delay(20);
        int down = digitalRead(pin);
        Serial.printf("GPIO%d: pullup->%d pulldown->%d  => %s\n", pin, up, down,
                      (up == 1 && down == 0) ? "FLOATING (nothing driving it / not connected)"
                      : (up == 0 && down == 0) ? "held LOW (short to GND or sensor pulling low)"
                      : (up == 1 && down == 1) ? "held HIGH (driven or pulled up externally)"
                                               : "odd");
    }

    probeUart(3000000);  // UART-SHTP
    probeUart(115200);   // UART-RVC (PS0 high) streams 19-byte frames starting 0xAA 0xAA

    Serial.println("initIMU...");
    imuOk = initIMU();
    Serial.println(imuOk ? "BNO085 connected" : "BNO085 initialization failed");
}

void loop() {
    static unsigned long lastBeat = 0;
    if (millis() - lastBeat >= 1000) {
        lastBeat = millis();
        Serial.printf("alive, imu=%s\n", imuOk ? "ok" : "FAILED");
    }

    updateIMU();

    static unsigned long lastPrint = 0;
    if (imuHasOrientation() && millis() - lastPrint >= 100) {
        lastPrint = millis();
        ImuOrientation angles = getIMUOrientation();

        Serial.printf("Roll: %.2f  Pitch: %.2f  Yaw: %.2f\n",
                      angles.roll, angles.pitch, angles.yaw);
    }
}
