// Diagnostic only: checks the BNO085 is alive over I2C (P1 must NOT be wired, power-cycle first).
// Wiring: BNO085 SDA -> GPIO16, SCL -> GPIO17, VIN -> 3V3, GND -> GND.
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_BNO08x.h>

#define SDA_PIN 16
#define SCL_PIN 17

Adafruit_BNO08x bno(-1);
bool ok = false;

void setup() {
    Serial.begin(115200);
    delay(2000);
    Serial.println("i2c probe starting");

    pinMode(SDA_PIN, INPUT);
    pinMode(SCL_PIN, INPUT);
    Serial.printf("idle SDA=%d SCL=%d (want 1 and 1)\n", digitalRead(SDA_PIN), digitalRead(SCL_PIN));

    Wire.begin(SDA_PIN, SCL_PIN);
    Wire.setTimeOut(20);
    for (uint8_t a = 1; a < 127; a++) {
        Wire.beginTransmission(a);
        if (Wire.endTransmission() == 0) Serial.printf("I2C device at 0x%02X\n", a);
    }
    Serial.println("scan done");

    ok = bno.begin_I2C(0x4A, &Wire) || bno.begin_I2C(0x4B, &Wire);
    Serial.println(ok ? "BNO085 found" : "BNO085 NOT found");
    if (ok) bno.enableReport(SH2_ROTATION_VECTOR, 10000);
}

void loop() {
    static unsigned long beat = 0;
    if (millis() - beat > 1000) { beat = millis(); Serial.printf("alive ok=%d\n", ok); }
    if (!ok) return;
    sh2_SensorValue_t v;
    while (bno.getSensorEvent(&v)) {
        if (v.sensorId == SH2_ROTATION_VECTOR) {
            auto& q = v.un.rotationVector;
            Serial.printf("quat w=%.3f x=%.3f y=%.3f z=%.3f\n", q.real, q.i, q.j, q.k);
        }
    }
}
