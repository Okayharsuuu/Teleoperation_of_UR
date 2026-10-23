#include <Wire.h>
#include "SparkFun_BNO080_Arduino_Library.h"

BNO080 myIMU;

void setup() {
  Serial.begin(115200);
  delay(2000);  // give the serial monitor / host time to attach after reset

  Serial.println("BOOT: ESP32 starting up...");

  Wire.begin(21, 22);
  Wire.setClock(400000);

  Serial.println("BOOT: I2C initialized, attempting BNO085 begin()...");

  if (myIMU.begin() == false) {
    // Previously this was `while (1);` — a silent infinite hang with
    // zero serial output, which is indistinguishable from "nothing is
    // connected" on the host side. Now it announces the failure and
    // keeps announcing it, so a dead port is diagnosable.
    Serial.println("FATAL: BNO085 not detected on I2C bus (SDA=21, SCL=22).");
    Serial.println("FATAL: Check wiring, power (3.3V), and I2C address.");
    while (1) {
      Serial.println("FATAL: BNO085 init failed - halted.");
      delay(1000);
    }
  }

  Serial.println("BOOT: BNO085 initialized successfully.");
  myIMU.enableGameRotationVector(2);
  Serial.println("BOOT: Game rotation vector enabled. Streaming quaternion data now.");
}

unsigned long lastHeartbeat = 0;
unsigned long lastRecoveryAttempt = 0;
int consecutiveStalls = 0;

void reinitImu() {
  Serial.println("RECOVER: Attempting BNO085 re-initialization...");
  Wire.begin(21, 22);
  Wire.setClock(400000);
  if (myIMU.begin()) {
    myIMU.enableGameRotationVector(2);
    Serial.println("RECOVER: BNO085 re-initialized successfully.");
  } else {
    Serial.println("RECOVER: Re-initialization FAILED - check wiring/pull-ups/power.");
  }
}

void loop() {
  if (myIMU.dataAvailable() == true) {
    float qW = myIMU.getQuatReal();
    float qX = myIMU.getQuatI();
    float qY = myIMU.getQuatJ();
    float qZ = myIMU.getQuatK();

    Serial.print(qW, 4);   Serial.print(",");
    Serial.print(qX, 4);   Serial.print(",");
    Serial.print(qY, 4);   Serial.print(",");
    Serial.println(qZ, 4);

    lastHeartbeat = millis();
    consecutiveStalls = 0;  // data is flowing again, reset the stall counter
  }

  // If BNO085 init succeeded but dataAvailable() never fires (e.g. I2C bus
  // glitch, sensor brownout), first try just re-enabling the feature report
  // (cheap, no bus re-init). If that keeps failing across multiple stalls,
  // escalate to a full re-init of the I2C bus and sensor.
  if (millis() - lastHeartbeat > 3000) {
    Serial.println("WARN: No IMU data received in last 3s (myIMU.dataAvailable() not firing).");
    lastHeartbeat = millis();
    consecutiveStalls++;

    if (millis() - lastRecoveryAttempt > 3000) {
      lastRecoveryAttempt = millis();
      if (consecutiveStalls < 3) {
        Serial.println("RECOVER: Re-enabling game rotation vector report...");
        myIMU.enableGameRotationVector(2);
      } else {
        reinitImu();
        consecutiveStalls = 0;
      }
    }
  }
}
