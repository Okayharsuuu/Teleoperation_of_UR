// bno085_rotation_vectors.ino
//
// Compares the BNO085's two fused orientation outputs:
//
//   Rotation Vector       gyro + accel + magnetometer  (absolute heading)
//   Game Rotation Vector  gyro + accel only            (relative heading)
//
// Type 'r' or 'g' in the Serial Monitor to switch between them.
//
// Try this: hold the device still, then bring it near the robot arm,
// a laptop, or a steel table leg. In 'r' mode the yaw drifts toward the
// disturbance. In 'g' mode it stays put.
//
// That is why the final firmware uses the Game Rotation Vector.
//
// Note: the SparkFun BNO080 library stores both reports in the same
// getQuat*() fields, so only one report is enabled at a time.
//
// Output (115200 baud):  MODE  yaw  pitch  roll   (degrees)

#include <Wire.h>
#include "SparkFun_BNO080_Arduino_Library.h"

BNO080 imu;

const int REPORT_MS = 20;  // 50 Hz, easy to read by eye
char mode = 'g';

void selectMode(char m) {
  if (m == 'r') {
    imu.enableGameRotationVector(0);   // interval 0 turns a report off
    imu.enableRotationVector(REPORT_MS);
    Serial.println("--- Rotation Vector (with magnetometer) ---");
  } else {
    imu.enableRotationVector(0);
    imu.enableGameRotationVector(REPORT_MS);
    Serial.println("--- Game Rotation Vector (no magnetometer) ---");
  }
  mode = m;
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Wire.begin(21, 22);
  Wire.setClock(400000);

  if (!imu.begin()) {
    Serial.println("BNO085 not found. Run 01_i2c_scanner first.");
    while (1) delay(1000);
  }
  selectMode('g');
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'r' || c == 'g') selectMode(c);
  }

  if (!imu.dataAvailable()) return;

  float w = imu.getQuatReal();
  float x = imu.getQuatI();
  float y = imu.getQuatJ();
  float z = imu.getQuatK();

  // ZYX (yaw-pitch-roll) from a unit quaternion
  float yaw   = atan2(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z));
  float pitch = asin(constrain(2.0f * (w * y - z * x), -1.0f, 1.0f));
  float roll  = atan2(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y));

  Serial.print(mode == 'r' ? "RV  " : "GRV ");
  Serial.print(degrees(yaw), 1);   Serial.print("  ");
  Serial.print(degrees(pitch), 1); Serial.print("  ");
  Serial.println(degrees(roll), 1);
}
