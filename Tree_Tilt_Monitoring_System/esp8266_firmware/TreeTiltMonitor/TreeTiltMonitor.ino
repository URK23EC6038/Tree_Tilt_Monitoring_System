/*
  Tree Tilt Monitoring System
  Board: NodeMCU 1.0 (ESP-12E Module)
  Sensors:
    MPU6050: SDA -> D2, SCL -> D1, VCC -> 3V3, GND -> GND
    PIR OUT -> D0, VCC -> suitable module supply, GND -> GND
  Serial output: DATA,pitch,roll,accelX,accelY,accelZ,pir
  Serial baud: 115200
*/
#include <Wire.h>
#include <math.h>

#define PIR_PIN D0
#define MPU_ADDR 0x68
#define SDA_PIN D2
#define SCL_PIN D1

float pitchDeg = 0, rollDeg = 0;
int16_t axRaw = 0, ayRaw = 0, azRaw = 0;

bool readMPU() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B); // ACCEL_XOUT_H
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)6) != 6) return false;
  axRaw = (int16_t)((Wire.read() << 8) | Wire.read());
  ayRaw = (int16_t)((Wire.read() << 8) | Wire.read());
  azRaw = (int16_t)((Wire.read() << 8) | Wire.read());
  return true;
}

void setup() {
  Serial.begin(115200);
  pinMode(PIR_PIN, INPUT);
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);
  delay(300);
  // Wake MPU6050 from sleep
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0x00);
  byte status = Wire.endTransmission();
  Serial.println("TREE_TILT_MONITOR_READY");
  if (status != 0) Serial.println("ERROR,MPU6050_NOT_FOUND");
}

void loop() {
  int pir = digitalRead(PIR_PIN);
  if (readMPU()) {
    // Approximate tilt angles from accelerometer. Angles may fluctuate during movement.
    float ax = (float)axRaw;
    float ay = (float)ayRaw;
    float az = (float)azRaw;
    pitchDeg = atan2(ax, sqrt(ay * ay + az * az)) * 180.0 / PI;
    rollDeg  = atan2(ay, sqrt(ax * ax + az * az)) * 180.0 / PI;
    Serial.print("DATA,");
    Serial.print(pitchDeg, 2); Serial.print(",");
    Serial.print(rollDeg, 2); Serial.print(",");
    Serial.print(axRaw); Serial.print(",");
    Serial.print(ayRaw); Serial.print(",");
    Serial.print(azRaw); Serial.print(",");
    Serial.println(pir);
  } else {
    Serial.println("ERROR,MPU_READ_FAILED");
  }
  delay(100);
}
