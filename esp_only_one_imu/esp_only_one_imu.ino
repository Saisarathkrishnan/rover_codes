#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <utility/imumaths.h>

#define BNO055_ADDR 0x28
TwoWire I2C_2 = TwoWire(1);
Adafruit_BNO055 bno(55, BNO055_ADDR, &I2C_2);

bool calibrated = false;

void setup() {
  Serial.begin(115200);
  delay(1000);

  I2C_2.begin(16, 17);  // SDA, SCL
  I2C_2.setClock(100000);

  if (!bno.begin()) {
    Serial.println("BNO055 not found on bus 2");
    while (1);
  }

  bno.setExtCrystalUse(true);
  bno.setMode(OPERATION_MODE_NDOF);

  Serial.println("Rotate IMU to calibrate...");
}

void loop() {
  uint8_t sys, gyro, accel, mag;

  // Calibration phase
  if (!calibrated) {
    bno.getCalibration(&sys, &gyro, &accel, &mag);

    Serial.print("Cal SYS:");
    Serial.print(sys);
    Serial.print(" G:");
    Serial.print(gyro);
    Serial.print(" A:");
    Serial.print(accel);
    Serial.print(" M:");
    Serial.println(mag);

    if (gyro == 3 && mag == 3) {
      adafruit_bno055_offsets_t offsets;
      bno.getSensorOffsets(offsets);
      bno.setSensorOffsets(offsets);

      Serial.println("Calibration saved ✔");
      calibrated = true;
    }

    delay(300);
    return;
  }

  // Read Euler angles (Yaw, Pitch, Roll)
  imu::Vector<3> euler = bno.getVector(Adafruit_BNO055::VECTOR_EULER);

  // Format for Python parser
  Serial.print("2_");              // Sensor ID '2'
  Serial.print(euler.x(), 2);       // Yaw
  Serial.print("_");
  Serial.print(euler.y(), 2);       // Pitch
  Serial.print("_");
  Serial.println(euler.z(), 2);     // Roll

  delay(10);  // 100 Hz
}
