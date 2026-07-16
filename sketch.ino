#include <Wire.h>

const int MPU_ADDR = 0x68; // MPU6050 I2C address
float biasX = 0, biasY = 0, biasZ = 0;

void calibrateSensor() {
  Serial.println("Calibrating... keep sensor still.");
  long sumX = 0, sumY = 0, sumZ = 0;
  const int samples = 200;

  for (int i = 0; i < samples; i++) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x3B);
    Wire.endTransmission(false);
    Wire.requestFrom(MPU_ADDR, 6);

    int16_t ax = Wire.read() << 8 | Wire.read();
    int16_t ay = Wire.read() << 8 | Wire.read();
    int16_t az = Wire.read() << 8 | Wire.read();

    sumX += ax;
    sumY += ay;
    sumZ += az;
    delay(5);
  }

  biasX = sumX / (float)samples / 16384.0;
  biasY = sumY / (float)samples / 16384.0;
  biasZ = (sumZ / (float)samples / 16384.0) - 1.0; // subtract expected 1g on Z

  Serial.println("Calibration done.");
  Serial.println("gX,gY,gZ,gZ_filtered,gyroX,pitch");
}
  bool selfTest() {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x75); // WHO_AM_I register
    Wire.endTransmission(false);
    Wire.requestFrom(MPU_ADDR, 1);

    if (Wire.available()) {
      byte whoAmI = Wire.read();
      Serial.print("Self-test WHO_AM_I: 0x");
      Serial.println(whoAmI, HEX);
      return (whoAmI == 0x68); // expected value per datasheet
    }
    return false;
  }
void setup() {
  Serial.begin(9600);
  Wire.begin();

  if (!selfTest()) {
  Serial.println("ERROR: Self-test failed. Sensor not responding correctly.");
  while (1);
  }
  Serial.println("Self-test passed.");

  // Wake the sensor up (it starts in sleep mode by default)
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B); // PWR_MGMT_1 register
  Wire.write(0x00); // clear sleep bit
  Wire.endTransmission();

  Serial.println("MPU6050 initialized.");
  calibrateSensor(); 
}
const int filterSize = 10;
float zBuffer[filterSize];
int filterIndex = 0;

float movingAverage(float newValue) {
  zBuffer[filterIndex] = newValue;
  filterIndex = (filterIndex + 1) % filterSize;

  float sum = 0;
  for (int i = 0; i < filterSize; i++) {
    sum += zBuffer[i];
  }
  return sum / filterSize;
}
void readGyro(float &gx, float &gy, float &gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x43); // GYRO_XOUT_H register
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 6);

  int16_t rawX = Wire.read() << 8 | Wire.read();
  int16_t rawY = Wire.read() << 8 | Wire.read();
  int16_t rawZ = Wire.read() << 8 | Wire.read();

  // Default sensitivity: 131 LSB per degree/sec
  gx = rawX / 131.0;
  gy = rawY / 131.0;
  gz = rawZ / 131.0;
}

float pitch = 0;
unsigned long lastTime = 0;

float complementaryFilter(float accelAngle, float gyroRate, float dt) {
  float alpha = 0.98; // trust gyro 98%, accel 2%
  return alpha * (pitch + gyroRate * dt) + (1 - alpha) * accelAngle;
}
unsigned long lastSampleTime = 0;
const unsigned long sampleInterval = 500; // ms
void loop() {
  unsigned long currentMillis = millis();
  if (currentMillis - lastSampleTime < sampleInterval) {
    return;
}
  lastSampleTime = currentMillis;
  // Point to the first accelerometer data register
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B); // ACCEL_XOUT_H
  byte error = Wire.endTransmission(false);

  if (error != 0) {
    Serial.println("ERROR: Lost communication with sensor.");
    delay(1000);
    return; // skip this loop iteration
  }

  // Read 6 bytes: X, Y, Z (high byte + low byte each)
  Wire.requestFrom(MPU_ADDR, 6);
  int16_t accelX = Wire.read() << 8 | Wire.read();
  int16_t accelY = Wire.read() << 8 | Wire.read();
  int16_t accelZ = Wire.read() << 8 | Wire.read();

  // Convert raw values to g-units (16384 = 1g at default sensitivity)
  float gX = (accelX / 16384.0) - biasX;
  float gY = (accelY / 16384.0) - biasY;
  float gZ = (accelZ / 16384.0) - biasZ;
  float gZ_filtered = movingAverage(gZ);

 

  float gyroX, gyroY, gyroZ;
  readGyro(gyroX, gyroY, gyroZ);

  unsigned long now = millis();
  float dt = (now - lastTime) / 1000.0;
  lastTime = now;

  float accelAngle = atan2(gY, gZ) * 180.0 / PI;
  pitch = complementaryFilter(accelAngle, gyroX, dt);

  Serial.print(gX, 3); Serial.print(",");
  Serial.print(gY, 3); Serial.print(",");
  Serial.print(gZ, 3); Serial.print(",");
  Serial.print(gZ_filtered, 3); Serial.print(",");
  Serial.print(gyroX, 3); Serial.print(",");
  Serial.println(pitch, 3);
  
}