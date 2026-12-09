#include <Wire.h>

// Set these to the GPIO numbers used by your wiring. Leave both at -1 to use
// the board's default I2C pins. The project notes currently have no pin
// assignment, so confirm the wiring before relying on the default.
#ifndef MPU6050_SDA_PIN
#define MPU6050_SDA_PIN 21
#endif

#ifndef MPU6050_SCL_PIN
#define MPU6050_SCL_PIN 22
#endif

namespace {
constexpr uint32_t kSerialBaud = 115200;
constexpr uint32_t kSamplePeriodMs = 20;
constexpr uint8_t kAddressCandidates[] = {0x68, 0x69};
constexpr uint8_t kRegisterWhoAmI = 0x75;
constexpr uint8_t kRegisterPowerManagement1 = 0x6B;
constexpr uint8_t kRegisterConfig = 0x1A;
constexpr uint8_t kRegisterSampleRateDivider = 0x19;
constexpr uint8_t kRegisterGyroConfig = 0x1B;
constexpr uint8_t kRegisterAccelConfig = 0x1C;
constexpr uint8_t kRegisterAccelOutput = 0x3B;
constexpr float kAccelCountsPerG = 16384.0f;
constexpr float kGyroCountsPerDegreePerSecond = 131.0f;
constexpr float kTemperatureCountsPerDegree = 340.0f;
constexpr float kTemperatureOffsetC = 36.53f;

uint8_t sensorAddress = 0;
uint32_t lastSampleMs = 0;

bool readRegister(uint8_t address, uint8_t registerAddress, uint8_t &value) {
  Wire.beginTransmission(address);
  Wire.write(registerAddress);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  if (Wire.requestFrom(address, static_cast<uint8_t>(1)) != 1) {
    return false;
  }

  value = Wire.read();
  return true;
}

bool writeRegister(uint8_t registerAddress, uint8_t value) {
  Wire.beginTransmission(sensorAddress);
  Wire.write(registerAddress);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool findSensor() {
  for (uint8_t address : kAddressCandidates) {
    uint8_t identity = 0;
    if (readRegister(address, kRegisterWhoAmI, identity) && identity == 0x68) {
      sensorAddress = address;
      return true;
    }
  }
  return false;
}

bool configureSensor() {
  // Use the internal clock, ±250 degrees/s gyro, ±2 g accelerometer and a
  // 100 Hz internal sample rate. The output loop below sends every other sample.
  return writeRegister(kRegisterPowerManagement1, 0x01) &&
         writeRegister(kRegisterConfig, 0x03) &&
         writeRegister(kRegisterSampleRateDivider, 0x09) &&
         writeRegister(kRegisterGyroConfig, 0x00) &&
         writeRegister(kRegisterAccelConfig, 0x00);
}

int16_t readSignedWord(const uint8_t *bytes, uint8_t offset) {
  return static_cast<int16_t>((static_cast<uint16_t>(bytes[offset]) << 8) |
                              bytes[offset + 1]);
}

void printSample() {
  uint8_t bytes[14];
  Wire.beginTransmission(sensorAddress);
  Wire.write(kRegisterAccelOutput);
  if (Wire.endTransmission(false) != 0 ||
      Wire.requestFrom(sensorAddress, static_cast<uint8_t>(sizeof(bytes))) !=
          sizeof(bytes)) {
    Serial.println("ERROR,MPU6050_READ_FAILED");
    return;
  }

  for (uint8_t index = 0; index < sizeof(bytes); ++index) {
    bytes[index] = Wire.read();
  }

  const int16_t accelX = readSignedWord(bytes, 0);
  const int16_t accelY = readSignedWord(bytes, 2);
  const int16_t accelZ = readSignedWord(bytes, 4);
  const int16_t temperature = readSignedWord(bytes, 6);
  const int16_t gyroX = readSignedWord(bytes, 8);
  const int16_t gyroY = readSignedWord(bytes, 10);
  const int16_t gyroZ = readSignedWord(bytes, 12);

  Serial.print("DATA,");
  Serial.print(millis());
  Serial.print(',');
  Serial.print(accelX / kAccelCountsPerG, 5);
  Serial.print(',');
  Serial.print(accelY / kAccelCountsPerG, 5);
  Serial.print(',');
  Serial.print(accelZ / kAccelCountsPerG, 5);
  Serial.print(',');
  Serial.print(gyroX / kGyroCountsPerDegreePerSecond, 3);
  Serial.print(',');
  Serial.print(gyroY / kGyroCountsPerDegreePerSecond, 3);
  Serial.print(',');
  Serial.print(gyroZ / kGyroCountsPerDegreePerSecond, 3);
  Serial.print(',');
  Serial.println(temperature / kTemperatureCountsPerDegree + kTemperatureOffsetC,
                 2);
}
}  // namespace

void setup() {
  Serial.begin(kSerialBaud);

#if MPU6050_SDA_PIN >= 0 && MPU6050_SCL_PIN >= 0
  Wire.begin(MPU6050_SDA_PIN, MPU6050_SCL_PIN);
#else
  Wire.begin();
#endif

  Wire.setClock(100000);

  if (!findSensor()) {
    Serial.println("ERROR,MPU6050_NOT_FOUND");
    return;
  }

  if (!configureSensor()) {
    Serial.println("ERROR,MPU6050_CONFIG_FAILED");
    sensorAddress = 0;
    return;
  }

  Serial.print("READY,MPU6050,0x");
  Serial.println(sensorAddress, HEX);
}

void loop() {
  if (sensorAddress == 0) {
    return;
  }

  const uint32_t now = millis();
  if (now - lastSampleMs >= kSamplePeriodMs) {
    lastSampleMs = now;
    printSample();
  }
}
