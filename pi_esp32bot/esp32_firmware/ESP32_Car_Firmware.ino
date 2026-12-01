#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

// ================= Serial Settings =================
#define SERIAL_BAUD 460800

// ================= L298N Pin Definitions =================
#define ENA 14   // Left Motor PWM
#define IN1 27   // Left Motor Dir A
#define IN2 26   // Left Motor Dir B

#define IN3 25   // Right Motor Dir A
#define IN4 33   // Right Motor Dir B
#define ENB 32   // Right Motor PWM

// ================= MPU6050 I2C Pins =================
#define I2C_SDA 21
#define I2C_SCL 22

// ================= PWM & Smooth Ramp Settings =================
const int PWM_FREQ = 20000;  // 20 kHz (quiet)
const int PWM_RES  = 8;      // 8-bit (0 - 255)
const int PWM_RAMP_STEP = 85; // Reaches full 255 in ~30 ms (fast response, no wheelie)
const unsigned long RAMP_INTERVAL_MS = 10;

// ================= Globals =================
Adafruit_MPU6050 mpu;
bool mpuReady = false;

float gxBias = 0.0f, gyBias = 0.0f, gzBias = 0.0f;
float axBias = 0.0f, ayBias = 0.0f, azBias = 0.0f;

int targetLeftPwm = 0, targetRightPwm = 0;
int currentLeftPwm = 0, currentRightPwm = 0;

bool serialDriveActive = false;
unsigned long lastSerialCmdMs = 0;
const unsigned long SERIAL_WATCHDOG_MS = 350;

unsigned long lastImuPubMs = 0;
const unsigned long IMU_INTERVAL_MS = 20;  // 50 Hz

unsigned long lastRampMs = 0;
char serialBuf[64];
uint8_t serialIdx = 0;

// ================= Motor Helpers =================
void applyChannel(int inA, int inB, int enPin, int pwm) {
  pwm = constrain(pwm, -255, 255);
  if (pwm > 0) {
    digitalWrite(inA, HIGH);
    digitalWrite(inB, LOW);
    ledcWrite(enPin, pwm);
  } else if (pwm < 0) {
    digitalWrite(inA, LOW);
    digitalWrite(inB, HIGH);
    ledcWrite(enPin, -pwm);
  } else {
    digitalWrite(inA, LOW);
    digitalWrite(inB, LOW);
    ledcWrite(enPin, 0);
  }
}

void stopMotorsImmediate() {
  serialDriveActive = false;
  targetLeftPwm = 0;
  targetRightPwm = 0;
  currentLeftPwm = 0;
  currentRightPwm = 0;
  applyChannel(IN1, IN2, ENA, 0);
  applyChannel(IN3, IN4, ENB, 0);
}

int stepToward(int cur, int tgt, int maxStep) {
  if (tgt == 0 && abs(cur) <= maxStep * 2) return 0; // Crisp stop
  if (cur < tgt) return min(cur + maxStep, tgt);
  if (cur > tgt) return max(cur - maxStep, tgt);
  return cur;
}

// ================= MPU6050 Calibration (180 deg roll mount) =================
void calibrateMPU(int samples = 400) {
  if (!mpuReady) return;
  stopMotorsImmediate();
  Serial.println("# CAL_START keep robot still...");

  double sumGx = 0, sumGy = 0, sumGz = 0;
  double sumAx = 0, sumAy = 0, sumAz = 0;
  sensors_event_t a, g, temp;

  for (int i = 0; i < samples; i++) {
    mpu.getEvent(&a, &g, &temp);
    // 180 deg roll around X-axis (upside-down mount: Y -> -Y, Z -> -Z)
    sumGx += g.gyro.x;
    sumGy += -g.gyro.y;
    sumGz += -g.gyro.z;
    sumAx += a.acceleration.x;
    sumAy += -a.acceleration.y;
    sumAz += -a.acceleration.z;
    delay(3);
  }

  gxBias = (float)(sumGx / samples);
  gyBias = (float)(sumGy / samples);
  gzBias = (float)(sumGz / samples);
  axBias = (float)(sumAx / samples);
  ayBias = (float)(sumAy / samples);
  float azMean = (float)(sumAz / samples);
  azBias = azMean - 9.80665f;

  Serial.printf("# CAL_DONE (roll180) gx=%.5f gy=%.5f gz=%.5f ax=%.4f ay=%.4f az_b=%.4f\n",
                gxBias, gyBias, gzBias, axBias, ayBias, azBias);
}

void initMPU() {
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);

  if (!mpu.begin(0x68, &Wire) && !mpu.begin(0x69, &Wire)) {
    mpuReady = false;
    Serial.println("# IMU_ERROR MPU6050 not detected on SDA=21 SCL=22");
    return;
  }

  mpuReady = true;
  mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  Serial.println("# IMU_OK MPU6050 initialized");
  calibrateMPU(400);
}

// ================= Fast Serial Parser =================
void handleSerialLine(char* line) {
  if (line[0] == 'M' && line[1] == ',') {
    int l = 0, r = 0;
    if (sscanf(line + 2, "%d,%d", &l, &r) == 2) {
      targetLeftPwm = constrain(l, -255, 255);
      targetRightPwm = constrain(r, -255, 255);
      serialDriveActive = (targetLeftPwm != 0 || targetRightPwm != 0);
      lastSerialCmdMs = millis();
    }
  } else if (line[0] == 'S') {
    stopMotorsImmediate();
  } else if (line[0] == 'C') {
    calibrateMPU(400);
  } else if (line[0] == 'P') {
    Serial.println("# PONG");
  }
}

void pollSerial() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (serialIdx > 0) {
        serialBuf[serialIdx] = '\0';
        handleSerialLine(serialBuf);
        serialIdx = 0;
      }
    } else if (serialIdx < sizeof(serialBuf) - 1) {
      serialBuf[serialIdx++] = c;
    }
  }
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(150);
  Serial.println("\n# ESP32_TELEOPERATE_BOOT");

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  ledcAttach(ENA, PWM_FREQ, PWM_RES);
  ledcAttach(ENB, PWM_FREQ, PWM_RES);
  stopMotorsImmediate();

  initMPU();
  Serial.println("# READY_SERIAL_460800");
}

void loop() {
  pollSerial();

  const unsigned long now = millis();

  if (serialDriveActive && (now - lastSerialCmdMs > SERIAL_WATCHDOG_MS)) {
    stopMotorsImmediate();
  }

  if (now - lastRampMs >= RAMP_INTERVAL_MS) {
    lastRampMs = now;
    if (currentLeftPwm != targetLeftPwm || currentRightPwm != targetRightPwm) {
      currentLeftPwm = stepToward(currentLeftPwm, targetLeftPwm, PWM_RAMP_STEP);
      currentRightPwm = stepToward(currentRightPwm, targetRightPwm, PWM_RAMP_STEP);
      applyChannel(IN1, IN2, ENA, currentLeftPwm);
      applyChannel(IN3, IN4, ENB, currentRightPwm);
    }
  }

  if (mpuReady && (now - lastImuPubMs >= IMU_INTERVAL_MS)) {
    lastImuPubMs = now;
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);

    // 180 deg roll around X-axis (upside-down mount: Y -> -Y, Z -> -Z)
    float ax =  a.acceleration.x - axBias;
    float ay = -a.acceleration.y - ayBias;
    float az = -a.acceleration.z - azBias;
    float gx =  g.gyro.x - gxBias;
    float gy = -g.gyro.y - gyBias;
    float gz = -g.gyro.z - gzBias;

    Serial.printf("I,%.4f,%.4f,%.4f,%.5f,%.5f,%.5f\n", ax, ay, az, gx, gy, gz);
  }
}
