#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <ESP32Servo.h>
#include <math.h>

// HardwareSerials for TF-Luna L/R
HardwareSerial tfLunaL(1);
HardwareSerial tfLunaR(2);

// Pins
#define RX1 18
#define TX1 19
#define RX2 17
#define TX2 16
#define TFLUNA_I2C_ADDR 0x10

#define SERVO_PIN 12
#define STRAIGHT_ANGLE 90
#define MAX_LEFT 160
#define MAX_RIGHT 20
#define PIN_MB 14
#define PIN_MF 27
#define PIN_ME 32 // PWM via LEDC

// LEDC (PWM) config for motor enable
#define ME_LEDC_CHANNEL 0
#define ME_LEDC_FREQ 20000
#define ME_LEDC_RES LEDC_TIMER_8_BIT

// Control constants
static float Kp = 4.0f;
static float Ki = 0.0f;
static float Kd = 1.0f;

static const int FRONT_THRESHOLD = 120; // cm
static const int SIDE_THRESHOLD = 100;  // cm
static const int STOP_DISTANCE = 150;   // cm
static const int MAX_TURNS = 12;

// RTOS handles
static TaskHandle_t sensorTaskH = nullptr;
static TaskHandle_t controlTaskH = nullptr;
static TaskHandle_t actuatorTaskH = nullptr;
static TaskHandle_t telemetryTaskH = nullptr;
static SemaphoreHandle_t dataMtx;

// Sensors
static Adafruit_BNO055 bno(55);
static Servo steeringServo;

// Shared data model
struct SensorData {
  int left = 0;
  int right = 0;
  int front = 0;
  float headingX = 0.0f; // -180..+180
};

struct ControlState {
  // inputs
  SensorData s;
  // internal
  float targetHeading = 0.0f;
  float startHeading = 0.0f;
  float prevError = 0.0f;
  float integral = 0.0f;
  bool turning = false;
  bool turnLeft = false;
  bool turnModeLocked = false;
  bool leftMode = false;
  int turnCount = 0;
  bool finishedTurns = false;
  // outputs
  int servoCmd = STRAIGHT_ANGLE;
  uint8_t motorPwm = 200; // 0..255
  bool motorForward = true;
  bool motorBackward = false;
};

static ControlState cs; // guarded by dataMtx

static inline float normalizeAngle(float angle) {
  // wrap to (-180, 180]
  float a = fmodf(angle, 360.0f);
  if (a > 180.0f) a -= 360.0f;
  if (a <= -180.0f) a += 360.0f;
  return a;
}

static int readTFLunaUART(HardwareSerial &serialPort, int prevVal) {
  // TF-Luna frame: 0x59 0x59 Dist_L Dist_H Strength_L Strength_H Temp_L Temp_H Checksum
  if (serialPort.available() >= 9) {
    int b1 = serialPort.read();
    if (b1 == 0x59) {
      int b2 = serialPort.peek();
      if (b2 == 0x59) {
        serialPort.read(); // consume second 0x59
        uint8_t buf[7];
        for (int i = 0; i < 7; ++i) {
          int x = serialPort.read();
          if (x < 0) return prevVal; // incomplete
          buf[i] = (uint8_t)x;
        }
        int dist = buf[0] | (buf[1] << 8);
        return dist;
      }
    }
  }
  return prevVal;
}

static int readFrontTF_I2C(int prevVal) {
  Wire.beginTransmission(TFLUNA_I2C_ADDR);
  Wire.write(0x00);
  if (Wire.endTransmission(false) != 0) return prevVal;
  if (Wire.requestFrom(TFLUNA_I2C_ADDR, (uint8_t)2) == 2) {
    int lo = Wire.read();
    int hi = Wire.read();
    return (lo | (hi << 8));
  }
  return prevVal;
}

static float readHeadingX() {
  sensors_event_t orientationData;
  bno.getEvent(&orientationData, Adafruit_BNO055::VECTOR_EULER);
  return normalizeAngle(orientationData.orientation.x);
}

static int pidServo(float error, ControlState &st) {
  st.integral += error;
  float derivative = error - st.prevError;
  float adjustment = Kp * error + Ki * st.integral + Kd * derivative;
  st.prevError = error;
  int servoPos = (int)(STRAIGHT_ANGLE + adjustment);
  if (servoPos < MAX_RIGHT) servoPos = MAX_RIGHT;
  if (servoPos > MAX_LEFT) servoPos = MAX_LEFT;
  return servoPos;
}

static void updateTargetHeadingLeft(ControlState &st) {
  if (st.targetHeading == 0) st.targetHeading = 270;
  else if (st.targetHeading == 270) st.targetHeading = 180;
  else if (st.targetHeading == 180) st.targetHeading = 90;
  else st.targetHeading = 0;
}

static void updateTargetHeadingRight(ControlState &st) {
  if (st.targetHeading == 0) st.targetHeading = 90;
  else if (st.targetHeading == 90) st.targetHeading = 180;
  else if (st.targetHeading == 180) st.targetHeading = 270;
  else st.targetHeading = 0;
}

// Tasks
static void sensorTask(void *arg) {
  SensorData local = {};
  TickType_t last = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(20); // 50 Hz
  for (;;) {
    local.left = readTFLunaUART(tfLunaL, local.left);
    local.right = readTFLunaUART(tfLunaR, local.right);
    local.front = readFrontTF_I2C(local.front);
    local.headingX = readHeadingX();

    if (xSemaphoreTake(dataMtx, pdMS_TO_TICKS(5)) == pdTRUE) {
      cs.s = local;
      xSemaphoreGive(dataMtx);
    }
    vTaskDelayUntil(&last, period);
  }
}

static void controlTask(void *arg) {
  TickType_t last = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(10); // 100 Hz
  for (;;) {
    ControlState st;
    // copy snapshot
    if (xSemaphoreTake(dataMtx, pdMS_TO_TICKS(5)) == pdTRUE) {
      st = cs;
      xSemaphoreGive(dataMtx);
    } else {
      vTaskDelay(pdMS_TO_TICKS(1));
      continue;
    }

    // Finished turns behavior
    if (st.finishedTurns) {
      if (st.s.front < STOP_DISTANCE) {
        st.servoCmd = STRAIGHT_ANGLE;
        st.motorPwm = 255;
        st.motorForward = true;
        st.motorBackward = false;
      } else {
        st.motorPwm = 0;
        st.motorForward = false;
        st.motorBackward = false;
      }
    }
    // Turning
    else if (st.turning) {
      float diff = normalizeAngle(st.s.headingX - st.startHeading);
      if (st.turnLeft) {
        st.servoCmd = MAX_LEFT;
        st.motorPwm = 200;
        st.motorForward = true;
        st.motorBackward = false;
        if (fabsf(diff) >= 40.0f) {
          st.turning = false;
          updateTargetHeadingLeft(st);
          st.turnCount++;
          if (st.turnCount >= MAX_TURNS) st.finishedTurns = true;
        }
      } else {
        st.servoCmd = MAX_RIGHT;
        st.motorPwm = 220;
        st.motorForward = true;
        st.motorBackward = false;
        if (fabsf(diff) >= 40.0f) {
          st.turning = false;
          updateTargetHeadingRight(st);
          st.turnCount++;
          if (st.turnCount >= MAX_TURNS) st.finishedTurns = true;
        }
      }
    }
    // Obstacle triggers turn decision
    else if (st.s.front < FRONT_THRESHOLD) {
      st.startHeading = st.s.headingX;
      if (!st.turnModeLocked) {
        if (st.s.left > SIDE_THRESHOLD) { st.leftMode = true; st.turnModeLocked = true; }
        else if (st.s.right > SIDE_THRESHOLD) { st.leftMode = false; st.turnModeLocked = true; }
      }
      if (st.leftMode) {
        if (st.s.left > SIDE_THRESHOLD) { st.turning = true; st.turnLeft = true; }
      } else {
        if (st.s.right > SIDE_THRESHOLD) { st.turning = true; st.turnLeft = false; }
      }
    }
    // Straight + PID
    else {
      float rel = normalizeAngle(st.s.headingX - st.targetHeading);
      st.servoCmd = pidServo(rel, st);
      st.motorPwm = 255;
      st.motorForward = true;
      st.motorBackward = false;
    }

    // push back
    if (xSemaphoreTake(dataMtx, pdMS_TO_TICKS(5)) == pdTRUE) {
      cs = st;
      xSemaphoreGive(dataMtx);
    }

    vTaskDelayUntil(&last, period);
  }
}

static void actuatorTask(void *arg) {
  TickType_t last = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(10); // 100 Hz
  for (;;) {
    ControlState st;
    if (xSemaphoreTake(dataMtx, pdMS_TO_TICKS(5)) == pdTRUE) {
      st = cs;
      xSemaphoreGive(dataMtx);
    } else {
      vTaskDelay(pdMS_TO_TICKS(1));
      continue;
    }

    steeringServo.write(st.servoCmd);

    // Motor direction pins
    digitalWrite(PIN_MF, st.motorForward ? HIGH : LOW);
    digitalWrite(PIN_MB, st.motorBackward ? HIGH : LOW);

    // Motor PWM
    ledcWrite(ME_LEDC_CHANNEL, st.motorPwm);

    vTaskDelayUntil(&last, period);
  }
}

static void telemetryTask(void *arg) {
  TickType_t last = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(100); // 10 Hz
  for (;;) {
    ControlState st;
    if (xSemaphoreTake(dataMtx, pdMS_TO_TICKS(5)) == pdTRUE) {
      st = cs;
      xSemaphoreGive(dataMtx);
    } else {
      vTaskDelayUntil(&last, period);
      continue;
    }
    Serial.printf("TC:%d L:%d R:%d F:%d H:%.1f T:%.0f S:%d PWM:%u MF:%d MB:%d\n",
                  st.turnCount, st.s.left, st.s.right, st.s.front,
                  st.s.headingX, st.targetHeading, st.servoCmd,
                  st.motorPwm, st.motorForward, st.motorBackward);
    vTaskDelayUntil(&last, period);
  }
}

void setup() {
  Serial.begin(115200);
  delay(200);

  // UARTs for TF-Luna L/R
  tfLunaL.begin(115200, SERIAL_8N1, RX1, TX1);
  tfLunaR.begin(115200, SERIAL_8N1, RX2, TX2);

  // I2C
  Wire.begin(21, 22);

  // Motor pins
  pinMode(PIN_MF, OUTPUT);
  pinMode(PIN_MB, OUTPUT);
  digitalWrite(PIN_MF, LOW);
  digitalWrite(PIN_MB, LOW);

  // LEDC PWM for ME
  ledcSetup(ME_LEDC_CHANNEL, ME_LEDC_FREQ, ME_LEDC_RES);
  ledcAttachPin(PIN_ME, ME_LEDC_CHANNEL);
  ledcWrite(ME_LEDC_CHANNEL, 0);

  // BNO055
  if (!bno.begin()) {
    Serial.println("BNO055 not detected");
  }
  bno.setExtCrystalUse(true);

  // Servo (attach after reserving LEDC for motor to avoid channel conflicts)
  steeringServo.attach(SERVO_PIN);
  steeringServo.write(STRAIGHT_ANGLE);

  dataMtx = xSemaphoreCreateMutex();

  // Create tasks pinned to cores for stability (ESP32 has two cores)
  xTaskCreatePinnedToCore(sensorTask, "sensor", 4096, nullptr, 3, &sensorTaskH, 1);
  xTaskCreatePinnedToCore(controlTask, "control", 4096, nullptr, 2, &controlTaskH, 0);
  xTaskCreatePinnedToCore(actuatorTask, "actuator", 3072, nullptr, 2, &actuatorTaskH, 0);
  xTaskCreatePinnedToCore(telemetryTask, "telemetry", 2048, nullptr, 1, &telemetryTaskH, 1);

  Serial.println("RTOS setup complete");
}

void loop() {
  // Empty: logic runs in tasks
  vTaskDelay(pdMS_TO_TICKS(1000));
}
