// =========================================================
// M5AtomS3 CyberGear Balancer - REVISED VERSION
// Strategy: Velocity-to-Lean Mapping + Differential Steering
// =========================================================

#include <Arduino.h>
#include <M5Unified.h>
#include <Kalman.h>
#include "xiaomi_cybergear_driver.h"
#include "driver/twai.h"
#include "sbus.h"

// ---------------------------
// CAN Pins (AtomS3 default)
// ---------------------------
#define CAN_RX_PIN GPIO_NUM_1
#define CAN_TX_PIN GPIO_NUM_2

// ---------------------------
// SBUS / UART pins M5AtomS3
// ---------------------------
#define SBUS_RX 38
#define SBUS_TX 39
HardwareSerial SBUSSerial(2);
bfs::SbusRx sbus(&SBUSSerial, SBUS_RX, SBUS_TX, true);
bfs::SbusData sbus_data;

// ---------------------------
// CyberGear Config
// ---------------------------
uint8_t CYBERGEAR_CAN_ID_1 = 0x7F;
uint8_t CYBERGEAR_CAN_ID_2 = 0x7E;
uint8_t MASTER_CAN_ID      = 0x00;

XiaomiCyberGearDriver cybergear1(CYBERGEAR_CAN_ID_1, MASTER_CAN_ID);
XiaomiCyberGearDriver cybergear2(CYBERGEAR_CAN_ID_2, MASTER_CAN_ID);

// ---------------------------
// Control Params (PID)
// ---------------------------
const TickType_t xPeriodMs = 9;   // 500Hz loop
const float dt = 0.009f;          // seconds

// PID Gains - May need tuning for the new strategy
float Kp = 0.18f; //0.16
float Ki = 0.035f;//0.032
float Kd = 0.02f; //0.01

float TORQUE_LIMIT = 2.0f;
float current_roll_target = 0.0f;

// Integral state
float integral_error = 0.0f;
const float INTEGRAL_LIMIT = 5.0f;

// ---------------------------
// RC / SBUS params
// ---------------------------
bool rc_mode = true;
volatile bool sbus_ok = false;
volatile unsigned long sbus_last_frame_ms = 0;
const unsigned long SBUS_TIMEOUT_MS = 200;

int sbus_chan_throttle = 3;
int sbus_chan_steer    = 1;

float rc_deadband = 0.05f;
float MAX_LEAN_ANGLE = 15.0f;    // Max degrees to lean for movement
float MAX_STEER_TORQUE = 0.5f;   // Torque allocated for turning

// ---------------------------
// IMU / Kalman
// ---------------------------
Kalman kalman;
float accX, accY, accZ;
float gyroX, gyroY, gyroZ;

// ---------------------------
// Shared RC Data (thread-safe)
// ---------------------------
float target_throttle = 0.0f; // -1.0 to 1.0
float target_steer = 0.0f;    // -1.0 to 1.0
portMUX_TYPE rcMux = portMUX_INITIALIZER_UNLOCKED;

// ---------------------------
// IMU helpers
// ---------------------------
static inline float getRollDeg() {
  M5.Imu.getAccelData(&accX, &accY, &accZ);
  // Assuming the AtomS3 is mounted such that X is the tilt axis
  return atan2f(-accX, accZ) * RAD_TO_DEG;
}

static inline void getGyroDegPerSec() {
  M5.Imu.getGyroData(&gyroX, &gyroY, &gyroZ);
}

// ---------------------------
// Drive (explicit signs)
// ---------------------------
static inline void driveDifferential(float leftTorque, float rightTorque) {
  XiaomiCyberGearMotionCommand c1{}, c2{};
  c1.torque = leftTorque;
  c2.torque = rightTorque;
  cybergear1.send_motion_control(c1);
  cybergear2.send_motion_control(c2);
}

// ---------------------------
// SBUS mapping
// ---------------------------
static inline float mapSbusToUnit(int raw) {
  const float mid = 992.0f;
  const float span = 860.0f;
  float v = (raw - mid) / span;
  v = constrain(v, -1.0f, 1.0f);
  if (fabsf(v) < rc_deadband) v = 0.0f;
  return v;
}

// ---------------------------
// CAN RX - Moved to be callable from task
// ---------------------------
static inline void processCAN() {
  twai_message_t msg;
  while (twai_receive(&msg, 0) == ESP_OK) {
    cybergear1.process_message(msg);
    cybergear2.process_message(msg);
  }
}

// ---------------------------
// Control Task
// ---------------------------
void controlLoopTask(void *) {
  TickType_t lastWake = xTaskGetTickCount();

  while (true) {
    // 1. Process incoming CAN messages for motor state updates
    processCAN();

    // 2. Get RC inputs safely
    float rcThrottle = 0.0f;
    float rcSteer = 0.0f;
    bool activeRC = false;

    if (rc_mode && sbus_ok && (millis() - sbus_last_frame_ms < SBUS_TIMEOUT_MS)) {
      portENTER_CRITICAL(&rcMux);
      rcThrottle = target_throttle;
      rcSteer = target_steer;
      portEXIT_CRITICAL(&rcMux);
      activeRC = true;
    }

    // 3. Update Target Angle based on Throttle (Velocity-to-Lean)
    // We use a simple low-pass filter or slew rate to smooth the target change
    float desired_target = rcThrottle * MAX_LEAN_ANGLE;
    current_roll_target = current_roll_target * 0.9f + desired_target * 0.1f;

    // 4. Compute Balance Torque (PD)
    float angle_meas = getRollDeg();
    getGyroDegPerSec();
    float angle = kalman.getAngle(angle_meas, gyroY, dt);
    float rate  = kalman.getRate();

    float error = current_roll_target - angle;

    // Safety cutoff
    if (fabsf(angle) > 45.0f) {
      driveDifferential(0, 0);
      integral_error = 0;
      vTaskDelayUntil(&lastWake, xPeriodMs);
      continue;
    }

    integral_error += error * dt;
    integral_error = constrain(integral_error, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);

    float balance_torque = (Kp * error) + (Ki * integral_error) - (Kd * rate);

    // 5. Combine with Steering (Differential)
    float steer_torque = rcSteer * MAX_STEER_TORQUE;

    float left  =  balance_torque + steer_torque;
    float right = -balance_torque + steer_torque;

    // 6. Final Output
    left  = constrain(left,  -TORQUE_LIMIT, TORQUE_LIMIT);
    right = constrain(right, -TORQUE_LIMIT, TORQUE_LIMIT);


    driveDifferential(left, right);

    vTaskDelayUntil(&lastWake, xPeriodMs);
  }
}

void setup() {
  M5.begin();
  M5.Imu.init();
  Serial.begin(115200);

  M5.Display.fillRect(0, 0, 128, 18, BLUE);  
  M5.Display.setTextColor(WHITE);
  M5.Display.setTextFont(2); 
  M5.Display.println("CyberGear Balancer V2");

  // Initialize CAN
  cybergear1.init_twai(CAN_RX_PIN, CAN_TX_PIN, true);
  cybergear1.init_motor(MODE_MOTION);
  cybergear2.init_motor(MODE_MOTION);
  cybergear1.enable_motor();
  cybergear2.enable_motor();

  kalman.setAngle(getRollDeg());

  // Initialize SBUS
  SBUSSerial.begin(100000, SERIAL_8E2, SBUS_RX, SBUS_TX);
  sbus.Begin();

  // Create Control Task on Core 0
  xTaskCreatePinnedToCore(controlLoopTask, "control", 8192, nullptr, 5, nullptr, 0);

  Serial.println("Revised Balancer READY");
}

void loop() {
  // Handle SBUS reading in the main loop
  if (sbus.Read()) {
    sbus_data = sbus.data();
    
    portENTER_CRITICAL(&rcMux);
    if (sbus_data.failsafe || sbus_data.lost_frame) {
      sbus_ok = false;
      target_throttle = 0;
      target_steer = 0;
    } else {
      target_throttle = mapSbusToUnit(sbus_data.ch[sbus_chan_throttle]);
      target_steer    = mapSbusToUnit(sbus_data.ch[sbus_chan_steer]);
      sbus_last_frame_ms = millis();
      sbus_ok = true;
    }
    portEXIT_CRITICAL(&rcMux);
  }
  
  // Optional: Update display with status
  static unsigned long last_disp = 0;
  if (millis() - last_disp > 100) {
    last_disp = millis();
    // Add debug info here if needed
  }
}