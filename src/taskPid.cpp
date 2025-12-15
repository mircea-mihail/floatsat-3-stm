#include "taskPid.h"
//todo probably not in rad per second because it spun 7 times when in theory it should spin like 3 

BLDCMotor motor = BLDCMotor(7);
// ITS POLE PAIRS BRO
BLDCDriver3PWM driver = BLDCDriver3PWM(PWM1, PWM2, PWM3, MOTOR_ENABLE_PIN);
#define MAX_MOTOR_SPEED 110

#define FAST_RAMP_UP_TIME (50.0f / 2.15f)
#define FAST_VELOCITY_CHANGE_AMOUNT (0.5f)

#define SLOW_VELOCITY_THRESHOLD 4
#define SLOW_VELOCITY_CHANGE_AMOUNT (0.25f)

Commander command = Commander(Serial);

float expMap(float x, float x0, float x1, float y0, float y1, float exponent) {
  x = constrain(x, x0, x1);
  float t = (x - x0) / (x1 - x0);   // normalize 0..1
  t = powf(t, exponent);           // shape curve
  return y0 + t * (y1 - y0);
}

void setLimitsFromSpeed(float v) {
  if (abs(v) <= 0.02f) {
    motor.voltage_limit = 0;
    motor.current_limit = 0;
    return;
  }

  float scale = expMap(abs(v), 0.02f, MAX_MOTOR_SPEED, 1.0f/2.0f, 5.5f, 3.5);
  Serial.print("scale: ");
  Serial.println(scale);

  motor.voltage_limit = 6.0f * scale;
  motor.current_limit = 3.0f * scale;
}

void holdMotorVelocity(float p_desiredVelocity, uint32_t p_timeMs) {
  TickType_t startTime = xTaskGetTickCount();

  while((xTaskGetTickCount() - startTime) < pdMS_TO_TICKS(p_timeMs)) {
    setLimitsFromSpeed(p_desiredVelocity);
    motor.move(p_desiredVelocity);

    // todo play with this to make sure you also keep comms working
    taskYIELD();   // or a very tiny delay (10–50 µs)
  }
}

// 0.25 * 5.5 unstable
// 0.25 * 5 stable
// 0.25 * 4.5 stable 
// 0.25 * 4 stable and desired to be safe

// 50/2.75 unstable
// 50/2.65 unstable
// 50/2.5 somewhat stable
// 50/2.25 stable 
// 50/2.15 stable and desired to be safe

// 50 / 2 and 0.25 * 2 were very conservative but working options

// todo
// add a smaller ramp-up slope for small speeds
float rampMotorUp(float p_initialVelocity, float p_desiredVelocity, uint32_t p_timeMs) {
  // stable and lower power
  // float velocityChangeAmount = 0.25*2;
  // float rampUpTime = 50 / 2;
  float velocity = p_initialVelocity;

  // high performance 
  float velocityChangeAmount = FAST_VELOCITY_CHANGE_AMOUNT;
  float rampUpTime = FAST_RAMP_UP_TIME;

  TickType_t startFunctionMoment = xTaskGetTickCount();

  if(velocity <= p_desiredVelocity) {
    while(velocity <= p_desiredVelocity) {
      if(velocity < SLOW_VELOCITY_THRESHOLD && velocityChangeAmount != SLOW_VELOCITY_CHANGE_AMOUNT){
        velocityChangeAmount = SLOW_VELOCITY_CHANGE_AMOUNT;
      }
      else if(velocityChangeAmount != FAST_VELOCITY_CHANGE_AMOUNT){
        velocityChangeAmount = FAST_VELOCITY_CHANGE_AMOUNT;
      }

      holdMotorVelocity(velocity, rampUpTime);
      velocity += velocityChangeAmount;

      if((xTaskGetTickCount() - startFunctionMoment) >= pdMS_TO_TICKS(p_timeMs)) {
        return velocity;
      }
    }
  }
  else {
    while(velocity >= p_desiredVelocity) {
      if(velocity < SLOW_VELOCITY_THRESHOLD && velocityChangeAmount != SLOW_VELOCITY_CHANGE_AMOUNT){
        velocityChangeAmount = SLOW_VELOCITY_CHANGE_AMOUNT;
      }
      else if(velocityChangeAmount != FAST_VELOCITY_CHANGE_AMOUNT){
        velocityChangeAmount = FAST_VELOCITY_CHANGE_AMOUNT;
      }

      holdMotorVelocity(velocity, rampUpTime);
      velocity -= velocityChangeAmount;

      if((xTaskGetTickCount() - startFunctionMoment) >= pdMS_TO_TICKS(p_timeMs)) {
        return velocity;
      }
    }
  }
  return velocity;
}

void taskPid(void *pvParameters) {
  motor.KV_rating = 128;
  driver.voltage_power_supply = 16; // change it
  driver.init();
  motor.linkDriver(&driver);
  motor.init();
  motor.voltage_limit = 6/3;
  motor.current_limit = 3/3;
  motor.phase_resistance = 14.4;
  motor.phase_inductance = 0.0053;

  motor.torque_controller = TorqueControlType::voltage;
  motor.controller = MotionControlType::velocity_openloop;

  float maxVelocity = MAX_MOTOR_SPEED;
  float minVelocity = -MAX_MOTOR_SPEED;
  float reachSpeed = maxVelocity;
  float currentMotorSpeed = 0;

  // holdMotorVelocity(4, 2000);
  // 39 RPM for velocity 4
  // ~10 RPM for velocity 1

  // time between PID commands
  uint32_t maneouverTime = 50;
  while (1) {
    if(currentMotorSpeed >= maxVelocity) {
      holdMotorVelocity(reachSpeed, 1000);
      reachSpeed = minVelocity;
    }
    if(currentMotorSpeed <= minVelocity){
      holdMotorVelocity(minVelocity, 1000);
      reachSpeed = maxVelocity;
    }

    currentMotorSpeed = rampMotorUp(currentMotorSpeed, reachSpeed, maneouverTime);
    Serial.print("current motor speed: ");
    Serial.println(currentMotorSpeed);
 }
} 
// 117 deg per second for input 1