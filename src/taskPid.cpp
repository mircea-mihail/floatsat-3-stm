#include "taskPid.h"
//todo probably not in rad per second because it spun 7 times when in theory it should spin like 3 

BLDCMotor motor = BLDCMotor(7);
// ITS POLE PAIRS BRO
BLDCDriver3PWM driver = BLDCDriver3PWM(PWM1, PWM2, PWM3, MOTOR_ENABLE_PIN);
#define MAX_MOTOR_SPEED 96

Commander command = Commander(Serial);

float expMap(float x, float x0, float x1, float y0, float y1, float exponent) {
  x = constrain(x, x0, x1);
  float t = (x - x0) / (x1 - x0);   // normalize 0..1
  t = powf(t, exponent);           // shape curve
  return y0 + t * (y1 - y0);
}

void setLimitsFromSpeed(float v) {
  if (v <= 0.02f) {
    motor.voltage_limit = 0;
    motor.current_limit = 0;
    return;
  }

  float scale = expMap(v, 0.02f, MAX_MOTOR_SPEED, 1.0f/2.0f, 5.5f, 3.5);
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

  // high performance 
  float velocityChangeAmount = 0.25*2;
  float rampUpTime = 50 / 2.15;
  TickType_t startFunctionMoment = xTaskGetTickCount();

  if(p_initialVelocity <= p_desiredVelocity) {
    while(p_initialVelocity <= p_desiredVelocity) {
      holdMotorVelocity(p_initialVelocity, rampUpTime);
      p_initialVelocity += velocityChangeAmount;

      if((xTaskGetTickCount() - startFunctionMoment) >= pdMS_TO_TICKS(p_timeMs)) {
        return p_initialVelocity;
      }
    }
  }
  else {
    while(p_initialVelocity >= p_desiredVelocity) {
      holdMotorVelocity(p_initialVelocity, rampUpTime);
      p_initialVelocity -= velocityChangeAmount;

      if((xTaskGetTickCount() - startFunctionMoment) >= pdMS_TO_TICKS(p_timeMs)) {
        return p_initialVelocity;
      }
    }
  }
  return p_initialVelocity;
}

void taskPid(void *pvParameters) {
  motor.KV_rating = 128;
  driver.voltage_power_supply = 16; // change it
  driver.init();
  motor.linkDriver(&driver);
  motor.init();
  motor.voltage_limit = 6/3;
  motor.current_limit = 3/3;
  motor.phase_resistance = 7.2;
  motor.phase_inductance = 0.0005;

  motor.torque_controller = TorqueControlType::voltage;
  motor.controller = MotionControlType::velocity_openloop;

  float finalSpeed = MAX_MOTOR_SPEED;
  float reachSpeed = finalSpeed;
  float currentMotorSpeed = 0;

  // holdMotorVelocity(4, 2000);
  // 39 RPM for velocity 4
  // ~10 RPM for velocity 1

  // time between PID commands
  uint32_t maneouverTime = 50;
  while (1) {
    if(currentMotorSpeed >= finalSpeed) {
      holdMotorVelocity(reachSpeed, 1000);
      reachSpeed = 0;
    }
    if(currentMotorSpeed <= 0){
      holdMotorVelocity(0, 1000);
      reachSpeed = finalSpeed;
    }

    currentMotorSpeed = rampMotorUp(currentMotorSpeed, reachSpeed, maneouverTime);
    Serial.print("current motor speed: ");
    Serial.println(currentMotorSpeed);
 }
} 
// 117 deg per second for input 1