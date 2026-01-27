#include "taskPid.h"
//todo probably not in rad per second because it spun 7 times when in theory it should spin like 3 

BLDCMotor g_motorX = BLDCMotor(7);
BLDCMotor g_motorY = BLDCMotor(7);
BLDCMotor g_motorZ = BLDCMotor(7);

BLDCDriver3PWM g_driverX = BLDCDriver3PWM(M1_PWM1, M1_PWM2, M1_PWM3, M1_ENABLE);
BLDCDriver3PWM g_driverY = BLDCDriver3PWM(M2_PWM1, M2_PWM2, M2_PWM3, M2_ENABLE);
BLDCDriver3PWM g_driverZ = BLDCDriver3PWM(M3_PWM1, M3_PWM2, M3_PWM3, M3_ENABLE);
#define MAX_MOTOR_SPEED 90

// #define FAST_RAMP_UP_TIME (50.0f / 2.15f)
// #define FAST_VELOCITY_CHANGE_AMOUNT (0.5f)

// #define FAST_RAMP_UP_TIME (50.0f / 2.15f)
#define FAST_RAMP_UP_TIME 15.0
#define FAST_VELOCITY_CHANGE_AMOUNT (0.5f / 15.0f)

#define SLOW_VELOCITY_THRESHOLD 4
#define SLOW_VELOCITY_CHANGE_AMOUNT (0.15f)

const float kp = 1;
const float ki = 1;
const float kd = 1;

extern pidCommand g_pidCommand;
extern xSemaphoreHandle g_pidMutex;

Commander command = Commander(Serial);

float expMap(float x, float x0, float x1, float y0, float y1, float exponent) {
  x = constrain(x, x0, x1);
  float t = (x - x0) / (x1 - x0);   // normalize 0..1
  t = powf(t, exponent);           // shape curve
  return y0 + t * (y1 - y0);
}

void setLimitsFromSpeed(float v, BLDCMotor &p_motor) {
  if (abs(v) <= 0.02f) {
    // chat sais that 0 is too little? changed to 0.5
    p_motor.voltage_limit = 0;
    p_motor.current_limit = 0;
    return;
  }

  float scale = expMap(abs(v), 0.02f, MAX_MOTOR_SPEED, 1.0f/2.0f, 5.5f, 3.5);
  // Serial.print("scale: ");
  // Serial.println(scale);

  p_motor.voltage_limit = 6.0f * scale;
  p_motor.current_limit = 3.0f * scale;
}

void holdMotorVelocity(float p_desiredVelocity, uint32_t p_timeMs, BLDCMotor &p_motor) {
  TickType_t startTime = xTaskGetTickCount();

  while((xTaskGetTickCount() - startTime) < pdMS_TO_TICKS(p_timeMs)) {
    setLimitsFromSpeed(p_desiredVelocity, p_motor);

    p_motor.loopFOC();
    p_motor.move(p_desiredVelocity);

    // todo play with this to make sure you also keep comms working
    // vTaskDelay(pdMS_TO_TICKS(1));  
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
float rampMotorUp(float p_initialVelocity, float p_desiredVelocity, uint32_t p_timeMs, BLDCMotor& p_motor) {
  // stable and lower power
  // float velocityChangeAmount = 0.25*2;
  // float rampUpTime = 50 / 2;
  float velocity = p_initialVelocity;

  // high performance 
  float velocityChangeAmount = FAST_VELOCITY_CHANGE_AMOUNT;
  float rampUpTime = FAST_RAMP_UP_TIME;

  TickType_t startFunctionMoment = xTaskGetTickCount();

  if(velocity >= p_desiredVelocity - velocityChangeAmount && velocity <= p_desiredVelocity + velocityChangeAmount ) {
      while((xTaskGetTickCount() - startFunctionMoment) <= pdMS_TO_TICKS(p_timeMs)) {
        holdMotorVelocity(velocity, rampUpTime, p_motor);
      }
      return velocity;
  }

  if(velocity <= p_desiredVelocity) {
    while(velocity <= p_desiredVelocity) {
      if(abs(velocity) < SLOW_VELOCITY_THRESHOLD && velocityChangeAmount != SLOW_VELOCITY_CHANGE_AMOUNT){
        velocityChangeAmount = SLOW_VELOCITY_CHANGE_AMOUNT;
      }
      else if(velocityChangeAmount != FAST_VELOCITY_CHANGE_AMOUNT){
        velocityChangeAmount = FAST_VELOCITY_CHANGE_AMOUNT;
      }

      holdMotorVelocity(velocity, rampUpTime, p_motor);
      velocity += velocityChangeAmount;

      if((xTaskGetTickCount() - startFunctionMoment) >= pdMS_TO_TICKS(p_timeMs)) {
        return velocity;
      }
    }
  }
  else {
    while(velocity >= p_desiredVelocity) {
      if(abs(velocity) < SLOW_VELOCITY_THRESHOLD && velocityChangeAmount != SLOW_VELOCITY_CHANGE_AMOUNT){
        velocityChangeAmount = SLOW_VELOCITY_CHANGE_AMOUNT;
      }
      else if(velocityChangeAmount != FAST_VELOCITY_CHANGE_AMOUNT){
        velocityChangeAmount = FAST_VELOCITY_CHANGE_AMOUNT;
      }

      holdMotorVelocity(velocity, rampUpTime, p_motor);
      velocity -= velocityChangeAmount;

      if((xTaskGetTickCount() - startFunctionMoment) >= pdMS_TO_TICKS(p_timeMs)) {
        return velocity;
      }
    }
  }
  return velocity;
}

void initMotors(){
  const int powerSupplyVoltage = 12;
  
  g_driverX.voltage_power_supply = powerSupplyVoltage; // change it
  g_driverX.init();

  g_driverY.voltage_power_supply = powerSupplyVoltage; // change it
  g_driverY.init();

  g_driverZ.voltage_power_supply = powerSupplyVoltage; // ADD THIS 
  g_driverZ.init();

  g_motorX.KV_rating = 128;
  g_motorX.linkDriver(&g_driverX);
  g_motorX.init();
  g_motorX.voltage_limit = 6/3;
  g_motorX.current_limit = 3/3;
  g_motorX.phase_resistance = 14.4;
  g_motorX.phase_inductance = 0.0053;
  g_motorX.torque_controller = TorqueControlType::voltage;
  g_motorX.controller = MotionControlType::velocity_openloop;
  
  g_motorY.KV_rating = 128;
  g_motorY.linkDriver(&g_driverY);
  g_motorY.init();
  g_motorY.voltage_limit = 6/3;
  g_motorY.current_limit = 3/3;
  g_motorY.phase_resistance = 14.4;
  g_motorY.phase_inductance = 0.0053;
  g_motorY.torque_controller = TorqueControlType::voltage;
  g_motorY.controller = MotionControlType::velocity_openloop;

  g_motorZ.KV_rating = 128;
  g_motorZ.linkDriver(&g_driverZ);
  g_motorZ.init();
  g_motorZ.voltage_limit = 6/3;
  g_motorZ.current_limit = 3/3;
  g_motorZ.phase_resistance = 14.4;
  g_motorZ.phase_inductance = 0.0053;
  g_motorZ.torque_controller = TorqueControlType::voltage;
  g_motorZ.controller = MotionControlType::velocity_openloop;
}

void taskPid(void *pvParameters) {
  initMotors();

  float maxVelocity = MAX_MOTOR_SPEED/2;
  float minVelocity = -MAX_MOTOR_SPEED/2;
  float reachSpeed = maxVelocity;
  float currentMotorSpeed = 0;

  // holdMotorVelocity(4, 2000);
  // 39 RPM for velocity 4
  // ~10 RPM for velocity 1

  // time between PID commands
  float maneouverTime = FAST_RAMP_UP_TIME;
  pidCommand command;
  threeAxes currentMotorVelocity;
  threeAxes desiredMotorVelocity;

	int prevPosIdx = 0;
	int writePosIdx = 0;
  const int maxPrevPos = 10;
  threeAxes previousPositions[maxPrevPos ];
  threeAxes currentPosition;
  threeAxes desiredPosition;

  command.resetValues();

  while (1) {
    // Get PID command from task communication (working)
    if(xSemaphoreTake(g_pidMutex, 0)) {
      if (g_pidCommand.m_name != "") {
        command = g_pidCommand;
        g_pidCommand.resetValues();

        desiredPosition.m_x = command.m_value1;
        desiredPosition.m_y = command.m_value2;
        desiredPosition.m_z = command.m_value3;

        // Serial.print("command");
        // Serial.println(command.m_value1);
      }
      xSemaphoreGive(g_pidMutex);
    }

    // get Current position
    // todo change from 0 to a fraction of the motor changing
    if (xSemaphoreTake(g_imuMutex, 0)){
      prevPosIdx = writePosIdx;
      previousPositions[prevPosIdx] = currentPosition;
      writePosIdx = (writePosIdx + 1) % maxPrevPos;

      currentPosition = g_imuData;
      xSemaphoreGive(g_imuMutex);
    }

    // ///////////////////////////////////// test motors:  
    if(currentMotorVelocity.m_z >= maxVelocity - FAST_VELOCITY_CHANGE_AMOUNT * 2) {
      reachSpeed = minVelocity;
    }
    if(currentMotorVelocity.m_z <= minVelocity + FAST_VELOCITY_CHANGE_AMOUNT * 2){
      reachSpeed = maxVelocity;
    }

    currentMotorVelocity.m_x = rampMotorUp(currentMotorVelocity.m_x, reachSpeed, maneouverTime, g_motorX);
    currentMotorVelocity.m_y = rampMotorUp(currentMotorVelocity.m_y, reachSpeed, maneouverTime, g_motorY);
    currentMotorVelocity.m_z = rampMotorUp(currentMotorVelocity.m_z, reachSpeed, maneouverTime, g_motorZ);

    Serial.print("current motor speed: ");
    Serial.println(currentMotorVelocity.m_x);
 
    // ///////////////////////////////////// command
    // Serial.print("command");
    // Serial.println(command.m_value1);
    // currentPosition.m_x = rampMotorUp(currentPosition.m_x, command.m_value1, maneouverTime, g_motorX);
    // Serial.print("current motor speed: ");
    // Serial.println(currentPosition.m_x);


    taskYIELD();
 }
} 
// 117 deg per second for input 1