#include "taskPid.h"
//todo probably not in rad per second because it spun 7 times when in theory it should spin like 3 

BLDCMotor g_motorYaw = BLDCMotor(7);
BLDCMotor g_motorPitch = BLDCMotor(7);
BLDCMotor g_motorRoll = BLDCMotor(7);

BLDCDriver3PWM g_driverYaw = BLDCDriver3PWM(M1_PWM1, M1_PWM2, M1_PWM3, M1_ENABLE);
BLDCDriver3PWM g_driverPitch = BLDCDriver3PWM(M2_PWM1, M2_PWM2, M2_PWM3, M2_ENABLE);
BLDCDriver3PWM g_driverRoll = BLDCDriver3PWM(M3_PWM1, M3_PWM2, M3_PWM3, M3_ENABLE);
// #define MAX_MOTOR_SPEED 90
// #define MAX_MOTOR_SPEED 30
#define MAX_MOTOR_SPEED 30
#define MIN_MOTOR_SPEED 0.02

// #define FAST_RAMP_UP_TIME (50.0f / 2.15f)
// #define FAST_VELOCITY_CHANGE_AMOUNT (0.5f)

// loses control at 50
// #define MOTOR_SCALE_DOWN_FACTOR 4
// #define FAST_RAMP_UP_TIME (50.0f / 2.15f / MOTOR_SCALE_DOWN_FACTOR)
// #define FAST_VELOCITY_CHANGE_AMOUNT (0.5f / MOTOR_SCALE_DOWN_FACTOR)

// ms
#define RAMP_UP_TIME 0.1
// rad per sec
// #define VELOCITY_CHANGE_AMOUNT 0.0005
#define VELOCITY_CHANGE_AMOUNT 0.0015 * 3
#define MOTOR_MANUVER_TIME RAMP_UP_TIME 
#define SLOW_VELOCITY_THRESHOLD 4

#define MAX_PREV_ERRORS 10

#define COMMAND_UPDATE_MILLIS 25

const float kp = 1;

const float ki = 0;
const float kd = 10;

// const float ki = 1/2.5;
// const float kd = 2;

extern pidCommand g_pidCommand;
extern xSemaphoreHandle g_pidMutex;

Commander command = Commander(Serial);

float linMap(float x, float x0, float x1, float y0, float y1) {
  x = constrain(x, x0, x1);
  float t = (x - x0) / (x1 - x0);   // normalize 0..1
  return y0 + t * (y1 - y0);
}

float expMap(float x, float x0, float x1, float y0, float y1, float exponent) {
  x = constrain(x, x0, x1);
  float t = (x - x0) / (x1 - x0);   // normalize 0..1
  t = powf(t, exponent);           // shape curve
  return y0 + t * (y1 - y0);
}

void setLimitsFromSpeed(float v, BLDCMotor &p_motor) {
  if (abs(v) <= MIN_MOTOR_SPEED) {
    // chat sais that 0 is too little? changed to 0.5
    p_motor.voltage_limit = 0;
    // p_motor.current_limit = 0;
    return;
  }

  // const float multiple = 5;
  // const float multiple = 4;
  // const float smallest_scale = 0.5 * multiple;
  // const float largest_scale = 5.5 * multiple;
  // const float exponent = 3.5;
  // const float exponent = 4.5;
  const float smallestVolts = 6;
  // todo change
  const float largestVolts = 20;

  float volts = linMap(abs(v), MIN_MOTOR_SPEED, MAX_MOTOR_SPEED, smallestVolts, largestVolts);
  // Serial.print("scale: ");
  // Serial.println(scale);

  p_motor.voltage_limit = volts;
  // p_motor.current_limit = 3.0f * scale;
}

void holdMotorVelocity(float p_desiredVelocity, uint32_t p_timeMs, BLDCMotor &p_motor) {
  TickType_t startTime = xTaskGetTickCount();

  // while((xTaskGetTickCount() - startTime) < pdMS_TO_TICKS(p_timeMs)) {
  //   setLimitsFromSpeed(p_desiredVelocity, p_motor);

    p_motor.move(p_desiredVelocity);

    // todo play with this to make sure you also keep comms working
    // vTaskDelay(pdMS_TO_TICKS(1));  
  // }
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
  float velocityChangeAmount = VELOCITY_CHANGE_AMOUNT;
  float rampUpTime = RAMP_UP_TIME;

  TickType_t startFunctionMoment = xTaskGetTickCount();

  if(velocity >= p_desiredVelocity - velocityChangeAmount && velocity <= p_desiredVelocity + velocityChangeAmount ) {
      while((xTaskGetTickCount() - startFunctionMoment) <= pdMS_TO_TICKS(p_timeMs)) {
        holdMotorVelocity(velocity, rampUpTime, p_motor);
      }
      return velocity;
  }

  if(velocity <= p_desiredVelocity) {
    while(velocity <= p_desiredVelocity) {
      holdMotorVelocity(velocity, rampUpTime, p_motor);
      velocity += velocityChangeAmount;

      if((xTaskGetTickCount() - startFunctionMoment) >= pdMS_TO_TICKS(p_timeMs)) {
        return velocity;
      }
    }
  }
  else {
    while(velocity >= p_desiredVelocity) {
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
  const int pwmFrequency = 20000;
  const int ampLimit = 1;
  
  g_driverYaw.voltage_power_supply = powerSupplyVoltage; // change it
  g_driverYaw.init();
  g_driverYaw.pwm_frequency = pwmFrequency;

  g_driverPitch.voltage_power_supply = powerSupplyVoltage; // change it
  g_driverPitch.init();
  g_driverPitch.pwm_frequency = pwmFrequency;

  g_driverRoll.voltage_power_supply = powerSupplyVoltage; // ADD THIS 
  g_driverRoll.init();
  g_driverRoll.pwm_frequency = pwmFrequency;

  g_motorYaw.KV_rating = 128;
  g_motorYaw.linkDriver(&g_driverYaw);
  g_motorYaw.init();
  g_motorYaw.voltage_limit = 6/3;
  g_motorYaw.current_limit = ampLimit;
  g_motorYaw.phase_resistance = 14.4;
  g_motorYaw.phase_inductance = 0.0053;
  g_motorYaw.torque_controller = TorqueControlType::voltage;
  g_motorYaw.controller = MotionControlType::velocity_openloop;
  
  g_motorPitch.KV_rating = 128;
  g_motorPitch.linkDriver(&g_driverPitch);
  g_motorPitch.init();
  g_motorPitch.voltage_limit = 6/3;
  g_motorPitch.current_limit = ampLimit;
  g_motorPitch.phase_resistance = 14.4;
  g_motorPitch.phase_inductance = 0.0053;
  g_motorPitch.torque_controller = TorqueControlType::voltage;
  g_motorPitch.controller = MotionControlType::velocity_openloop;

  g_motorRoll.KV_rating = 128;
  g_motorRoll.linkDriver(&g_driverRoll);
  g_motorRoll.init();
  g_motorRoll.voltage_limit = 6/3;
  g_motorRoll.current_limit = ampLimit;
  g_motorRoll.phase_resistance = 14.4;
  g_motorRoll.phase_inductance = 0.0053;
  g_motorRoll.torque_controller = TorqueControlType::voltage;
  g_motorRoll.controller = MotionControlType::velocity_openloop;
}

// returns a value between -maxpseed and maxspeed
attitude getAttitudeError(attitude pos, attitude dest) {
  attitude error;
  error.m_pitch = dest.m_pitch - pos.m_pitch;
  error.m_yaw = dest.m_yaw - pos.m_yaw;
  error.m_roll = dest.m_roll - pos.m_roll;

  while (error.m_pitch > 180)  error.m_pitch -= 360;
  while (error.m_pitch <= -180) error.m_pitch += 360;

  while (error.m_roll > 180)  error.m_roll -= 360;
  while (error.m_roll <= -180) error.m_roll += 360;

  while (error.m_yaw > 180)  error.m_yaw -= 360;
  while (error.m_yaw <= -180) error.m_yaw += 360;

  return error;
}

attitude normaliseToMaxspeed(attitude error) {
  error.m_yaw = linMap(error.m_yaw, -180, 180, -MAX_MOTOR_SPEED, MAX_MOTOR_SPEED);
  error.m_pitch = linMap(error.m_pitch, -180, 180, -MAX_MOTOR_SPEED, MAX_MOTOR_SPEED);
  error.m_roll = linMap(error.m_roll, -180, 180, -MAX_MOTOR_SPEED, MAX_MOTOR_SPEED);

  return error;
}

attitude getI(attitude errors[MAX_PREV_ERRORS]) {
  attitude error_avg;

  for( int i = 0; i < MAX_PREV_ERRORS; i++) {
    error_avg.m_yaw += errors[i].m_yaw;
    error_avg.m_pitch += errors[i].m_pitch;
    error_avg.m_roll += errors[i].m_roll;
  }

  error_avg.m_yaw /= MAX_PREV_ERRORS;
  error_avg.m_pitch /= MAX_PREV_ERRORS; 
  error_avg.m_roll /= MAX_PREV_ERRORS;

  return error_avg;
}

void taskPid(void *pvParameters) {
  initMotors();

  float maxVelocity = MAX_MOTOR_SPEED;
  float minVelocity = -MAX_MOTOR_SPEED;
  float reachSpeed = maxVelocity;

  // time between PID commands
  float maneouverTime = MOTOR_MANUVER_TIME;
  pidCommand command;
  attitude currentMotorVelocity;
  attitude desiredMotorVelocity;

	int prevPosIdx = 0;
	int writePosIdx = 0;

  attitude prevAttErrors[MAX_PREV_ERRORS];
  attitude prevAttitude;
  attitude currentAttitude;
  attitude desiredAttitude;
  attitude attitudeError;

  command.resetValues();
  bool always_true = true;

  TickType_t prevCommandTime = xTaskGetTickCount();
  
  while (1) {
    g_motorYaw.loopFOC();
    g_motorPitch.loopFOC();
    g_motorRoll.loopFOC();

    // reconfigure control algorithm only every x ms
    if((xTaskGetTickCount() - prevCommandTime) * portTICK_PERIOD_MS > COMMAND_UPDATE_MILLIS) {
      // Get attitude command from task communication 
      if(xSemaphoreTake(g_pidMutex, 0)) {
        if (g_pidCommand.m_name != "") {
          command = g_pidCommand;
          g_pidCommand.resetValues();

          desiredAttitude.m_pitch = command.m_value1;
          desiredAttitude.m_roll = command.m_value2;
          desiredAttitude.m_yaw = command.m_value3;
        }
        xSemaphoreGive(g_pidMutex);
      }

      prevCommandTime = xTaskGetTickCount();
      // get Current position
      // todo change from 0 to a fraction of the motor changing
      if (xSemaphoreTake(g_imuMutex, 0)){
        prevPosIdx = writePosIdx;
        prevAttErrors[prevPosIdx] = attitudeError;
        writePosIdx = (writePosIdx + 1) % MAX_PREV_ERRORS;

        prevAttitude = currentAttitude;
        currentAttitude = g_satAttitude;
        attitudeError = getAttitudeError(currentAttitude, desiredAttitude);
        xSemaphoreGive(g_imuMutex);
      }

      // ///////////////////////////////////// PID command:
      attitude proportional = normaliseToMaxspeed(attitudeError);
      attitude derivative = getAttitudeError(currentAttitude, prevAttitude);
      attitude integrative = normaliseToMaxspeed(getI(prevAttErrors));
      
      desiredMotorVelocity.m_yaw = kp *  proportional.m_yaw + 
        kd * derivative.m_yaw + 
        ki * integrative.m_yaw;

      // Serial.print("p: ");
      // Serial.println(proportional.m_yaw * kp);
      // Serial.print(", d: ");
      // Serial.print(kd * derivative.m_yaw);
      // Serial.print(", i: ");
      // Serial.println(integrative.m_yaw * ki);

      // Serial.print("desired velocity: ");
      // Serial.print(desiredMotorVelocity.m_yaw);
      // Serial.print(", p: ");
      // Serial.print(proportional.m_yaw);
      // Serial.print(", actual velocity: ");
      // Serial.println(currentMotorVelocity.m_yaw);
    }

    currentMotorVelocity.m_yaw = rampMotorUp(currentMotorVelocity.m_yaw, desiredMotorVelocity.m_yaw, maneouverTime, g_motorYaw);

    // ///////////////////////////////////// test motors:  
    // if(currentMotorVelocity.m_yaw >= maxVelocity - VELOCITY_CHANGE_AMOUNT * 2) {
    //   reachSpeed = minVelocity;
    // }
    // if(currentMotorVelocity.m_yaw <= minVelocity + VELOCITY_CHANGE_AMOUNT * 2){
    //   reachSpeed = maxVelocity;
    // }

    // currentMotorVelocity.m_yaw = rampMotorUp(currentMotorVelocity.m_yaw, reachSpeed, maneouverTime, g_motorYaw);
    // currentMotorVelocity.m_pitch = rampMotorUp(currentMotorVelocity.m_pitch, reachSpeed, maneouverTime, g_motorPitch);
    // currentMotorVelocity.m_roll = rampMotorUp(currentMotorVelocity.m_roll, reachSpeed, maneouverTime, g_motorRoll);

    // Serial.print("current motor speed: ");
    // Serial.println(currentMotorVelocity.m_yaw);
 
    // ///////////////////////////////////// command
    // Serial.print("command");
    // Serial.println(command.m_value1);
    // currentPosition.m_x = rampMotorUp(currentPosition.m_x, command.m_value1, maneouverTime, g_motorYaw);
    // Serial.print("current motor speed: ");
    // Serial.println(currentPosition.m_x);


    taskYIELD();
 }
} 
// 117 deg per second for input 1