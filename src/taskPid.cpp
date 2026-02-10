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
#define MAX_MOTOR_SPEED 100
#define MIN_MOTOR_SPEED 0.02

#define MAX_SATELLITE_SPEED 40 // degrees per second
// #define FAST_RAMP_UP_TIME (50.0f / 2.15f)
// #define FAST_VELOCITY_CHANGE_AMOUNT (0.5f)

// loses control at 50
// #define MOTOR_SCALE_DOWN_FACTOR 4
// #define FAST_RAMP_UP_TIME (50.0f / 2.15f / MOTOR_SCALE_DOWN_FACTOR)
// #define FAST_VELOCITY_CHANGE_AMOUNT (0.5f / MOTOR_SCALE_DOWN_FACTOR)

// ms
// rad per sec
// #define VELOCITY_CHANGE_AMOUNT 0.0005
#define RAMP_UP_TIME 0.1
#define VELOCITY_CHANGE_AMOUNT 0.05/20
#define MOTOR_MANUVER_TIME RAMP_UP_TIME 
#define SLOW_VELOCITY_THRESHOLD 4

#define MAX_PREV_ERRORS 10

#define DESATURATION_PERCENT 0.97
#define PITCH_ROLL_I_THRESHOLD 0.05f
#define YAW_I_THRESHOLD 0.01f

const float kp = 0.2;
const float ki = 0.0;
const float kd = 0.0;
// const float ki = 1.0;
// const float kd = 1.0;

const float mkp = 0.09;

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
  if (fabs(v) <= MIN_MOTOR_SPEED) {
    // chat sais that 0 is too little? changed to 0.5
    p_motor.voltage_limit = 0.5;
    // p_motor.current_limit = 0;
    return;
  }

  // const float multiple = 5;
  // const float multiple = 4;
  // const float smallest_scale = 0.5 * multiple;
  // const float largest_scale = 5.5 * multiple;
  // const float exponent = 3.5;
  // const float exponent = 4.5;
  const float smallestVolts = 1;
  // todo change
  const float largestVolts = 6;
  // const float largestVolts = 20;

  float volts = linMap(fabs(v), MIN_MOTOR_SPEED, MAX_MOTOR_SPEED, smallestVolts, largestVolts);
  // Serial.print("scale: ");
  // Serial.println(scale);

  p_motor.voltage_limit = volts;
  // p_motor.current_limit = 3.0f * scale;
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

  if(p_desiredVelocity > MAX_MOTOR_SPEED) {
    p_desiredVelocity = MAX_MOTOR_SPEED;
  }

  if(p_desiredVelocity < -MAX_MOTOR_SPEED) {
    p_desiredVelocity = -MAX_MOTOR_SPEED;
  }

  float velocityChangeAmount = linMap(velocity, 0, MAX_MOTOR_SPEED, VELOCITY_CHANGE_AMOUNT, 4*VELOCITY_CHANGE_AMOUNT);
  // high performance 
  TickType_t startFunctionMoment = xTaskGetTickCount();

  if(velocity >= p_desiredVelocity - velocityChangeAmount && velocity <= p_desiredVelocity + velocityChangeAmount ) {
      p_motor.move(velocity);
      vTaskDelay(pdMS_TO_TICKS(RAMP_UP_TIME));
      return velocity;
  }

  if(velocity <= p_desiredVelocity) {
    velocity += velocityChangeAmount;
    p_motor.move(velocity);
    vTaskDelay(pdMS_TO_TICKS(RAMP_UP_TIME));
  }
  else {
    velocity -= velocityChangeAmount;
    p_motor.move(velocity);
    vTaskDelay(pdMS_TO_TICKS(RAMP_UP_TIME));
  }
  return velocity;
}

void initMotors(){
  const int powerSupplyVoltage = 12;
  const int pwmFrequency = 20000;
  const int ampLimit = 3;
  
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

// degrees per 1000 ticks (like degree per second)
attitude getAngularDerivative(attitude curr, attitude prev, TickType_t &ticks) {
  attitude velocity;

  velocity.m_pitch = (curr.m_pitch - prev.m_pitch) * 1000.0 / ticks;
  velocity.m_roll = (curr.m_roll - prev.m_roll) * 1000 / ticks;
  velocity.m_yaw = (curr.m_yaw - prev.m_yaw) * 1000 / ticks;

  return velocity;
}

attitude normaliseToValue(attitude attitude, float from, float to) {
  attitude.m_yaw = linMap(attitude.m_yaw, -from, from, -to, to);
  attitude.m_pitch = linMap(attitude.m_pitch, -from, from, -to, to);
  attitude.m_roll = linMap(attitude.m_roll, -from, from, -to, to);

  return attitude;
}

attitude getIntegrative(attitude errors[MAX_PREV_ERRORS]) {
  attitude error_avg;

  for( int i = 0; i < MAX_PREV_ERRORS; i++) {
    error_avg.m_yaw += errors[i].m_yaw;
    error_avg.m_pitch += errors[i].m_pitch;
    error_avg.m_roll += errors[i].m_roll;
  }

  return error_avg;
}

void zeroVelocityDesaturation(
  float &currentMotorVelocity,
  float &desiredMotorVelocity,
  float &desaturationDegrees,
  float &desaturationSign,
  float &prevCurrError
){
  if (currentMotorVelocity>= DESATURATION_PERCENT * MAX_MOTOR_SPEED) {
    desaturationSign= -1.0f;   
  }

  if (currentMotorVelocity<= -DESATURATION_PERCENT * MAX_MOTOR_SPEED) {
    desaturationSign= 1.0f;
  }

  // If desaturating
  if (desaturationSign!= 0.0f) {
    desaturationDegrees+= fabs(prevCurrError);
    
    desiredMotorVelocity= 0;

    if (fabs(currentMotorVelocity)<= 0.1) {
      desaturationDegrees= 0;
      desaturationSign= 0.0f;
    }
  }
}

void spin180Desaturation(
  float &currentMotorVelocity,
  float &desiredMotorVelocity,
  float &desaturationDegrees,
  float &desaturationSign,
  float &prevCurrError
){
  ////////////////////// YAW desaturation
  if (currentMotorVelocity>= DESATURATION_PERCENT * MAX_MOTOR_SPEED) {
    desaturationSign= -1.0f;   
  }

  if (currentMotorVelocity<= -DESATURATION_PERCENT * MAX_MOTOR_SPEED) {
    desaturationSign= 1.0f;
  }

  // If desaturating
  if (desaturationSign!= 0.0f) {
    desaturationDegrees+= fabs(prevCurrError);
    desiredMotorVelocity= 0;

    // spin around for 180 degrees and then try again to reach the target
    if (desaturationDegrees>= 180) {
      desaturationDegrees= 0;
      desaturationSign= 0.0f;
    }
  }
}

#define MOTOR_UPDATE_MILLIS 2

float motorRateLimitor(float desired, float current){
  float diff = desired - current;

  // limit how much we change per update
  const float MAX_STEP = 0.02;  // your constant

  if (diff > MAX_STEP)
      diff = MAX_STEP;
  else if (diff < -MAX_STEP)
      diff = -MAX_STEP;

  return current + diff;
}

void taskPid(void *pvParameters) {
  // sleep for 20 s so the sensor value can settle
  // vTaskDelay(pdMS_TO_TICKS(20000));
  // vTaskDelay(pdMS_TO_TICKS(5000));
  const float marginalSatelliteError = 0;

  initMotors();

  float maxVelocity = MAX_MOTOR_SPEED;
  float minVelocity = -MAX_MOTOR_SPEED;
  float reachSpeed = maxVelocity;

  // time between PID commands
  float maneouverTime = MOTOR_MANUVER_TIME;
  pidCommand command;
  attitude currentMotorVelocity;
  attitude desiredMotorVelocity;

  attitude currentAttitude;
  attitude desiredAttitude;
  attitude prevAttitude;

  // float rollOffset = 0;
  // float pitchOffset = 0;
  // if (xSemaphoreTake(g_imuMutex, 0)){
  //   rollOffset = -g_satAttitudeState.a.m_roll;
  //   pitchOffset = -g_satAttitudeState.a.m_pitch;

  //   xSemaphoreGive(g_imuMutex);
  // }

	int prevPosIdx = 0;
	int writePosIdx = 0;
  attitude attitudeError;
  attitude prevVelocityErrors[MAX_PREV_ERRORS];

  attitude prevSatelliteVelocity;
  attitude currentSatelliteVelocity;

  attitude desiredSatelliteVelocity;
  attitude desiredYawVelocity;
  attitude desiredPitchRollVelocity;

  attitude currentSatelliteAcceleration;

  attitude motorP;
  attitude satelliteP;
  attitude satelliteVelocityError;
  attitude prevSatelliteVelocityError;
  attitude errorRateOfChange;

  command.resetValues();
  bool always_true = true;

  TickType_t measurementTicks = 0;
  TickType_t prevMeasurementTicks = 0;
  TickType_t deltaT = 0;

  attitude desaturationSign;
  attitude desaturationDegrees;

  TickType_t lastUpdate = xTaskGetTickCount();
  
  while (1) {
    g_motorYaw.loopFOC();
    g_motorPitch.loopFOC();
    g_motorRoll.loopFOC();

    // reconfigure control algorithm right after the getting new data
    if(g_satAttitudeState.ticks != measurementTicks) {
      // Get attitude command from task communication 
      if(xSemaphoreTake(g_pidMutex, 0)) {
        if (g_pidCommand.m_name != "") {
          command = g_pidCommand;
          g_pidCommand.resetValues();
          xSemaphoreGive(g_pidMutex);

          desiredAttitude.m_pitch = command.m_value1;
          desiredAttitude.m_roll = command.m_value2;
          desiredAttitude.m_yaw = command.m_value3;
        }
        else{
          xSemaphoreGive(g_pidMutex);
        }
      }

      // get Current position
      // todo change from 0 to a fraction of the motor changing
      if (xSemaphoreTake(g_imuMutex, 0)){
        prevAttitude = currentAttitude;
        currentAttitude = g_satAttitudeState.a;

        prevMeasurementTicks = measurementTicks;
        measurementTicks = g_satAttitudeState.ticks;

        xSemaphoreGive(g_imuMutex);


        // Serial.print("pitch: ");       
        // Serial.print(currentAttitude.m_pitch);       
        // Serial.print(", roll:");       
        // Serial.print(currentAttitude.m_roll);       
        // Serial.print(", yaw:");       
        // Serial.println(currentAttitude.m_yaw);       

        deltaT = measurementTicks - prevMeasurementTicks;

        // result in degrees between -180 and 180
        attitudeError = getAttitudeError(currentAttitude, desiredAttitude);
        prevSatelliteVelocity = currentSatelliteVelocity;
        currentSatelliteVelocity = getAngularDerivative(currentAttitude, prevAttitude, deltaT);

        // ///////////////////////////////////// PID command:
        // only update pid motor values when getting new sensor data

        // if at 90 deg from desired spot, sat velocity should be 3
        desiredYawVelocity = normaliseToValue(attitudeError, 180, MAX_SATELLITE_SPEED);
        desiredPitchRollVelocity = normaliseToValue(attitudeError, 30, MAX_SATELLITE_SPEED);

        desiredSatelliteVelocity = desiredPitchRollVelocity;        
        desiredSatelliteVelocity.m_yaw = desiredYawVelocity.m_yaw;

        prevPosIdx = writePosIdx;
        prevVelocityErrors[prevPosIdx] = satelliteVelocityError;
        writePosIdx = (writePosIdx + 1) % MAX_PREV_ERRORS;

        prevSatelliteVelocityError = satelliteVelocityError;
        satelliteVelocityError = desiredSatelliteVelocity - currentSatelliteVelocity;

        errorRateOfChange = getAngularDerivative(satelliteVelocityError, prevSatelliteVelocityError, deltaT);
        // Serial.println(errorRateOfChange.m_yaw);

        // Serial.print("p: ");
        // Serial.print(kp * satelliteVelocityError.m_yaw);
        // Serial.print(", i: ");
        // Serial.println(kd * currentSatelliteAcceleration.m_yaw);

        satelliteP = satelliteVelocityError * kp;
          // kd * errorRateOfChange.m_yaw + 
          // todo try to not derivate the rate of change and just do -velocity!!
          // - kd * currentSatelliteVelocity.m_yaw + 
          // ki * 0;
          
        motorP = normaliseToValue(satelliteP, MAX_SATELLITE_SPEED, MAX_MOTOR_SPEED * mkp);
        // todo implement inner loop derivative
        // todo implement de-saturation procedure

        // change motor velocity to reach desired satellite velocity, if reached just hold it
        if(fabs(motorP.m_pitch) > YAW_I_THRESHOLD) {
          desiredMotorVelocity.m_yaw = currentMotorVelocity.m_yaw + motorP.m_yaw;
        }
        if(fabs(motorP.m_pitch) > PITCH_ROLL_I_THRESHOLD) {
          desiredMotorVelocity.m_pitch = currentMotorVelocity.m_pitch - motorP.m_pitch;
        }
        if(fabs(motorP.m_roll) > PITCH_ROLL_I_THRESHOLD) {
          desiredMotorVelocity.m_roll = currentMotorVelocity.m_roll - motorP.m_roll;
        }

        attitude prevCurrError = getAttitudeError(prevAttitude, currentAttitude);

        ////////////////////// Pitch desaturation
        zeroVelocityDesaturation(currentMotorVelocity.m_pitch, desiredMotorVelocity.m_pitch, 
          desaturationDegrees.m_pitch, desaturationSign.m_pitch, prevCurrError.m_pitch);

        zeroVelocityDesaturation(currentMotorVelocity.m_roll, desiredMotorVelocity.m_roll, 
          desaturationDegrees.m_roll, desaturationSign.m_roll, prevCurrError.m_roll);

        spin180Desaturation(currentMotorVelocity.m_yaw, desiredMotorVelocity.m_yaw, 
          desaturationDegrees.m_yaw, desaturationSign.m_yaw, prevCurrError.m_yaw);

        Serial.println(currentMotorVelocity.m_yaw);
      }
    }
    // ramp motor up consistently
    // currentMotorVelocity.m_yaw = rampMotorUp(currentMotorVelocity.m_yaw, desiredMotorVelocity.m_yaw, maneouverTime, g_motorYaw);
    // currentMotorVelocity.m_pitch = rampMotorUp(currentMotorVelocity.m_pitch, desiredMotorVelocity.m_pitch, maneouverTime, g_motorPitch);
    // currentMotorVelocity.m_roll = rampMotorUp(currentMotorVelocity.m_roll, desiredMotorVelocity.m_roll, maneouverTime, g_motorRoll);

    ///////////////////////////////////// test motors:  
    if(currentMotorVelocity.m_yaw >= maxVelocity - VELOCITY_CHANGE_AMOUNT * 2) {
      reachSpeed = minVelocity;
    }
    if(currentMotorVelocity.m_yaw <= minVelocity + VELOCITY_CHANGE_AMOUNT * 2){
      reachSpeed = maxVelocity;
    }

    if(xTaskGetTickCount() - lastUpdate > MOTOR_UPDATE_MILLIS) {
      lastUpdate = xTaskGetTickCount();
      
      // currentMotorVelocity.m_yaw = motorRateLimitor(desiredMotorVelocity.m_yaw, currentMotorVelocity.m_yaw);
      // currentMotorVelocity.m_pitch = motorRateLimitor(desiredMotorVelocity.m_pitch, currentMotorVelocity.m_pitch);
      // currentMotorVelocity.m_roll = motorRateLimitor(desiredMotorVelocity.m_roll, currentMotorVelocity.m_roll);

      currentMotorVelocity.m_yaw = motorRateLimitor(reachSpeed, currentMotorVelocity.m_yaw);
      currentMotorVelocity.m_pitch = motorRateLimitor(reachSpeed, currentMotorVelocity.m_pitch);
      currentMotorVelocity.m_roll = motorRateLimitor(reachSpeed, currentMotorVelocity.m_roll);

      setLimitsFromSpeed(currentMotorVelocity.m_yaw, g_motorYaw);
      setLimitsFromSpeed(currentMotorVelocity.m_pitch, g_motorPitch);
      setLimitsFromSpeed(currentMotorVelocity.m_roll, g_motorRoll);
    }
    
    g_motorYaw.move(currentMotorVelocity.m_yaw);
    g_motorRoll.move(currentMotorVelocity.m_roll);
    g_motorPitch.move(currentMotorVelocity.m_pitch);

    // currentMotorVelocity.m_yaw = rampMotorUp(currentMotorVelocity.m_yaw, reachSpeed, maneouverTime, g_motorYaw);
    // currentMotorVelocity.m_pitch = rampMotorUp(currentMotorVelocity.m_pitch, reachSpeed, maneouverTime, g_motorPitch);
    // currentMotorVelocity.m_roll = rampMotorUp(currentMotorVelocity.m_roll, reachSpeed, maneouverTime, g_motorRoll);

    // Serial.print("roll");
    // Serial.print(currentAttitude.m_roll);
    // Serial.print(", desired roll:");
    // Serial.print(desiredAttitude.m_roll);
    // Serial.print(", desired roll velocity:");
    // Serial.println(desiredMotorVelocity.m_roll);

    taskYIELD();
  }
} 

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