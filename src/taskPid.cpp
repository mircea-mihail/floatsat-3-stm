#include "taskPid.h"
//todo probably not in rad per second because it spun 7 times when in theory it should spin like 3 

BLDCMotor motor = BLDCMotor(14);
BLDCDriver3PWM driver = BLDCDriver3PWM(PWM1, PWM2, PWM3, MOTOR_ENABLE_PIN);

MXLEMMINGObserverSensor observer = MXLEMMINGObserverSensor(motor);

Commander command = Commander(Serial);

void holdMotorVelocity(float p_desiredVelocity, uint32_t p_timeMs) {
  TickType_t startTime = xTaskGetTickCount();

  while((xTaskGetTickCount() - startTime) < pdMS_TO_TICKS(p_timeMs)) {
    motor.move(p_desiredVelocity);
    // todo play with this to make sure you also keep comms working
    // vTaskDelay(1);
  }
}

float rampMotorUp(float p_initialVelocity, float p_desiredVelocity, uint32_t p_timeMs) {
  float velocityChangeAmount = 0.25*2;
  float rampUpTime = 50;
  TickType_t startFunctionMoment = xTaskGetTickCount();

  if(p_initialVelocity <= p_desiredVelocity) {
    while(p_initialVelocity < p_desiredVelocity) {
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
  SimpleFOCDebug::enable(&Serial);
  motor.linkSensor(&observer);
  motor.KV_rating = 128;
  driver.voltage_power_supply = 16; // change it
  driver.init();
  motor.linkDriver(&driver);
  motor.init();

  motor.controller = MotionControlType::velocity_openloop;

  float finalSpeed = 24.0;
  float currentMotorSpeed = 0;
  uint32_t maneouverTime = 50;

  while (1) {
    currentMotorSpeed = rampMotorUp(currentMotorSpeed, finalSpeed, maneouverTime);
    Serial.print("current motor speed: ");
    Serial.println(currentMotorSpeed);
  }
} 
// 117 deg per second for input 1