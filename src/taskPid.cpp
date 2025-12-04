#include "taskPid.h"
//todo probably not in rad per second because it spun 7 times when in theory it should spin like 3 

BLDCMotor motor = BLDCMotor(14);
BLDCDriver3PWM driver = BLDCDriver3PWM(PWM1, PWM2, PWM3, MOTOR_ENABLE_PIN);

MXLEMMINGObserverSensor observer = MXLEMMINGObserverSensor(motor);

Commander command = Commander(Serial);

void doMotor(char *cmd) {
  command.motor(&motor, cmd);
}

void holdMotorVelocity(float p_desiredVelocity, uint32_t p_timeMs) {
  TickType_t startTime = xTaskGetTickCount();

  while((xTaskGetTickCount() - startTime) * portTICK_PERIOD_MS < p_timeMs) {
    motor.move(p_desiredVelocity);
  }
}

void rampMotorUp(float p_initialVelocity, float p_desiredVelocity) {
  float velocityChangeAmount = 0.25;
  float rampUpTime = 200;

  if(p_initialVelocity <= p_desiredVelocity) {
    while(p_initialVelocity < p_desiredVelocity) {
      holdMotorVelocity(p_initialVelocity, rampUpTime);
        p_initialVelocity += velocityChangeAmount;
    }
  }
  else {
    while(p_initialVelocity >= p_desiredVelocity) {
      holdMotorVelocity(p_initialVelocity, rampUpTime);
        p_initialVelocity -= velocityChangeAmount;
    }
  }
}

void taskPid(void *pvParameters) {

  SimpleFOCDebug::enable(&Serial);

  motor.linkSensor(&observer);

  motor.KV_rating = 128;

  driver.voltage_power_supply = 12.6; // change it
  driver.init();
  motor.linkDriver(&driver);
  motor.init();

  Serial.println("Starting open-loop...");

  
  motor.controller = MotionControlType::velocity_openloop;

  // FOR SPEED RAMP UP
  float initSpeed = 0.0;
  float finalSpeed = 4.0;
  float deltaSpeedRadpS = 2;
  // rampMotorUp(deltaSpeedRadpS);
  rampMotorUp(0, 4);
  holdMotorVelocity(4, 10000);

  // float target_velocity = 5;

  while (1) {
    vTaskDelay(pdMS_TO_TICKS(2));
  }
} 