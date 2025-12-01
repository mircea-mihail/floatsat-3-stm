#include "taskPid.h"

BLDCMotor motor = BLDCMotor(14);
BLDCDriver3PWM driver = BLDCDriver3PWM(PWM1, PWM2, PWM3, MOTOR_ENABLE_PIN);

MXLEMMINGObserverSensor observer = MXLEMMINGObserverSensor(motor);

Commander command = Commander(Serial);

void doMotor(char *cmd)
{
  command.motor(&motor, cmd);
}

void taskPid(void *pvParameters)
{

  SimpleFOCDebug::enable(&Serial);

  motor.linkSensor(&observer);

  motor.KV_rating = 128;

  driver.voltage_power_supply = 12.6; // change it
  driver.init();
  motor.linkDriver(&driver);
  motor.init();

  Serial.println("Starting open-loop...");

  
  motor.controller = MotionControlType::velocity_openloop;
  float startup_speed = 2.0; // rad/s
  float final_speed = 5.0;

  // FOR SPEED RAMP UP
  uint32_t t0 = millis();
  while (millis() - t0 < 10000)
  {
    t0 +=0.05;
    motor.loopFOC();// might not need this as we are not using foc comment it and see if motors still moves
    motor.move(startup_speed);
    vTaskDelay(pdMS_TO_TICKS(2));
  }

  // float target_velocity = 5;

  while (1)
  {
    motor.loopFOC(); //same as above foc
    motor.move(final_speed);    //need to set it for in response to imu data.
    vTaskDelay(pdMS_TO_TICKS(2));
  }
} 