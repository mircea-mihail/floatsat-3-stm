#ifndef TASK_PID
#define TASK_PID

#define MOTOR_ENABLE_PIN PB4
#define PWM1 PA8
#define PWM2 PA9
#define PWM3 PA10

#include <Arduino.h>
#include <STM32FreeRTOS.h>
#include <SimpleFOC.h>
#include <SimpleFOCDrivers.h>
#include "encoders/MXLEMMING_observer/MXLEMMINGObserverSensor.h"

extern BLDCMotor motor;
extern BLDCDriver3PWM driver;
extern LowsideCurrentSense currentSense;

void doMotor(char *cmd);
void taskPid(void *pvParameters);
// void taskCalc();

#endif 