#ifndef TASK_PID
#define TASK_PID

#define M1_ENABLE PB4
#define M1_PWM1 PA8
#define M1_PWM2 PA9
#define M1_PWM3 PA10

// switched enable with pwm 3 and now works?
#define M2_ENABLE PA5       // 28 
#define M2_PWM1 PA1         // 26
#define M2_PWM2 PA0         // 27
#define M2_PWM3 PB5         // 25

#define M3_ENABLE PA6
#define M3_PWM1 PB6 //Try these pins    
#define M3_PWM2 PB7
#define M3_PWM3 PB8

#include <Arduino.h>
#include <STM32FreeRTOS.h>
#include <SimpleFOC.h>
#include <SimpleFOCDrivers.h>
#include <deque>
#include "taskCommunication.h"
#include "satellitePosition.h"
// #include "encoders/MXLEMMING_observer/MXLEMMINGObserverSensor.h"

extern BLDCMotor motor;
extern BLDCDriver3PWM driver;
extern LowsideCurrentSense currentSense;

extern xSemaphoreHandle g_imuMutex;
extern attitudeState g_satAttitudeState;

void taskPid(void *pvParameters);
// void taskCalc();

#endif 