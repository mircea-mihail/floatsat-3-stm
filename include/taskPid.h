#ifndef TASK_PID
#define TASK_PID

#include <Arduino.h>
#include <STM32FreeRTOS.h>

#define LED PC13

void taskPid(void *pvParameters);

#endif 