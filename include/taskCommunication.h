#ifndef TASK_COMMUNICATION
#define TASK_COMMUNICATION

#include <Arduino.h>
#include <STM32FreeRTOS.h>
#include <HardwareSerial.h>

void taskCommunication(void *pvParameters);

#endif