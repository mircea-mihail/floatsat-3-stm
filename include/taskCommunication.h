#ifndef TASK_COMMUNICATION
#define TASK_COMMUNICATION

#include <Arduino.h>
#include <STM32FreeRTOS.h>
#include <HardwareSerial.h>

#define SERIAL_BAUD_RATE 115200

void taskCommunication(void *pvParameters);

#endif