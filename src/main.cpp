#include <Arduino.h>
#include <STM32FreeRTOS.h>

#include "taskCommunication.h"
#include "taskPid.h"

#define DEFAULT_TASK_PRIORITY 1
#define DEFAULT_STACK_DEPTH 128

void setup() {
  TaskHandle_t handleTaskPid = NULL;
  TaskHandle_t handleTaskCommunication = NULL;

  xTaskCreate(taskPid, "pid", DEFAULT_STACK_DEPTH, NULL, DEFAULT_TASK_PRIORITY, &handleTaskPid);
  xTaskCreate(taskCommunication, "communication", DEFAULT_STACK_DEPTH, NULL, DEFAULT_TASK_PRIORITY, &handleTaskCommunication);

  vTaskStartScheduler();
}

void loop() {
}