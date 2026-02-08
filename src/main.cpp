#include <Arduino.h>
#include <STM32FreeRTOS.h>

#include "taskCommunication.h"
#include "taskPid.h"
#include "taskImu.h"

#define DEFAULT_TASK_PRIORITY 1
#define DEFAULT_STACK_DEPTH 2048 

// mutex for imu 
xSemaphoreHandle g_imuMutex;
attitudeState g_satAttitudeState;

xSemaphoreHandle g_pidMutex;
pidCommand g_pidCommand;

void setup() {
  Serial.begin(SERIAL_BAUD_RATE);

  pinMode(M1_ENABLE, INPUT);
  digitalWrite(M3_ENABLE, LOW);
  pinMode(M2_ENABLE, INPUT);
  digitalWrite(M3_ENABLE, LOW);
  pinMode(M3_ENABLE, INPUT);
  digitalWrite(M3_ENABLE, LOW);

  TaskHandle_t handleTaskPid = NULL;
  TaskHandle_t handleTaskCommunication = NULL;
  TaskHandle_t handleTaskImu = NULL;

  // create mutex for imu
  g_imuMutex = xSemaphoreCreateMutex();
  g_pidMutex = xSemaphoreCreateMutex();

  xTaskCreate(taskPid, "pid", DEFAULT_STACK_DEPTH, NULL, DEFAULT_TASK_PRIORITY, &handleTaskPid);
  xTaskCreate(taskCommunication, "communication", DEFAULT_STACK_DEPTH, NULL, DEFAULT_TASK_PRIORITY, &handleTaskCommunication);
  xTaskCreate(taskImu, "imu", 8192, NULL, DEFAULT_TASK_PRIORITY, &handleTaskImu);

  vTaskStartScheduler();
}

void loop() {
  vTaskDelete(NULL);
}