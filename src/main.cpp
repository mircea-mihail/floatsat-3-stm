#include <Arduino.h>
#include <STM32FreeRTOS.h>

#include "taskCommunication.h"
#include "taskPid.h"
#include "taskImu.h"

#define DEFAULT_TASK_PRIORITY 1
#define DEFAULT_STACK_DEPTH 2048 

void setup() {
  Serial.begin(SERIAL_BAUD_RATE);

  TaskHandle_t handleTaskPid = NULL;
  TaskHandle_t handleTaskCommunication = NULL;
  TaskHandle_t handleTaskImu = NULL;

  xTaskCreate(taskPid, "pid", DEFAULT_STACK_DEPTH, NULL, DEFAULT_TASK_PRIORITY, &handleTaskPid);
  xTaskCreate(taskCommunication, "communication", DEFAULT_STACK_DEPTH, NULL, DEFAULT_TASK_PRIORITY, &handleTaskCommunication);
  xTaskCreate(taskImu, "imu", 8192, NULL, DEFAULT_TASK_PRIORITY, &handleTaskImu);

  vTaskStartScheduler();

  // Wire.setClock(400000);
  // delay(2000);

  // Serial.println("Scanning I2C...");
  // for (byte addr = 1; addr < 127; addr++) {
  //     Wire.beginTransmission(addr);
  //     Serial.println(Wire.endTransmission());
  // }
}

void loop() {
  delay(1000);
}