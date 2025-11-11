#include "taskPid.h"

void taskPid(void *pvParameters) {
  pinMode(LED, OUTPUT);

  while(1) {
    digitalWrite(LED, HIGH);
    vTaskDelay(1000);

    digitalWrite(LED, LOW);
    vTaskDelay(1000);
  }
}