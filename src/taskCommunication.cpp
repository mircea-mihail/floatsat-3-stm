#include "taskCommunication.h"

void taskCommunication(void *pvParameters) {
  Serial.begin(9600);
  int counter = 0;
  while(1) {
    vTaskDelay(1200);
    Serial.println(counter);
    counter ++;
  }
}