#include "taskCommunication.h"

#define SERIAL_BAUD_RATE 115200

#define TX_SERIAL PA9
#define RX_SERIAL PA10

void taskCommunication(void *pvParameters) {
  Serial.begin(SERIAL_BAUD_RATE);
  Serial2.begin(9600); // RX: PA3   TX: PA2
  
  String message = "";
  Serial.println("receiving a message");
  while(1) {
    if(Serial2.available()) {
      message = Serial2.readStringUntil('\n');
      Serial.println(message);
    }
  }
}