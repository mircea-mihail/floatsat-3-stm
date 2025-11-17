#include "taskCommunication.h"

#define SERIAL_BAUD_RATE 115200

void taskCommunication(void *pvParameters) {
  Serial.begin(SERIAL_BAUD_RATE);
  Serial2.begin(SERIAL_BAUD_RATE); // RX: PA3   TX: PA2
  
  char character;
  String message = "";
  while(1) {
    if(Serial2.available()) {
      character = Serial2.read();
      message += character;

      if(character == '\n') {
        Serial.print("the message is: ");
        Serial.println(message);
        Serial.println("and this is it");
        message = "";
      }
    }
  }
}