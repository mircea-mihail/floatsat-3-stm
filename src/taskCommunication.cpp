#include "taskCommunication.h"

void taskCommunication(void *pvParameters) {
  Serial2.begin(SERIAL_BAUD_RATE); // RX: PA3   TX: PA2
  //JAD Test
  
  char character;
  String message = "";
  while(1) {
    if(Serial2.available()) {
      character = Serial2.read();
      message += character;

      if(character == '\n') {
        // Serial.println(message);
        message = "";
      }
    }
  }
}