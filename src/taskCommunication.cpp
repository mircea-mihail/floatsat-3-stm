#include "taskCommunication.h"

struct commands_
{
  String State_value;
  float V1_value;
  float V2_value;
  float V3_value;
};

// IMPORTANT - Right now the motor_value struct is only accessible here. I am working on making it glabal so taskPid.cpp can access it. Logic will be the same.

void taskCommunication(void *pvParameters)
{
  Serial2.begin(SERIAL_BAUD_RATE); // RX: PA3   TX: PA2
  // JAD Test

  char character;
  int count = 0;
  String message = "";
  commands_ motor_value;
  while (1)
  {

    if (Serial2.available())
    {
      character = Serial2.read();
      if (character != '_' && character != '\n') // ignores '_' and '\n'. Append only data characters.
        message += character;

      // "abc_90.0_80.0_21.0\n" "state_0.0_0.0_0.0" --type of message 
      
      if (character == '_')
      {
        if (count == 0)
        {
          motor_value.State_value = message;
          message = "";
          count++;
        }
        else if (count == 1)
        {
          motor_value.V1_value = atof(message.c_str());
          message = "";
          count++;
        }
        else if (count == 2)
        {
          motor_value.V2_value = atof(message.c_str());
          message = "";
          count++;
        }
      }

      if (character == '\n')
      {
        motor_value.V3_value = atof(message.c_str());
        message = "";
        count = 0;
        Serial.println("EOM"); // For debuging, comment it in the end.
      }
    }
    taskYIELD();
  }
}

// message = yaw45
// m_command =yaw
// m_value =
// state_90.1_46_33