#include "taskCommunication.h"

// IMPORTANT - Right now the motor_value struct is only accessible here. I am working on making it glabal so taskPid.cpp can access it. Logic will be the same.
extern pidCommand g_pidCommand;
extern xSemaphoreHandle g_pidMutex;

void taskCommunication(void *pvParameters)
{
  Serial2.begin(SERIAL_BAUD_RATE); // RX: PA3   TX: PA2

  char character;
  int count = 0;
  String message = "";
  pidCommand command;

  attitudeState espTxCommand;
  TickType_t prevTime = 0;

  Serial.print("Ready to receive commands");
  // "abc_90.0_80.0_21.0-" "state_0.0_0.0_0.0-" --type of message 
  while (1) {
    if (Serial2.available()) {
      character = Serial2.read();
      if (character != '_' && character != '\n') // ignores '_' and '\n'. Append only data characters.
        message += character;

      if (character == '_')
      {
        if (count == 0) {
          command.m_name = message;
          message = "";
          count++;
        }
        else if (count == 1) {
          command.m_value1 = atof(message.c_str());
          message = "";
          count++;
        }
        else if (count == 2) {
          command.m_value2 = atof(message.c_str());
          message = "";
          count++;
        }
      }

      if (character == '~') {
        command.m_value3 = atof(message.c_str());
        message = "";
        count = 0;
        // Serial.print(command.m_name);
        // Serial.print(" ");
        // Serial.print(command.m_value1);
        // Serial.print(" ");
        // Serial.print(command.m_value2);
        // Serial.print(" ");
        // Serial.println(command.m_value3);

        if (xSemaphoreTake(g_pidMutex, portMAX_DELAY)) {
          g_pidCommand = command;
          xSemaphoreGive(g_pidMutex);
        }
        command.resetValues();
      }
    }

    // Serial.println("Sending...");
    TickType_t startTime1 = xTaskGetTickCount();

    // if ((startTime1 - prevTime) >= pdMS_TO_TICKS(125))
    if ((startTime1 - prevTime) >= pdMS_TO_TICKS(200))
    {
      prevTime = startTime1;

      if (xSemaphoreTake(g_imuMutex, portMAX_DELAY)) // may need to edit blocktime
      {
        espTxCommand = g_satAttitudeState;

        xSemaphoreGive(g_imuMutex);

        Serial2.print("imu_");
        Serial2.print(espTxCommand.a.m_pitch, 3);
        Serial2.print("_");
        Serial2.print(espTxCommand.a.m_roll, 3);
        Serial2.print("_");
        Serial2.print(espTxCommand.a.m_yaw, 3);
        Serial2.print("_");
        Serial2.print(espTxCommand.ticks);
        Serial2.print("~");
      }
      // Serial2.write((uint8_t *)&espTxCommand.m_value1, sizeof(espTxCommand.m_value1)); try this--> no need Serial.print() is fine.
      // Serial2.write((uint8_t *)&espTxCommand.m_value2, sizeof(espTxCommand.m_value2));
      // Serial2.write((uint8_t *)&espTxCommand.m_value3, sizeof(espTxCommand.m_value3));

      // vTaskDelay(pdMS_TO_TICKS(10));
      // Serial2.write("t");
    }

    taskYIELD();
  }
}

// message = yaw45
// m_command =yaw
// m_value =
// state_90.1_46_33