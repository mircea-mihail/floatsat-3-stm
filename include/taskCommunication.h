#ifndef TASK_COMMUNICATION
#define TASK_COMMUNICATION

#include <Arduino.h>
#include <STM32FreeRTOS.h>
#include <HardwareSerial.h>
#include "satellitePosition.h"

#define SERIAL_BAUD_RATE 115200

// make them double
// rename values to x y z
struct pidCommand {
  String m_name = "";
  float m_value1 = 0;
  float m_value2 = 0;
  float m_value3 = 0;

  void resetValues() {
    m_name = "";
    m_value1 = 0;
    m_value2 = 0;
    m_value3 = 0;
  }
};

void taskCommunication(void *pvParameters);

#endif