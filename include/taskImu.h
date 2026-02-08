#ifndef TASK_IMU_H
#define TASK_IMU_H

#include <Arduino.h>
#include <STM32FreeRTOS.h>
#include <SPI.h> // SPI library included for SparkFunLSM9DS1
#include <Wire.h> // I2C library included for SparkFunLSM9DS1
#include <Arduino_LSM9DS1.h>
#include "satellitePosition.h"

#define IMU_SDA PB3
#define IMU_SCL PB10

#define LSM9DS1_M   0x1E // Would be 0x1C if SDO_M is LOW
#define LSM9DS1_AG  0x6B // Would be 0x6A if SDO_AG is LOW

extern attitudeState g_satAttitudeState;

// takes 20 s to get stable values
void taskImu(void *pvParameters);

#endif