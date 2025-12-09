#ifndef SATELLITE_POSITION
#define SATELLITE_POSITION

#include <Arduino.h>
#include <STM32FreeRTOS.h>
#include <Arduino_LSM9DS1.h>
#include <MahonyAHRS.h>

const double MS_TO_S = 1000.0;
const float ALLOWED_ERROR_FACTOR = 2;

struct threeAxes{
    double m_x = 0;
    double m_y = 0;
    double m_z = 0;
};

class satellitePosition {
    Mahony mahonyFilter;
    TickType_t m_prevMeasurementTime = 0;
    int m_measurementCount = 0;
    uint64_t m_measurementSumTime = 0;

    TickType_t m_prevRotationMoment = 0;
    threeAxes m_rotation; // deg
    LSM9DS1Class *m_imu;

public:
    satellitePosition(LSM9DS1Class p_imu){
        float freq = 200.0f; // default frequency
        m_imu = &p_imu;
        mahonyFilter.begin(freq); // assuming initial sample frequency of 100 Hz
        // You can check it later and update if needed
    }

    // getters
    threeAxes getPosition();

    // compute position functions
    void updateRotation();

    // print mothods
    void printRotation();
    void printAccReading();
    void printGyroReading();
    void printMagneticField();
    // This function is to compute the time needed for 10 measurments and how it varies over time to choose the best frequency which is 200Hz

    
    void getMeasurementTime() {
        // time measurement
        if(m_imu->accelerationAvailable() && m_imu->gyroscopeAvailable() && m_imu->magneticFieldAvailable()) {
            // ACTUALLY READ THE ACC GYRO AND MAGNETIC FIELD
            float ax, ay, az;
            m_imu->readAcceleration(ax, ay, az);
            float gx, gy, gz;
            m_imu->readGyroscope(gx, gy, gz);
            float mx, my, mz;
            m_imu->readMagneticField(mx, my, mz);
            // increase measurement counter
            m_measurementCount++;

            TickType_t currTime = xTaskGetTickCount();
            uint64_t deltaT = (currTime - m_prevMeasurementTime) * portTICK_PERIOD_MS;

            m_measurementSumTime += deltaT;
            // after each 10 measurements print avg measurement time to check if frequency is varying

            m_prevMeasurementTime = currTime;

            // Check and print average measurement time for each batch of 10, 20, ..., 100 measurements
            if (m_measurementCount % 10 == 0) {
                double avgMeasurementTime = m_measurementSumTime / 10.0; // Adjusted to calculate average over 10 measurements
                Serial.print("The current Tick Count is: ");
                Serial.println(currTime);
                
                Serial.print("Avg Measurement Time for ");
                Serial.println(avgMeasurementTime,6);
                Serial.print("Previous Measurement Time: ");
                Serial.println(m_prevMeasurementTime);
                m_measurementSumTime = 0; 

                if (m_measurementCount == 100) {
                    m_measurementCount = 0; // Reset the counter after 100 measurements
                }
            }
        }
    }
};

#endif

