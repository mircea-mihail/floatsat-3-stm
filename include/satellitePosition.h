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
    int measuremnetCount = 0;
    uint64_t measurementSum = 0;

    TickType_t m_prevRotationMoment = 0;
    threeAxes m_rotation; // deg
    LSM9DS1Class *m_imu;

public:
    satellitePosition(LSM9DS1Class p_imu){
        float freq = 100.0f; // default frequency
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

    int getMeasurementTime() {
        // time measurement
        if(m_imu->accelerationAvailable() && m_imu->gyroscopeAvailable() && m_imu->magneticFieldAvailable()) {
            // ACTUALLY READ THE ACC GYRO AND MAGNETIC FIELD

            //inclrease  measurement counter
            measurementSum ++;

            TickType_t currTime = xTaskGetTickCount();
            double deltaT = (measurementSum - m_prevMeasurementTime) * portTICK_PERIOD_MS / MS_TO_S;

            // after 10 measurements print avg measurement time
            if(measurementSum == 10) {
                measurementSum = 0;
            }
        }
    }
};

#endif

