#ifndef SATELLITE_POSITION
#define SATELLITE_POSITION

#include <Arduino.h>
#include <STM32FreeRTOS.h>
#include <Arduino_LSM9DS1.h>
#include <MahonyAHRS.h>

#define MAHONY_UPDATE_FREQ 10

const double MS_TO_S = 1000.0;
const float ALLOWED_ERROR_FACTOR = 2;

// mutex to protect imu readings
extern xSemaphoreHandle g_imuMutex;

// struct to hold three axes data
struct threeAxes{
    double m_x = 0;
    double m_y = 0;
    double m_z = 0;
};

extern threeAxes g_imuData;

class satellitePosition {
    Mahony mahonyFilter;
    float m_freq = MAHONY_UPDATE_FREQ;
    float m_timePerMeasurement = MAHONY_UPDATE_FREQ;

    TickType_t m_testPrevMeasurementTime = 0;
    int m_testMeasurementCount = 0;
    uint64_t m_testMeasurementSumTime = 0;

    TickType_t m_prevStateMoment = 0;
    threeAxes m_rotation; // deg
    LSM9DS1Class *m_imu;

    threeAxes m_imuData;
    threeAxes m_prevMagneticData;

public:
    satellitePosition(LSM9DS1Class p_imu){
        m_imu = &p_imu;
        mahonyFilter.begin(m_freq); 
    }

    // getters
    threeAxes getPosition();

    // compute position functions
    void updateState();

    // print mothods
    void printRotation();
    void printAccReading();
    void printGyroReading();
    void printMagneticField();
    // This function is to compute the time needed for 10 measurments and how it varies over time to choose the best frequency which is 200Hz

    // called getMeasurement time for acc, gyro and mag -> got ready every 51, chose 55 ms
    // called getMeasurement time for acc, gyro and mag -> got ready every 8-9 ms, chose 10ms
    void getMeasurementTime() {
        if(m_imu->accelerationAvailable() && m_imu->gyroscopeAvailable()) {
            float ax, ay, az;
            m_imu->readAcceleration(ax, ay, az);
            float gx, gy, gz;
            m_imu->readGyroscope(gx, gy, gz);
            // float mx, my, mz;
            // m_imu->readMagneticField(mx, my, mz);

            m_testMeasurementCount++;

            TickType_t currTime = xTaskGetTickCount();
            uint64_t deltaT = (currTime - m_testPrevMeasurementTime) * portTICK_PERIOD_MS;

            m_testMeasurementSumTime += deltaT;
            // after each 10 measurements print avg measurement time to check if frequency is varying

            m_testPrevMeasurementTime = currTime;

            if (m_testMeasurementCount % 10 == 0) {
                double avgMeasurementTime = m_testMeasurementSumTime / 10.0; // Adjusted to calculate average over 10 measurements
                Serial.print("The current Tick Count is: ");
                Serial.println(currTime);
                
                Serial.print("Avg Measurement Time for ");
                Serial.println(avgMeasurementTime,6);
                Serial.print("Previous Measurement Time: ");
                Serial.println(m_testPrevMeasurementTime);

                m_testMeasurementSumTime = 0; 

                if (m_testMeasurementCount == 100) {
                    m_testMeasurementCount = 0;
                }
            }
        }
    }
};

#endif

