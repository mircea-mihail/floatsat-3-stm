// use sensor fusion
#ifndef SATELLITE_POSITION
#define SATELLITE_POSITION

#include <Arduino.h>
#include <STM32FreeRTOS.h>
#include <Arduino_LSM9DS1.h>
#include "SensorFusion.h"

// only have degrees between -180 and 180 for pid sake (have it propo)
#define CONVERT_DEGREES(deg) (((deg) > 180.0f) ? (- (360.0f - (deg))) : (deg))

// struct to hold three axes data
struct threeAxes{
    double m_x = 0;
    double m_y = 0;
    double m_z = 0;
};

struct attitude{
    float m_yaw = 0;
    float m_pitch = 0;
    float m_roll = 0;

    attitude& operator+=(const attitude& other);
    attitude operator+(const attitude& other) const;
    attitude& operator-=(const attitude& other);
    attitude operator-(const attitude& other) const;

    attitude& operator*=(const float& other);
    attitude operator*(const float& other) const;
};

struct attitudeState {
    attitude a;
    TickType_t ticks;
};

inline attitude operator*(int scalar, const attitude& a)
{
    return attitude{
        scalar * a.m_yaw,
        scalar * a.m_pitch,
        scalar * a.m_roll
    };
}

// mutex to protect imu readings
extern xSemaphoreHandle g_imuMutex;
extern attitudeState g_satAttitudeState;

class satellitePosition {
    // Mahony mahonyFilter;
    SF sensorFusion;
    float sfDeltaT;

    // imu sensor performance testing
    TickType_t m_testPrevMeasurementTime = 0;
    int m_testMeasurementCount = 0;
    uint64_t m_testMeasurementSumTime = 0;

    LSM9DS1Class *m_imu;

    // magnetometer is slower than gyro and acc, so i'm using prev mag reading if mag not ready
    threeAxes m_prevMagneticData;

public:
    satellitePosition(LSM9DS1Class p_imu){
        m_imu = &p_imu;
    }

    // getters
    threeAxes getPosition();

    // compute position functions
    void updateState();

    // print methods
    void printAccReading();
    void printGyroReading();
    void printMagneticField();

    // This function is to compute the time needed for 10 measurments and how it varies over time to choose the best frequency which is 200Hz
    // called getMeasurement time for acc, gyro and mag -> got ready every 51, chose 55 ms
    // called getMeasurement time for acc, gyro and mag -> got ready every 8-9 ms, chose 10ms
    void getMeasurementTime();
};

#endif