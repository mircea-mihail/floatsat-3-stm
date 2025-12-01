#ifndef SATELLITE_POSITION
#define SATELLITE_POSITION

#include <Arduino.h>
#include <STM32FreeRTOS.h>
#include <Arduino_LSM9DS1.h>

const double MS_TO_S = 1000.0;
const float ALLOWED_ERROR_FACTOR = 2;

struct threeAxes{
    double m_x = 0; 
    double m_y = 0; 
    double m_z = 0;
};

class satellitePosition {
    TickType_t m_prevRotationMoment = 0;
    threeAxes m_rotation; // deg
    LSM9DS1Class *m_imu;

public:
    satellitePosition(LSM9DS1Class p_imu){
        m_imu = &p_imu;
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

};

#endif

