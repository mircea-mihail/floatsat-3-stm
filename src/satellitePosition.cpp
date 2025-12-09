#include "satellitePosition.h"
#include <MahonyAHRS.h>

//////////////////////////////////// GETTERS
threeAxes satellitePosition::getPosition(){
    return m_rotation;
}

//////////////////////////////////// COMPUTE POSITION




void satellitePosition::updateRotation() {
    if (m_timePerMeasurement * portTICK_PERIOD_MS < 55) {
        return;
    }
    if(m_imu->gyroscopeAvailable()){
        TickType_t currRotationMoment = xTaskGetTickCount();
       
        // compute deltaT in seconds
        double deltaT = (currRotationMoment - m_prevRotationMoment) * portTICK_PERIOD_MS / MS_TO_S;
        // read gyroscope data

        float velX, velY, velZ;
        m_imu->readGyroscope(velX, velY, velZ);

        // Mahony filter expects gyroscope data in radians/s
        float gyroScale = 3.14159f / 180.0f;

        // read accelerometer and magnetometer data

        float ax, ay, az;
        m_imu->readAcceleration(ax, ay, az);
        float mx, my, mz;
        m_imu->readMagneticField(mx, my, mz);   
        
        // Update Mahony filter
        mahonyFilter.update(velX * gyroScale, velY * gyroScale, velZ * gyroScale,
                           ax, ay, az,
                           mx, my, mz);

        // Update rotation
        // You can remove this part since mahony filter already provides orientation
        // m_rotation.m_x += velX * deltaT;
        // m_rotation.m_y += velY * deltaT;
        // m_rotation.m_z += velZ * deltaT;

        // Mahony filter gives orientation angles in degrees by using getRoll, getPitch, getYaw
        m_rotation.m_x = mahonyFilter.getRoll();
        m_rotation.m_y = mahonyFilter.getPitch();
        m_rotation.m_z = mahonyFilter.getYaw();

        // update previous time

        m_prevRotationMoment = currRotationMoment;
    }
}

/////////////////////////// PRINT METHODS

void satellitePosition::printRotation() {
    Serial.print("rotation:");
    Serial.print("x: ");
    Serial.print(m_rotation.m_x);
    Serial.print("\ty: ");
    Serial.print(m_rotation.m_y);
    Serial.print("\tz: ");
    Serial.println(m_rotation.m_z);
}

void satellitePosition::printAccReading() {
    float x, y, z;
    if(m_imu->accelerationAvailable())
    {
        m_imu->readAcceleration(x, y, z);
        Serial.print("accX: ");
        Serial.print(x);
        Serial.print("      accY: ");
        Serial.print(y);
        Serial.print("      accZ: ");
        Serial.println(z);
    }
}

void satellitePosition::printGyroReading() {
    float x, y, z;
    if(m_imu->gyroscopeAvailable())
    {
        m_imu->readGyroscope(x, y, z);
        Serial.print("gyroX: ");
        Serial.print(x);
        Serial.print("      gyroY: ");
        Serial.print(y);
        Serial.print("      gyroZ: ");
        Serial.println(z);
    }
}

void satellitePosition::printMagneticField() {
    float x, y, z;
    if(m_imu->magneticFieldAvailable())
    {
        m_imu->readMagneticField(x, y, z);
        Serial.print("magX: ");
        Serial.print(x);
        Serial.print("      magY: ");
        Serial.print(y);
        Serial.print("      magZ: ");
        Serial.println(z);
    }
}