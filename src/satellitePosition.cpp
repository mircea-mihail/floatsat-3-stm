#include "satellitePosition.h"

//////////////////////////////////// GETTERS
threeAxes satellitePosition::getPosition(){
    return m_rotation;
}

//////////////////////////////////// COMPUTE POSITION

void satellitePosition::updateRotation() {
    if(m_imu->gyroscopeAvailable()){
        TickType_t m_currRotationMoment = xTaskGetTickCount();
        double deltaT = (m_currRotationMoment - m_prevRotationMoment) * portTICK_PERIOD_MS / MS_TO_S;

        float velX, velY, velZ;
        m_imu->readGyroscope(velX, velY, velZ);
        
        m_rotation.m_x += velX * deltaT;
        m_rotation.m_y += velY * deltaT;
        m_rotation.m_z += velZ * deltaT;

        m_prevRotationMoment = m_currRotationMoment;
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