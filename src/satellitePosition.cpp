#include "satellitePosition.h"
#include <MahonyAHRS.h>

//////////////////////////////////// COMPUTE POSITION
void satellitePosition::updateState() {
    if (xTaskGetTickCount() < m_prevStateMoment + pdMS_TO_TICKS(MAHONY_UPDATE_FREQ)) {
        return;
    }
    if(m_imu->gyroscopeAvailable() && m_imu->accelerationAvailable()){
        TickType_t currStateMoment = xTaskGetTickCount();
       
        float velX, velY, velZ;
        m_imu->readGyroscope(velX, velY, velZ);

        // Mahony filter expects gyroscope data in radians/s
        float gyroScale = 3.14159f / 180.0f;

        // read accelerometer and magnetometer data
        float ax, ay, az;
        m_imu->readAcceleration(ax, ay, az);
        
        float mx, my, mz;
        // use the magnetic field as a low pass and update the filter with only new acceleration and gyro data
        if(m_imu->magneticFieldAvailable()){
            m_imu->readMagneticField(mx, my, mz);  
            m_prevMagneticData.m_x = mx;
            m_prevMagneticData.m_y = my;
            m_prevMagneticData.m_z = mz;
        } else {
            mx = m_prevMagneticData.m_x;
            my = m_prevMagneticData.m_y;
            mz = m_prevMagneticData.m_z;
        }
        
        // Update Mahony filter
        mahonyFilter.update(velX * gyroScale, velY * gyroScale, velZ * gyroScale,
            ax, ay, az,
            mx, my, mz);

        // applying the mutex to protect imu readings
        if (g_imuMutex != NULL) {
            if (xSemaphoreTake(g_imuMutex, MAHONY_UPDATE_FREQ/2)){
                g_imuData.m_x = mahonyFilter.getRoll();
                g_imuData.m_y = mahonyFilter.getPitch();
                g_imuData.m_z = mahonyFilter.getYaw();

                xSemaphoreGive(g_imuMutex);
            }
        }

        m_prevStateMoment = currStateMoment;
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