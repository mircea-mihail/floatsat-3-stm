#include "satellitePosition.h"

//////////////////////////////////// COMPUTE POSITION
void satellitePosition::updateState() {
    // const float gyroScale = 3.14159f / 180.0f;

    if(m_imu->gyroscopeAvailable() && m_imu->accelerationAvailable()){
        TickType_t currStateMoment = xTaskGetTickCount();
       
        float gx, gy, gz;
        m_imu->readGyroscope(gx, gy, gz);

        float ax, ay, az;
        m_imu->readAcceleration(ax, ay, az);
        
        float mx, my, mz;

        // if magnetometer data not available feed stale values to keep high update rate to the algorithm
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

        // to match the refference frame of the filter gx and gy must be flipped
        sfDeltaT = sensorFusion.deltatUpdate();
        sensorFusion.MadgwickUpdate(-DEG_TO_RAD * gx, -DEG_TO_RAD * gy, DEG_TO_RAD * gz, ax, ay, az, mx, my, mz, sfDeltaT);

        if (g_imuMutex != NULL) {
            if (xSemaphoreTake(g_imuMutex, 0)){
                g_satAttitude.m_yaw = CONVERT_DEGREES(sensorFusion.getYaw());
                g_satAttitude.m_pitch = CONVERT_DEGREES(sensorFusion.getPitch());
                g_satAttitude.m_roll = CONVERT_DEGREES(sensorFusion.getRoll());

                // g_satAttitude.m_yaw = sensorFusion.getYaw();
                // g_satAttitude.m_pitch = sensorFusion.getPitch();
                // g_satAttitude.m_roll = sensorFusion.getRoll();

                xSemaphoreGive(g_imuMutex);
            }
        }
    }
}

/////////////////////////// PRINT METHODS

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