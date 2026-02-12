#include "satellitePosition.h"

float wrapTo180(float deg)
{
    deg = fmodf(deg, 360.0f);   // wrap into (-360, 360)

    if (deg > 180.0f)
        deg -= 360.0f;
    else if (deg <= -180.0f)
        deg += 360.0f;

    return deg;
}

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
        // sensorFusion.MadgwickUpdate(-DEG_TO_RAD * gx, -DEG_TO_RAD * gy, DEG_TO_RAD * gz, ax, ay, az, mx, my, mz, sfDeltaT);
        sensorFusion.MahonyUpdate(-DEG_TO_RAD * gx, -DEG_TO_RAD * gy, DEG_TO_RAD * gz, ax, ay, az, sfDeltaT);

        if (g_imuMutex != NULL) {
            if (xSemaphoreTake(g_imuMutex, 0)){
                g_satAttitudeState.a.m_yaw = wrapTo180(sensorFusion.getYaw());
                g_satAttitudeState.a.m_pitch = wrapTo180(sensorFusion.getPitch());
                g_satAttitudeState.a.m_roll = wrapTo180(sensorFusion.getRoll());
                g_satAttitudeState.ticks = xTaskGetTickCount();

                // g_satAttitude.m_yaw = sensorFusion.getYaw();
                // g_satAttitude.m_pitch = sensorFusion.getPitch();
                // g_satAttitude.m_roll = sensorFusion.getRoll();

                xSemaphoreGive(g_imuMutex);
            }
        }
    }
}

/////////////////////////// test sensor

void satellitePosition::getMeasurementTime() {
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

attitude& attitude::operator+=(const attitude& other)
{
    m_yaw   += other.m_yaw;
    m_pitch += other.m_pitch;
    m_roll  += other.m_roll;
    return *this;
}

attitude attitude::operator+(const attitude& other) const
{
    attitude result = *this;
    result += other;
    return result;
}

attitude& attitude::operator-=(const attitude& other)
{
    m_yaw   -= other.m_yaw;
    m_pitch -= other.m_pitch;
    m_roll  -= other.m_roll;
    return *this;
}

attitude attitude::operator-(const attitude& other) const
{
    attitude result = *this;
    result -= other;
    return result;
}

attitude& attitude::operator*=(const float& other) {
    m_yaw   *= other;
    m_pitch *= other;
    m_roll  *= other;

    return *this;
}
 
attitude attitude::operator*(const float& other) const {
    attitude result = *this;
    result *= other;
    return result;
}