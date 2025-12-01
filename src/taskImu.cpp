#include "taskImu.h"

const double MS_TO_S = 1000.0;

struct threeAxes{
    double m_x = 0; 
    double m_y = 0; 
    double m_z = 0;
};

class satellitePosition {
    threeAxes m_gyroErrors;

    TickType_t m_prevRotationMoment = 0;
    threeAxes m_rotation; // deg
    LSM9DS1Class *m_imu;

public:

    satellitePosition(LSM9DS1Class p_imu){
        m_imu = &p_imu;
    }

    void updateRotation() {
        if(m_imu->gyroscopeAvailable()){
            TickType_t m_currRotationMoment = xTaskGetTickCount();
            double deltaT = (m_currRotationMoment - m_prevRotationMoment) * portTICK_PERIOD_MS / MS_TO_S;

            float velX, velY, velZ;
            m_imu->readGyroscope(velX, velY, velZ);
            velX -= m_gyroErrors.m_x;
            velY -= m_gyroErrors.m_y;
            velZ -= m_gyroErrors.m_z;
            m_rotation.m_x += velX * deltaT;
            m_rotation.m_y += velY * deltaT;
            m_rotation.m_z += velZ * deltaT;

            m_prevRotationMoment = m_currRotationMoment;
        }
    }
    
    void computeGyroErrors() {
        int samples = 5000;
        int actualSamples = samples;
        for (int i = 0; i < samples; i++) {
            float x, y, z;
            if(m_imu->gyroscopeAvailable()) {
                m_imu->readGyroscope(x, y, z);

                m_gyroErrors.m_x += x;
                m_gyroErrors.m_y += y;
                m_gyroErrors.m_z += z;
            }
            else {
                actualSamples --;
            }

        }
        m_gyroErrors.m_x /= actualSamples;
        m_gyroErrors.m_y /= actualSamples;
        m_gyroErrors.m_z /= actualSamples;
    }

    void printRotation()
    {
        Serial.println("sat pos:");
        Serial.print("x: ");
        Serial.print(m_rotation.m_x);
        Serial.print("y: ");
        Serial.print(m_rotation.m_y);
        Serial.print("z: ");
        Serial.print(m_rotation.m_z);
    }


    void printAccReading() {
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

    void printGyroReading() {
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

    void printMagneticField() {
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
};

void taskImu(void *pvParameters){
    vTaskDelay(pdMS_TO_TICKS(2000));

    TwoWire imuWire(IMU_SDA, IMU_SCL);
    LSM9DS1Class imu(imuWire);

    imuWire.begin();
    imuWire.setClock(400000);

    Serial.println("Scanning I2C...");
    for (byte addr = 1; addr < 127; addr++) {
        imuWire.beginTransmission(addr);
        if(!imuWire.endTransmission()){
            Serial.print("available address");
            Serial.println(addr);
        }
    }

    if(!imu.begin()) {
        while(true) {
            Serial.println("failed to start imu");
        }
    }
    satellitePosition satPos(imu);

    TickType_t lastPrint = 0;
    satPos.computeGyroErrors();
    while(true) {
        satPos.updateRotation();

        if((xTaskGetTickCount() - lastPrint) * portTICK_PERIOD_MS  > 2000)
        {
            lastPrint = xTaskGetTickCount();
            satPos.printRotation();

        }
    }
}