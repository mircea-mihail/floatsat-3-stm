#include "taskImu.h"

void taskImu(void *pvParameters){
    vTaskDelay(pdMS_TO_TICKS(2000));

    TwoWire imuWire(IMU_SDA, IMU_SCL);
    LSM9DS1Class imu(imuWire);

    imuWire.begin();
    imuWire.setClock(400000);

    // Serial.println("Scanning I2C...");
    for (byte addr = 1; addr < 127; addr++) {
        imuWire.beginTransmission(addr);
        if(!imuWire.endTransmission()){
            // Serial.print("available address");
            // Serial.println(addr);
        }
    }

    if(!imu.begin()) {
        while(true) {
            // Serial.println("failed to start imu");
            taskYIELD();
        }
    }
    satellitePosition satPos(imu);

    TickType_t lastPrint = 0;

    while(true) {
        satPos.updateState();

        // Serial.print(g_imuData.m_x);
        // Serial.print(" ");
        // Serial.print(g_imuData.m_y);
        // Serial.print(" ");
        // Serial.println(g_imuData.m_z);

        //satPos.getMeasurementTime();

        // if((xTaskGetTickCount() - lastPrint) * portTICK_PERIOD_MS  > 2000)
        // {
        //     lastPrint = xTaskGetTickCount();
        //     satPos.printRotation();
        // }
        taskYIELD();
    }
}