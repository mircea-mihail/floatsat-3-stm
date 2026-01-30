#include "taskImu.h"

void taskImu(void *pvParameters){
    // vTaskDelay(pdMS_TO_TICKS(2000));

    TwoWire imuWire(IMU_SDA, IMU_SCL);
    LSM9DS1Class imu(imuWire);

    imuWire.begin();
    imuWire.setClock(400000);

    // for (byte addr = 1; addr < 127; addr++) {
    //     imuWire.beginTransmission(addr);
    //     if(!imuWire.endTransmission()){
    //     }
    // }

    if(!imu.begin()) {
        while(true) {
            Serial.println("failed to start imu");
            taskYIELD();
        }
    }
    satellitePosition satPos(imu);

    TickType_t lastPrint = 0;

    while(true) {
        satPos.updateState();

        // code for finding out how long it takes to have gyro, acceleration and magnetometer readings ready
        // satPos.getMeasurementTime();

        // if((xTaskGetTickCount() - lastPrint) * portTICK_PERIOD_MS  > 2000)
        // {
        //     lastPrint = xTaskGetTickCount();
        //     satPos.printRotation();
        // }
        taskYIELD();
    }
}