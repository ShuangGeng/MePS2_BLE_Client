/*用esp32或者microbit 模拟 makeblock 蓝牙手柄发射端程序 */
#include "MePS2_BLE_Client.h"

// 引脚配置 
#ifdef ESP32S3_DEVBOARD
const int DS = 7, PL = 5, CP = 6;
#else
const int DS = 9, PL = 6, CP = 7;
#endif

// 创建手柄对象
MePS2_BLE_Client controller(DS, PL, CP);

void setup()
{
    Serial.begin(115200);
    // 初始化并设置蓝牙广播名
    controller.begin("esp32s3_joystick");
}

void loop()
{
 
    controller.update();
  
}