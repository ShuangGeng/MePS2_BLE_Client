/*用esp32或者microbit 模拟 makeblock 蓝牙手柄发射端程序 */
#include "MePS2_BLE_Client.h"

// 引脚配置
#ifdef LABPLUS_MPYTHON
const int DS = P9, PL = P6, CP = P7;
const int JOYSTICK_RX = P2, JOYSTICK_RY = P5, JOYSTICK_LX = P3, JOYSTICK_LY = P4;
#else
const int DS = 9, PL = 6, CP = 7;
const int JOYSTICK_RX = A2, JOYSTICK_RY = A5, JOYSTICK_LX = A3, JOYSTICK_LY = A4;

#endif

// 创建手柄对象
MePS2_BLE_Client controller(DS, PL, CP, JOYSTICK_RX, JOYSTICK_RY, JOYSTICK_LX, JOYSTICK_LY);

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