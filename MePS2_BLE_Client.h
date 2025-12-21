#ifndef MePS2_BLE_Client_H
#define MePS2_BLE_Client_H

#include <Arduino.h>
#include <NimBLEDevice.h>

/** 摇杆物理参数配置结构体 [cite: 1-3] */
struct JoystickConfig
{
    int min;      // 物理最小值
    int mid;      // 物理中位值
    int max;      // 物理最大值
    int deadzone; // 死区范围
};

/** 按钮位偏移定义 [cite: 18] */
enum
{
    JOY_R2 = 1,
    JOY_R1 = 3,
    JOY_SELECT = 4,

    JOY_XSHAPED = 5,
    JOY_TRIANGLE = 2,
    JOY_ROUND = 6,
    JOY_SQUARE = 0,

    JOY_BUTTON_R = 7,
    JOY_UP = 8,
    JOY_RIGHT = 9,
    JOY_LEFT = 10,
    JOY_DOWN = 11,
    JOY_L2 = 12,
    JOY_L1 = 13,
    JOY_BUTTON_L = 14,
    JOY_START = 15
};

class MePS2_BLE_Client
{
public:
    /**
     * @param ds 串行数据输入引脚 (74HC165 DS) [cite: 15-17]
     * @param pl 并入串出控制引脚 (74HC165 PL) [cite: 16-17]
     * @param cp 时钟引脚 (74HC165 CP) [cite: 16-17]
     */
    MePS2_BLE_Client(int ds, int pl, int cp, int joystick_rx, int joystick_ry, int joystick_lx, int joystick_ly);

    /** 初始化蓝牙和引脚模式 [cite: 49-52] */
    void begin(const char *deviceName = "esp32s3");

    /** 主循环处理函数：处理连接、扫描和数据发送 [cite: 57-59] */
    void update();

    /** 检查当前是否已连接到服务器 [cite: 45] */
    bool isConnected() const { return _connected; }

    // 静态成员用于回调访问
    static const NimBLEAdvertisedDevice *advDevice;
    static bool doConnect;

private:
    // 硬件引脚
    int _dspin, _plpin, _cppin, _joystick_rx, _joystick_ry, _joystick_lx, _joystick_ly;

    // 状态标志
    bool _connected = false;
    uint8_t _buffer[10]; // 数据传输缓冲 [cite: 15]

    // BLE 相关对象
    NimBLERemoteCharacteristic *_pChr = nullptr;

    // 内部逻辑方法
    uint16_t read165();                                    // 读取移位寄存器 [cite: 60-62]
    void pkgBuffer(uint16_t btnValue);                     // 组装数据包 [cite: 63-75]
    float calibration(int val, JoystickConfig config); // 线性映射与死区处理 [cite: 4-15]
    bool connectToServer();                                // 执行 BLE 连接逻辑 [cite: 32-48]
};

#endif
