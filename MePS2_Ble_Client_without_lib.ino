#include <Arduino.h>
#include <NimBLEDevice.h>
#include <pins_arduino.h>
struct JoystickConfig
{
    int min;      // 物理最小值 (例如 0)
    int mid;      // 物理中位值 (例如 2048)
    int max;      // 物理最大值 (例如 4095)
    int deadzone; // 死区范围 (例如 100)
} config;

/**
 * @brief 将摇杆原始值转换为 -1.0 到 1.0 的标准游戏输入
 */


uint8_t buffer[10];
#ifdef ESP32S3_DEVBOARD
const int dspin = 7; // 串行数据输入
const int plpin = 5; // 并入串出控制端,pl为低电平时，数据从D0-D1 读入寄存器，高电平时，每个时钟脉冲上升沿读取数据
const int cppin = 6; // 时钟
const int JOYSTICK_RX = A2, JOYSTICK_RY = A5, JOYSTICK_LX = A3, JOYSTICK_LY = A4;

#else
const int dspin = 9; // 串行数据输入
const int plpin = 6; // 并入串出控制端,pl为低电平时，数据从D0-D1 读入寄存器，高电平时，每个时钟脉冲上升沿读取数据
const int cppin = 7; // 时钟
const int JOYSTICK_RX = P2, JOYSTICK_RY = P5, JOYSTICK_LX = P3, JOYSTICK_LY = P4;
#endif
const int ledPin = 12; // 指示灯
enum
{
    JOYSTICK_R1 = 3,
    JOYSTICK_R2 = 1,
    JOYSTICK_SELECT = 4,
    JOYSTICK_XSHAPED = 5,
    JOYSTICK_TRIANGLE = 2,
    JOYSTICK_ROUND = 6,
    JOYSTICK_SQUARE = 0,
    JOYSTICK_BUTTON_R = 7,
    JOYSTICK_UP = 8,
    JOYSTICK_RIGHT = 9,
    JOYSTICK_LEFT = 10,
    JOYSTICK_DOWN = 11,
    JOYSTICK_L2 = 12,
    JOYSTICK_L1 = 13,
    JOYSTICK_BUTTON_L = 14,
    JOYSTICK_START = 15,
};

static const NimBLEAdvertisedDevice *advDevice;
static bool doConnect = false;
static bool connected = false;
/** 扫描时间（以毫秒为单位），0 = 永远扫描 */
static uint32_t scanTimeMs = 5000;
/**服务和特征UUID */
NimBLERemoteService *pSvc = nullptr;
NimBLERemoteCharacteristic *pChr = nullptr;

class ClientCallbacks : public NimBLEClientCallbacks
{
    /* 连接到远程设备 */
    void onConnect(NimBLEClient *pClient) override { Serial.printf("Connected\n"); }

    /* 断开连接 */
    void onDisconnect(NimBLEClient *pClient, int reason) override
    {
        Serial.printf("%s Disconnected, reason = %d - Starting scan\n", pClient->getPeerAddress().toString().c_str(), reason);
        NimBLEDevice::getScan()->start(scanTimeMs, false, true);
    }

} clientCallbacks;

/** 定义一个类来处理收到扫描事件时的回调 */
class ScanCallbacks : public NimBLEScanCallbacks
{
    /* 扫描到设备 */
    void onResult(const NimBLEAdvertisedDevice *advertisedDevice) override
    {
        Serial.printf("Advertised Device found: %s\n", advertisedDevice->toString().c_str());
        String devName = advertisedDevice->getName().c_str();
        Serial.printf("Device Name: %s\n", devName.c_str());
        if (devName.startsWith("Makeblock_LE"))
        {
            Serial.printf("Found Our Service\n");
            /** 连接前停止扫描 */
            NimBLEDevice::getScan()->stop();
            /** 将设备引用保存在全局中供客户端使用*/
            advDevice = advertisedDevice;
            /** 立即准备连接 */
            doConnect = true;
        }
    }

    /** 完成扫描后重新启动扫描 */
    void onScanEnd(const NimBLEScanResults &results, int reason) override
    {
        Serial.printf("Scan Ended, reason: %d, device count: %d; Restarting scan\n", reason, results.getCount());
        NimBLEDevice::getScan()->start(scanTimeMs, false, true);
    }
} scanCallbacks;


/** Handles the provisioning of clients and connects / interfaces with the server */
bool connectToServer()
{
    NimBLEClient *pClient = nullptr;

    /** 检查我们是否有应该首先重用的客户端 **/
    if (NimBLEDevice::getCreatedClientCount())
    {
        /**
         *当我们已经知道这个设备的特殊情况下，我们发送 false 作为
         *connect() 中的第二个参数用于防止刷新服务数据库。
         *这可以节省大量时间和电力。
         */
        pClient = NimBLEDevice::getClientByPeerAddress(advDevice->getAddress());
        if (pClient)
        {
            if (!pClient->connect(advDevice, false))
            {
                Serial.printf("Reconnect failed\n");
                return false;
            }
            Serial.printf("Reconnected client\n");
        }
        else
        {
            /**
             *我们还没有知道该设备的客户，
             *检查我们可以使用的已断开连接的客户端。
             */
            pClient = NimBLEDevice::getDisconnectedClient();
        }
    }

    /** 没有客户端可以重用？创建一个新的。 */
    if (!pClient)
    {
        if (NimBLEDevice::getCreatedClientCount() >= NIMBLE_MAX_CONNECTIONS)
        {
            Serial.printf("Max clients reached - no more connections available\n");
            return false;
        }

        pClient = NimBLEDevice::createClient();

        Serial.printf("New client created\n");

        pClient->setClientCallbacks(&clientCallbacks, false);
        /**
         *这些设置对于 3 个客户端来说是安全的，可以可靠地连接，如果您的客户端较少，则可以更快
         *连接。超时应为间隔的倍数，最小为 100ms。
         *最小间隔：12 *1.25ms = 15，最大间隔：12 *1.25ms = 15，0延迟，150 *10ms = 1500ms超时
         */
        pClient->setConnectionParams(12, 12, 0, 150);

        /** 连接超时（毫秒），默认为 30000。 */
        pClient->setConnectTimeout(5 * 1000);

        if (!pClient->connect(advDevice))
        {
            /** 创建了客户端但连接失败，不需要保留，因为它没有数据 */
            NimBLEDevice::deleteClient(pClient);
            Serial.printf("Failed to connect, deleted client\n");
            return false;
        }
    }

    if (!pClient->isConnected())
    {
        if (!pClient->connect(advDevice))
        {
            Serial.printf("Failed to connect\n");
            return false;
        }
    }

    Serial.printf("Connected to:mac:%s , RSSI: %d\n", pClient->getPeerAddress().toString().c_str(), pClient->getRssi());

    pSvc = pClient->getService("FFE1");
    /* 获取服务 */
    if (pSvc)
    {
        pChr = pSvc->getCharacteristic("FFE3");

        // 获取特征
        if (pChr)
        {
            if (pChr->canWrite())
            {
                connected = true;
                digitalWrite(ledPin, HIGH); // 连接成功指示灯点亮
            }
            else
            {
                connected = false;
                digitalWrite(ledPin, LOW);
            }
        }
    }
    else
    {
        Serial.printf("FFE1 service not found.\n");
        connected = false;
        digitalWrite(ledPin, LOW);
        return false;
    }

    Serial.printf("Done with this device!\n");
    return true;
}

void setup()
{
    Serial.begin(115200);
    pinMode(plpin, OUTPUT);
    pinMode(cppin, OUTPUT);
    pinMode(dspin, INPUT);
    pinMode(ledPin, OUTPUT);
    analogReadResolution(8);

    Serial.printf("Starting NimBLE Client\n");
    NimBLEDevice::init("esp32s3");

    /** 可选：设置发射功率 */
    NimBLEDevice::setPower(3); /** 3dbm */
    NimBLEScan *pScan = NimBLEDevice::getScan();

    /** 设置扫描事件发生时调用的回调，不重复 */
    pScan->setScanCallbacks(&scanCallbacks, false);

    /** 设置扫描间隔（频率）和窗口（多长时间）（以毫秒为单位） */
    pScan->setInterval(100);
    pScan->setWindow(100);
    pScan->setActiveScan(true);

    /** 开始扫描广告 */
    pScan->start(scanTimeMs);
    Serial.printf("Scanning for peripherals\n");
}

void loop()
{
    uint16_t value = Read165();
    if (doConnect)
    {
        doConnect = false;
        connectToServer();
    }
    if (connected)
    {
        pkgBuffer(buffer, value);
        pChr->writeValue(buffer, 10);//发送数据
    }

}
uint16_t Read165()
{
    digitalWrite(plpin, LOW);
    delayMicroseconds(15);
    digitalWrite(plpin, HIGH);
    delayMicroseconds(15);
    uint16_t ret = 0x00;

    for (int i = 15; i >= 0; i--)
    {
        if (digitalRead(dspin) == HIGH)
            bitSet(ret, i);
        digitalWrite(cppin, HIGH);
        delayMicroseconds(15);
        digitalWrite(cppin, LOW);
        delayMicroseconds(15);
    }

    return (ret);
}
void pkgBuffer(uint8_t *_buffer, uint16_t value)
{
    // 数据包格式：
    _buffer[0] = 0xff;
    _buffer[1] = 0x55;
    // 摇杆数据
    config.min = 0;
    config.mid = 140;
    config.max = 255;
    config.deadzone = 15;
    _buffer[2] = calibration(analogRead(A3), config);

    config.min = 23;
    config.mid = 140;
    config.max = 255;
    config.deadzone = 15;
    _buffer[4] = calibration(analogRead(A4), config);

    config.min = 0;
    config.mid = 139;
    config.max = 255;
    config.deadzone = 15;
    _buffer[6] = calibration(analogRead(A2), config);

    config.min = 20;
    config.mid = 140;
    config.max = 255;
    config.deadzone = 15;
    _buffer[8] = calibration(analogRead(A5), config);

    bitWrite(_buffer[3], 0, !bitRead(value, JOYSTICK_R1));
    bitWrite(_buffer[3], 1, !bitRead(value, JOYSTICK_R2));
    bitWrite(_buffer[3], 2, !bitRead(value, JOYSTICK_L1));
    bitWrite(_buffer[3], 3, !bitRead(value, JOYSTICK_L2));
    bitWrite(_buffer[3], 5, !bitRead(value, JOYSTICK_BUTTON_L));

    bitWrite(_buffer[5], 0, !bitRead(value, JOYSTICK_TRIANGLE));
    bitWrite(_buffer[5], 1, !bitRead(value, JOYSTICK_XSHAPED));
    bitWrite(_buffer[5], 2, !bitRead(value, JOYSTICK_SQUARE));
    bitWrite(_buffer[5], 3, !bitRead(value, JOYSTICK_ROUND));
    bitWrite(_buffer[5], 4, !bitRead(value, JOYSTICK_START));

    bitWrite(_buffer[7], 0, !bitRead(value, JOYSTICK_UP));
    bitWrite(_buffer[7], 1, !bitRead(value, JOYSTICK_DOWN));
    bitWrite(_buffer[7], 2, !bitRead(value, JOYSTICK_LEFT));
    bitWrite(_buffer[7], 3, !bitRead(value, JOYSTICK_RIGHT));
    bitWrite(_buffer[7], 4, !bitRead(value, JOYSTICK_SELECT));
    bitWrite(_buffer[7], 5, !bitRead(value, JOYSTICK_BUTTON_R));

    // 校验信息
    _buffer[9] = _buffer[2] + _buffer[3] + _buffer[4] + _buffer[5] + _buffer[6] + _buffer[7] + _buffer[8];
}
float calibration(int val, JoystickConfig config)
{
    val = constrain(val, config.min, config.max); // 限幅
    int offset = val - config.mid;                // 计算偏移量
    if (abs(offset) <= config.deadzone)           // 死区处理
        return 128;
    if (offset > 0) // 正向处理
    {
        int range = (config.max - config.mid) - config.deadzone;                    // 有效范围
        return 128 + (uint8_t)((float)(offset - config.deadzone) / range * 127.0f); // 映射到128-255
    }
    else
    {
        int range = (config.mid - config.min) - config.deadzone;
        return 127 - (uint8_t)((float)(abs(offset) - config.deadzone) / range * 127.0f); // 映射到0-127
    }
}