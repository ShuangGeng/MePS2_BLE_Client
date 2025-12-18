#include "MePS2_BLE_Client.h"

// 静态成员初始化 [cite: 19]
const NimBLEAdvertisedDevice *MePS2_BLE_Client::advDevice = nullptr;
bool MePS2_BLE_Client::doConnect = false;

// 辅助限幅宏 [cite: 1]
#define CLAMP(val, min, max) ((val) < (min) ? (min) : ((val) > (max) ? (max) : (val)))

// --- BLE 回调类定义 ---
class MyClientCallbacks : public NimBLEClientCallbacks
{
    void onConnect(NimBLEClient *pClient) override { Serial.println("Connected"); }
    void onDisconnect(NimBLEClient *pClient, int reason) override
    {
        Serial.printf("Disconnected, reason = %d - Restarting scan\n", reason);
        NimBLEDevice::getScan()->start(5000, false, true); // [cite: 22-23]
    }
};

class MyScanCallbacks : public NimBLEScanCallbacks
{
    void onResult(const NimBLEAdvertisedDevice *advertisedDevice) override
    {
        if (advertisedDevice->getName().find("Makeblock_LE") != std::string::npos)
        {                                            // [cite: 24]
            NimBLEDevice::getScan()->stop();         // [cite: 25]
            MePS2_BLE_Client::advDevice = advertisedDevice; // [cite: 26]
            MePS2_BLE_Client::doConnect = true;             // [cite: 27]
        }
    }
};

static MyClientCallbacks clientCB;
static MyScanCallbacks scanCB;

// --- 类成员方法 ---

MePS2_BLE_Client::MePS2_BLE_Client(int ds, int pl, int cp) : _dspin(ds), _plpin(pl), _cppin(cp) {}

void MePS2_BLE_Client::begin(const char *deviceName)
{
    pinMode(_plpin, OUTPUT);
    pinMode(_cppin, OUTPUT);
    pinMode(_dspin, INPUT);
    analogReadResolution(8); // 设置为8位分辨率以匹配 0-255 [cite: 49]

    NimBLEDevice::init(deviceName); // [cite: 49]
    NimBLEDevice::setPower(3);      // [cite: 50]

    NimBLEScan *pScan = NimBLEDevice::getScan();
    pScan->setScanCallbacks(&scanCB, false); // [cite: 51]
    pScan->setInterval(100);
    pScan->setWindow(100);
    pScan->setActiveScan(true);
    pScan->start(5000); // [cite: 52]
    Serial.printf("Scanning for peripherals\n");
}

float MePS2_BLE_Client::processAxis(int raw_val, JoystickConfig config)
{
    raw_val = CLAMP(raw_val, config.raw_min, config.raw_max); // [cite: 4]
    int offset = raw_val - config.raw_mid;                    // [cite: 5]
    if (abs(offset) <= config.deadzone)
        return 0.0f; // [cite: 6]

    if (offset > 0)
    {
        int range = (config.raw_max - config.raw_mid) - config.deadzone;
        return (range <= 0) ? 0.0f : (float)(offset - config.deadzone) / range; // [cite: 11]
    }
    else
    {
        int range = (config.raw_mid - config.raw_min) - config.deadzone;
        return (range <= 0) ? 0.0f : -1.0f * ((float)(abs(offset) - config.deadzone) / range); // [cite: 14]
    }
}

uint16_t MePS2_BLE_Client::read165()
{
    digitalWrite(_plpin, LOW);
    delayMicroseconds(15);
    digitalWrite(_plpin, HIGH);
    delayMicroseconds(15);
    uint16_t ret = 0;
    for (int i = 15; i >= 0; i--)
    { // [cite: 60]
        if (digitalRead(_dspin) == HIGH)
            bitSet(ret, i);
        digitalWrite(_cppin, HIGH);
        delayMicroseconds(15);
        digitalWrite(_cppin, LOW);
        delayMicroseconds(15);
    }
    return ret; // [cite: 62]
}

void MePS2_BLE_Client::pkgBuffer(uint16_t value)
{
    _buffer[0] = 0xff;
    _buffer[1] = 0x55; // [cite: 63]
    JoystickConfig cfg;
    cfg.deadzone = 15;

    // 映射四个通道 (LX:A3, LY:A4, RX:A2, RY:A5) [cite: 17, 64-69]
    auto mapAxis = [&](int pin, int min, int mid, int max)
    {
        cfg.raw_min = min;
        cfg.raw_mid = mid;
        cfg.raw_max = max;
        float r = processAxis(analogRead(pin), cfg);
        return (uint8_t)map(r * 100, -100, 100, 0, 255);
    };

    _buffer[2] = mapAxis(A3, 0, 140, 255);  // LX
    _buffer[4] = mapAxis(A4, 23, 140, 255); // LY
    _buffer[6] = mapAxis(A2, 0, 139, 255);  // RX
    _buffer[8] = mapAxis(A5, 20, 140, 255); // RY

    // 按钮映射逻辑 [cite: 71-74]
    _buffer[3] = 0;
    bitWrite(_buffer[3], 0, !bitRead(value, JOY_R1));
    bitWrite(_buffer[3], 1, !bitRead(value, JOY_R2));
    bitWrite(_buffer[3], 2, !bitRead(value, JOY_L1));
    bitWrite(_buffer[3], 3, !bitRead(value, JOY_L2));
    bitWrite(_buffer[3], 5, !bitRead(value, JOY_BUTTON_L));

    _buffer[5] = 0;
    bitWrite(_buffer[5], 0, !bitRead(value, JOY_TRIANGLE));
    bitWrite(_buffer[5], 1, !bitRead(value, JOY_XSHAPED));
    bitWrite(_buffer[5], 2, !bitRead(value, JOY_SQUARE));
    bitWrite(_buffer[5], 3, !bitRead(value, JOY_ROUND));
    bitWrite(_buffer[5], 4, !bitRead(value, JOY_START));

    _buffer[7] = 0;
    bitWrite(_buffer[7], 0, !bitRead(value, JOY_UP));
    bitWrite(_buffer[7], 1, !bitRead(value, JOY_DOWN));
    bitWrite(_buffer[7], 2, !bitRead(value, JOY_LEFT));
    bitWrite(_buffer[7], 3, !bitRead(value, JOY_RIGHT));
    bitWrite(_buffer[7], 4, !bitRead(value, JOY_SELECT));
    bitWrite(_buffer[7], 5, !bitRead(value, JOY_BUTTON_R));

    // 校验和 [cite: 75]
    _buffer[9] = _buffer[2] + _buffer[3] + _buffer[4] + _buffer[5] + _buffer[6] + _buffer[7] + _buffer[8];
}

bool MePS2_BLE_Client::connectToServer()
{
    NimBLEClient *pClient = nullptr;
    if (NimBLEDevice::getCreatedClientCount())
    {
        pClient = NimBLEDevice::getClientByPeerAddress(advDevice->getAddress()); // [cite: 33]
        if (pClient && !pClient->connect(advDevice, false))
            pClient = nullptr;
    }

    if (!pClient)
    {
        pClient = NimBLEDevice::createClient();
        pClient->setClientCallbacks(&clientCB, false); // [cite: 38]
        pClient->setConnectionParams(12, 12, 0, 150);  // [cite: 39]
        if (!pClient->connect(advDevice))
        {
            NimBLEDevice::deleteClient(pClient);
            return false;
        }
    }

    NimBLERemoteService *pSvc = pClient->getService("FFE1"); // [cite: 43]
    if (pSvc)
    {
        _pChr = pSvc->getCharacteristic("FFE3"); // [cite: 44]
        if (_pChr && _pChr->canWrite())
        {
            _connected = true; // [cite: 45]
            return true;
        }
    }
    _connected = false;
    return false;
}

void MePS2_BLE_Client::update()
{
    uint16_t btnVal = read165();
    if (doConnect)
    {
        doConnect = false;
        connectToServer(); // [cite: 58]
    }
    if (_connected && _pChr)
    {
        pkgBuffer(btnVal);
        _pChr->writeValue(_buffer, 10); // [cite: 59]
    }
}
