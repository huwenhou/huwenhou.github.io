/*
 * ESP32-S3 单 Type-C 口 · 蓝牙(BLE) + USB HID iPad 象棋控制器
 * ============================================================
 * - 电脑无需切换 Wi-Fi！直接在 https://chess.huwenhou.com 点击「蓝牙连接」即可通过 Web Bluetooth 控制
 * - 已内置 iPad 截图精准归一化坐标 (0..10000): x0=3664, y0=1376, x1=8083, y1=8536
 * - BLE 协议 (Nordic UART Service):
 *     Service: 6e400001-b5a3-f393-e0a9-e50e24dcca9e
 *     RX(写):  6e400002-b5a3-f393-e0a9-e50e24dcca9e
 *     TX(通):  6e400003-b5a3-f393-e0a9-e50e24dcca9e
 *   指令格式 (ASCII):
 *     M fr fc tr tc  -> 点击起点(fr,fc) -> 延时 -> 点击终点(tr,tc) (iPad屏幕视角: 0..9行, 0..8列)
 *     T r c          -> 单点棋盘格(r,c)
 *     P x y          -> 单点归一化坐标(0..10000)
 *     R              -> 恢复默认截图精准坐标
 */

#include <Arduino.h>
#include <Preferences.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include "USB.h"
#include "USBHID.h"

// ==================== 自定义双模式 USB HID 设备 ====================
#define REPORT_ID_REL_MOUSE 1
#define REPORT_ID_ABS_MOUSE 2

static const uint8_t custom_hid_report_desc[] = {
  // Report ID 1: 相对鼠标
  0x05, 0x01, 0x09, 0x02, 0xA1, 0x01,
  0x85, REPORT_ID_REL_MOUSE,
  0x09, 0x01, 0xA1, 0x00,
  0x05, 0x09, 0x19, 0x01, 0x29, 0x03, 0x15, 0x00, 0x25, 0x01,
  0x95, 0x03, 0x75, 0x01, 0x81, 0x02,
  0x95, 0x01, 0x75, 0x05, 0x81, 0x03,
  0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x15, 0x81, 0x25, 0x7F,
  0x75, 0x08, 0x95, 0x02, 0x81, 0x06,
  0xC0, 0xC0,

  // Report ID 2: 绝对坐标指针 (0..10000)
  0x05, 0x01, 0x09, 0x02, 0xA1, 0x01,
  0x85, REPORT_ID_ABS_MOUSE,
  0x09, 0x01, 0xA1, 0x00,
  0x05, 0x09, 0x19, 0x01, 0x29, 0x03, 0x15, 0x00, 0x25, 0x01,
  0x95, 0x03, 0x75, 0x01, 0x81, 0x02,
  0x95, 0x01, 0x75, 0x05, 0x81, 0x03,
  0x05, 0x01, 0x09, 0x30, 0x09, 0x31,
  0x15, 0x00, 0x26, 0x10, 0x27,
  0x75, 0x10, 0x95, 0x02, 0x81, 0x02,
  0xC0, 0xC0
};

typedef struct __attribute__((packed)) {
  uint8_t buttons;
  uint16_t x;
  uint16_t y;
} AbsMouseReport;

class XiangqiHIDDevice : public USBHIDDevice {
public:
  USBHID hid;

  XiangqiHIDDevice() {
    static bool added = false;
    if (!added) {
      added = true;
      hid.addDevice(this, sizeof(custom_hid_report_desc));
    }
  }

  void begin() { hid.begin(); }

  uint16_t _onGetDescriptor(uint8_t *buffer) override {
    memcpy(buffer, custom_hid_report_desc, sizeof(custom_hid_report_desc));
    return sizeof(custom_hid_report_desc);
  }

  void absMove(uint16_t x, uint16_t y, uint8_t buttons = 0) {
    AbsMouseReport r = { buttons, (uint16_t)constrain(x, 0, 10000), (uint16_t)constrain(y, 0, 10000) };
    hid.SendReport(REPORT_ID_ABS_MOUSE, &r, sizeof(r));
  }

  void absTap(uint16_t x, uint16_t y) {
    absMove(x, y, 0x00);
    delay(25);
    absMove(x, y, 0x01);
    delay(50);
    absMove(x, y, 0x00);
    delay(35);
  }
};

XiangqiHIDDevice HIDDev;
Preferences prefs;

// ==================== 精准截图校准坐标 (0..10000) ====================
#define CFG_VERSION 3
#define DEF_X0 3664
#define DEF_Y0 1376
#define DEF_X1 8083
#define DEF_Y1 8536
#define DEF_DELAY 240

struct Config {
  int x0 = DEF_X0;
  int y0 = DEF_Y0;
  int x1 = DEF_X1;
  int y1 = DEF_Y1;
  int delayMs = DEF_DELAY;
} cfg;

void loadConfig() {
  prefs.begin("xqhid", true);
  int ver = prefs.getInt("ver", 0);
  if (ver == CFG_VERSION) {
    cfg.x0 = prefs.getInt("x0", DEF_X0);
    cfg.y0 = prefs.getInt("y0", DEF_Y0);
    cfg.x1 = prefs.getInt("x1", DEF_X1);
    cfg.y1 = prefs.getInt("y1", DEF_Y1);
    cfg.delayMs = prefs.getInt("delayMs", DEF_DELAY);
  }
  prefs.end();
}

void saveConfig() {
  prefs.begin("xqhid", false);
  prefs.putInt("ver", CFG_VERSION);
  prefs.putInt("x0", cfg.x0);
  prefs.putInt("y0", cfg.y0);
  prefs.putInt("x1", cfg.x1);
  prefs.putInt("y1", cfg.y1);
  prefs.putInt("delayMs", cfg.delayMs);
  prefs.end();
}

void gridToXY(int row, int col, int &outX, int &outY) {
  outX = cfg.x0 + (int)round((cfg.x1 - cfg.x0) * (col / 8.0));
  outY = cfg.y0 + (int)round((cfg.y1 - cfg.y0) * (row / 9.0));
}

// ==================== BLE GATT 服务 (Nordic UART) ====================
#define SERVICE_UUID "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
#define CHAR_RX_UUID "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
#define CHAR_TX_UUID "6e400003-b5a3-f393-e0a9-e50e24dcca9e"

BLEServer *pServer = nullptr;
BLECharacteristic *pTxChar = nullptr;
volatile bool bleConnected = false;
volatile bool needRestartAdv = false;

// 指令队列（在 loop() 中执行 HID 延时点击，避免阻塞 BLE 回调线程）
String pendingCmd = "";
portMUX_TYPE cmdMux = portMUX_INITIALIZER_UNLOCKED;

void notifyBLE(const String &msg) {
  if (bleConnected && pTxChar) {
    pTxChar->setValue(msg.c_str());
    pTxChar->notify();
  }
}

class ServerCB : public BLEServerCallbacks {
  void onConnect(BLEServer *s) override {
    bleConnected = true;
    Serial.println("[BLE] Client connected");
  }
  void onDisconnect(BLEServer *s) override {
    bleConnected = false;
    needRestartAdv = true;
    Serial.println("[BLE] Client disconnected");
  }
};

class RxCB : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *pChar) override {
    String val = pChar->getValue();
    val.trim();
    if (val.length() > 0) {
      portENTER_CRITICAL(&cmdMux);
      pendingCmd = val;
      portEXIT_CRITICAL(&cmdMux);
    }
  }
};

void processCommand(const String &cmd) {
  Serial.printf("[BLE CMD] %s\n", cmd.c_str());
  char type = cmd.charAt(0);

  if (type == 'M' || type == 'm') {
    int fr = 0, fc = 0, tr = 0, tc = 0;
    if (sscanf(cmd.c_str() + 1, "%d %d %d %d", &fr, &fc, &tr, &tc) == 4) {
      fr = constrain(fr, 0, 9); fc = constrain(fc, 0, 8);
      tr = constrain(tr, 0, 9); tc = constrain(tc, 0, 8);
      int fx, fy, tx, ty;
      gridToXY(fr, fc, fx, fy);
      gridToXY(tr, tc, tx, ty);
      HIDDev.absTap(fx, fy);
      delay(constrain(cfg.delayMs, 80, 1200));
      HIDDev.absTap(tx, ty);
      notifyBLE("OK M");
    }
  } else if (type == 'T' || type == 't') {
    int r = 0, c = 0;
    if (sscanf(cmd.c_str() + 1, "%d %d", &r, &c) == 2) {
      int x, y;
      gridToXY(constrain(r, 0, 9), constrain(c, 0, 8), x, y);
      HIDDev.absTap(x, y);
      notifyBLE("OK T");
    }
  } else if (type == 'P' || type == 'p') {
    int x = 0, y = 0;
    if (sscanf(cmd.c_str() + 1, "%d %d", &x, &y) == 2) {
      HIDDev.absTap(constrain(x, 0, 10000), constrain(y, 0, 10000));
      notifyBLE("OK P");
    }
  } else if (type == 'C' || type == 'c') {
    int x0, y0, x1, y1;
    if (sscanf(cmd.c_str() + 1, "%d %d %d %d", &x0, &y0, &x1, &y1) == 4) {
      cfg.x0 = x0; cfg.y0 = y0; cfg.x1 = x1; cfg.y1 = y1;
      saveConfig();
      notifyBLE("OK C");
    }
  } else if (type == 'R' || type == 'r') {
    cfg.x0 = DEF_X0; cfg.y0 = DEF_Y0; cfg.x1 = DEF_X1; cfg.y1 = DEF_Y1;
    cfg.delayMs = DEF_DELAY;
    saveConfig();
    notifyBLE("OK R");
  } else if (type == 'S' || type == 's') {
    char buf[96];
    snprintf(buf, sizeof(buf), "ST %d %d %d %d %d", cfg.x0, cfg.y0, cfg.x1, cfg.y1, cfg.delayMs);
    notifyBLE(String(buf));
  }
}

void setup() {
  Serial.begin(115200);
  loadConfig();
  // 写入一次最新默认版本，确保误点旧版校准也被覆盖为精准坐标
  saveConfig();

  // 1. 启动原生 USB HID (TinyUSB)
  HIDDev.begin();
  USB.productName("Xiangqi-HID-BLE");
  USB.manufacturerName("Huwenhou");
  USB.begin();

  // 2. 启动低功耗蓝牙 BLE 服务 (无需 Wi-Fi，电脑浏览器直连)
  BLEDevice::init("Xiangqi-HID");
  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new ServerCB());

  BLEService *pService = pServer->createService(SERVICE_UUID);
  pTxChar = pService->createCharacteristic(
    CHAR_TX_UUID,
    BLECharacteristic::PROPERTY_NOTIFY | BLECharacteristic::PROPERTY_READ
  );
  pTxChar->addDescriptor(new BLE2902());

  BLECharacteristic *pRxChar = pService->createCharacteristic(
    CHAR_RX_UUID,
    BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR
  );
  pRxChar->setCallbacks(new RxCB());

  pService->start();
  BLEAdvertising *pAdv = BLEDevice::getAdvertising();
  pAdv->addServiceUUID(SERVICE_UUID);
  pAdv->setScanResponse(true);
  pAdv->setMinPreferred(0x06);
  BLEDevice::startAdvertising();

  Serial.println("[READY] Xiangqi-HID BLE + USB HID started!");
}

void loop() {
  if (needRestartAdv) {
    needRestartAdv = false;
    delay(250);
    BLEDevice::startAdvertising();
    Serial.println("[BLE] Advertising restarted");
  }

  String cmd = "";
  portENTER_CRITICAL(&cmdMux);
  if (pendingCmd.length() > 0) {
    cmd = pendingCmd;
    pendingCmd = "";
  }
  portEXIT_CRITICAL(&cmdMux);

  if (cmd.length() > 0) {
    processCommand(cmd);
  }
  delay(5);
}
