/*
 * Seeed Studio XIAO ESP32-C3 · 双路低功耗蓝牙 (BLE HID 鼠标连 iPad + BLE UART 连电脑网页)
 * ====================================================================================
 * 特点：全无线！只需给 XIAO ESP32-C3 任意 USB 口供电（插充电头/充电宝/电脑/iPad 均可）：
 *  1. 蓝牙通道 A (BLE HID 绝对鼠标)：iPad「设置 → 蓝牙」配对 "Xiangqi-HID-C3"（开启辅助触控）
 *  2. 蓝牙通道 B (Nordic UART BLE)：电脑 Chrome/Edge 打开 chess.huwenhou.com 点「🔗 连接蓝牙」选 "Xiangqi-HID-C3"
 *  3. 支持双主机同时在线：第一个设备连上后自动继续广播，供第二个设备连接！
 *  4. 同时保留 USB 串口 115200 指令兼容，方便调试。
 */

#include <Arduino.h>
#include <Preferences.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <BLEHIDDevice.h>
#include <BLESecurity.h>

#define REPORT_ID_ABS_MOUSE 1

// Nordic UART Service UUID (与 chess.huwenhou.com Web Bluetooth 完全一致)
#define UART_SERVICE_UUID "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
#define UART_CHAR_RX_UUID "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
#define UART_CHAR_TX_UUID "6e400003-b5a3-f393-e0a9-e50e24dcca9e"

// 标准 HID 绝对坐标鼠标描述符 (0..10000)
static const uint8_t hid_report_map[] = {
  0x05, 0x01,        // Usage Page (Generic Desktop)
  0x09, 0x02,        // Usage (Mouse)
  0xA1, 0x01,        // Collection (Application)
  0x85, REPORT_ID_ABS_MOUSE,
  0x09, 0x01,        //   Usage (Pointer)
  0xA1, 0x00,        //   Collection (Physical)
  0x05, 0x09,        //     Usage Page (Button)
  0x19, 0x01,        //     Usage Minimum (1)
  0x29, 0x03,        //     Usage Maximum (3)
  0x15, 0x00,        //     Logical Minimum (0)
  0x25, 0x01,        //     Logical Maximum (1)
  0x95, 0x03,        //     Report Count (3)
  0x75, 0x01,        //     Report Size (1)
  0x81, 0x02,        //     Input (Data,Var,Abs)
  0x95, 0x01,        //     Report Count (1)
  0x75, 0x05,        //     Report Size (5)
  0x81, 0x03,        //     Input (Const,Var,Abs)
  0x05, 0x01,        //     Usage Page (Generic Desktop)
  0x09, 0x30,        //     Usage (X)
  0x09, 0x31,        //     Usage (Y)
  0x15, 0x00,        //     Logical Minimum (0)
  0x26, 0x10, 0x27,  //     Logical Maximum (10000)
  0x75, 0x10,        //     Report Size (16)
  0x95, 0x02,        //     Report Count (2)
  0x81, 0x02,        //     Input (Data,Var,Abs)
  0xC0,              //   End Collection
  0xC0               // End Collection
};

typedef struct __attribute__((packed)) {
  uint8_t buttons;
  uint16_t x;
  uint16_t y;
} AbsMouseReport;

BLEServer *pServer = nullptr;
BLEHIDDevice *hid = nullptr;
BLECharacteristic *inputMouse = nullptr;
BLECharacteristic *pTxChar = nullptr;

volatile int connCount = 0;
volatile bool needRestartAdv = false;

String pendingCmd = "";
portMUX_TYPE cmdMux = portMUX_INITIALIZER_UNLOCKED;

Preferences prefs;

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
  prefs.begin("xqhidc3", true);
  if (prefs.getInt("ver", 0) == CFG_VERSION) {
    cfg.x0 = prefs.getInt("x0", DEF_X0);
    cfg.y0 = prefs.getInt("y0", DEF_Y0);
    cfg.x1 = prefs.getInt("x1", DEF_X1);
    cfg.y1 = prefs.getInt("y1", DEF_Y1);
    cfg.delayMs = prefs.getInt("delayMs", DEF_DELAY);
  }
  prefs.end();
}

void saveConfig() {
  prefs.begin("xqhidc3", false);
  prefs.putInt("ver", CFG_VERSION);
  prefs.putInt("x0", cfg.x0);
  prefs.putInt("y0", cfg.y0);
  prefs.putInt("x1", cfg.x1);
  prefs.putInt("y1", cfg.y1);
  prefs.putInt("delayMs", cfg.delayMs);
  prefs.end();
}

void notifyBLE(const String &msg) {
  if (connCount > 0 && pTxChar) {
    pTxChar->setValue(msg.c_str());
    pTxChar->notify();
  }
}

void sendAbsReport(uint16_t x, uint16_t y, uint8_t buttons) {
  if (connCount <= 0 || !inputMouse) return;
  AbsMouseReport r = {
    buttons,
    (uint16_t)constrain(x, 0, 10000),
    (uint16_t)constrain(y, 0, 10000)
  };
  inputMouse->setValue((uint8_t *)&r, sizeof(r));
  inputMouse->notify();
}

void bleAbsTap(uint16_t x, uint16_t y) {
  sendAbsReport(x, y, 0x00);
  delay(28);
  sendAbsReport(x, y, 0x01);
  delay(55);
  sendAbsReport(x, y, 0x00);
  delay(40);
}

void gridToXY(int row, int col, int &outX, int &outY) {
  outX = cfg.x0 + (int)round((cfg.x1 - cfg.x0) * (col / 8.0));
  outY = cfg.y0 + (int)round((cfg.y1 - cfg.y0) * (row / 9.0));
}

class DualServerCB : public BLEServerCallbacks {
  void onConnect(BLEServer *s) override {
    connCount = s->getConnectedCount();
    Serial.printf("[BLE] Connected! Total centrals = %d\n", connCount);
    // 关键：支持 iPad + 电脑双连接！未满 2 台设备时自动继续广播
    if (connCount < 2) {
      needRestartAdv = true;
    }
  }
  void onDisconnect(BLEServer *s) override {
    connCount = s->getConnectedCount();
    Serial.printf("[BLE] Disconnected. Remaining centrals = %d\n", connCount);
    needRestartAdv = true;
  }
};

class UartRxCB : public BLECharacteristicCallbacks {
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
  if (cmd.length() == 0) return;
  Serial.printf("[CMD] %s\n", cmd.c_str());
  char type = cmd.charAt(0);
  if (type == 'M' || type == 'm') {
    int fr = 0, fc = 0, tr = 0, tc = 0;
    if (sscanf(cmd.c_str() + 1, "%d %d %d %d", &fr, &fc, &tr, &tc) == 4) {
      fr = constrain(fr, 0, 9); fc = constrain(fc, 0, 8);
      tr = constrain(tr, 0, 9); tc = constrain(tc, 0, 8);
      int fx, fy, tx, ty;
      gridToXY(fr, fc, fx, fy);
      gridToXY(tr, tc, tx, ty);
      bleAbsTap(fx, fy);
      delay(constrain(cfg.delayMs, 80, 1200));
      bleAbsTap(tx, ty);
      notifyBLE("OK M");
    }
  } else if (type == 'T' || type == 't') {
    int r = 0, c = 0;
    if (sscanf(cmd.c_str() + 1, "%d %d", &r, &c) == 2) {
      int x, y;
      gridToXY(constrain(r, 0, 9), constrain(c, 0, 8), x, y);
      bleAbsTap(x, y);
      notifyBLE("OK T");
    }
  } else if (type == 'P' || type == 'p') {
    int x = 0, y = 0;
    if (sscanf(cmd.c_str() + 1, "%d %d", &x, &y) == 2) {
      bleAbsTap(constrain(x, 0, 10000), constrain(y, 0, 10000));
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
    snprintf(buf, sizeof(buf), "ST C3 conn=%d %d %d %d %d %d", connCount, cfg.x0, cfg.y0, cfg.x1, cfg.y1, cfg.delayMs);
    notifyBLE(String(buf));
  }
}

void setup() {
  Serial.begin(115200);
  loadConfig();
  saveConfig();

  // 1. 初始化 BLE 服务器（名称前缀 Xiangqi，chess.huwenhou.com 网页自动识别）
  BLEDevice::init("Xiangqi-HID-C3");
  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new DualServerCB());

  // 2. 服务 A：BLE HID 绝对坐标鼠标（给 iPad 蓝牙配对）
  hid = new BLEHIDDevice(pServer);
  inputMouse = hid->inputReport(REPORT_ID_ABS_MOUSE);
  hid->manufacturer()->setValue("Huwenhou");
  hid->pnp(0x02, 0xe502, 0xa111, 0x0210);
  hid->hidInfo(0x00, 0x01);

  BLESecurity *pSecurity = new BLESecurity();
  pSecurity->setAuthenticationMode(ESP_LE_AUTH_BOND);
  pSecurity->setCapability(ESP_IO_CAP_NONE);

  hid->reportMap((uint8_t *)hid_report_map, sizeof(hid_report_map));
  hid->startServices();
  hid->setBatteryLevel(100);

  // 3. 服务 B：Nordic UART Service（给电脑 chess.huwenhou.com Web Bluetooth 直连发指令）
  BLEService *pUart = pServer->createService(UART_SERVICE_UUID);
  pTxChar = pUart->createCharacteristic(
    UART_CHAR_TX_UUID,
    BLECharacteristic::PROPERTY_NOTIFY | BLECharacteristic::PROPERTY_READ
  );
  pTxChar->addDescriptor(new BLE2902());

  BLECharacteristic *pRxChar = pUart->createCharacteristic(
    UART_CHAR_RX_UUID,
    BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR
  );
  pRxChar->setCallbacks(new UartRxCB());
  pUart->start();

  // 4. 启动广播（同时暴露 HID 鼠标外观与 UART 服务）
  BLEAdvertising *pAdv = BLEDevice::getAdvertising();
  pAdv->setAppearance(HID_MOUSE);
  pAdv->addServiceUUID(hid->hidService()->getUUID());
  pAdv->addServiceUUID(UART_SERVICE_UUID);
  pAdv->setScanResponse(true);
  pAdv->setMinPreferred(0x06);
  BLEDevice::startAdvertising();

  Serial.println("[READY] Xiangqi-HID-C3 Dual BLE (iPad HID + PC Web Bluetooth) started!");
}

String serialBuf = "";

void loop() {
  if (needRestartAdv) {
    needRestartAdv = false;
    delay(250);
    BLEDevice::startAdvertising();
    Serial.println("[BLE] Advertising restarted for second host");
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

  // 同时兼容 USB 串口调试指令
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') {
      serialBuf.trim();
      if (serialBuf.length() > 0) {
        processCommand(serialBuf);
        serialBuf = "";
      }
    } else if (serialBuf.length() < 96) {
      serialBuf += ch;
    }
  }
  delay(4);
}
