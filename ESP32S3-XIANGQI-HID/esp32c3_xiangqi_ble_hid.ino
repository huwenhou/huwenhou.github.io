/*
 * Seeed Studio XIAO ESP32-C3 · 蓝牙鼠标 (BLE HID) + 电脑 USB 串口象棋控制器
 * =========================================================================
 * 硬件说明：
 *   ESP32-C3 无原生 USB-OTG（无法当有线 USB 鼠标），因此采用更优雅的无线方案：
 *   1. XIAO ESP32-C3 直接插在【电脑 / Mac mini】的 USB 口上（供电 + Web Serial 通信，无需切 Wi-Fi）
 *   2. XIAO ESP32-C3 通过【低功耗蓝牙鼠标 (BLE HID)】直接配对连接【iPad】（iPad 端零连线！）
 *   3. 在 iPad「设置 → 蓝牙」配对 "Xiangqi-C3-Mouse"，并开启「辅助触控」即可精准绝对坐标落子。
 *
 * 串口指令 (115200 baud, 以换行符 \n 结尾):
 *   M fr fc tr tc  -> 点击起点(fr,fc) -> 延时240ms -> 点击终点(tr,tc) (iPad屏幕视角 0..9行, 0..8列)
 *   T r c          -> 单点棋盘格(r,c)
 *   P x y          -> 单点归一化坐标(0..10000)
 *   C x0 y0 x1 y1  -> 修改校准坐标
 *   R              -> 恢复默认截图精准坐标 (3664,1376 -> 8083,8536)
 *   S              -> 查询状态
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

// 标准 HID 绝对坐标鼠标描述符 (0..10000, iPadOS 辅助触控 1:1 精准对应)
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

BLEHIDDevice *hid = nullptr;
BLECharacteristic *inputMouse = nullptr;
volatile bool ipadConnected = false;
volatile bool needRestartAdv = false;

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

void sendAbsReport(uint16_t x, uint16_t y, uint8_t buttons) {
  if (!ipadConnected || !inputMouse) return;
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

class HidServerCB : public BLEServerCallbacks {
  void onConnect(BLEServer *s) override {
    ipadConnected = true;
    Serial.println("[BLE-HID] iPad connected!");
  }
  void onDisconnect(BLEServer *s) override {
    ipadConnected = false;
    needRestartAdv = true;
    Serial.println("[BLE-HID] iPad disconnected.");
  }
};

void processCommand(const String &cmd) {
  if (cmd.length() == 0) return;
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
      Serial.println("OK M");
    }
  } else if (type == 'T' || type == 't') {
    int r = 0, c = 0;
    if (sscanf(cmd.c_str() + 1, "%d %d", &r, &c) == 2) {
      int x, y;
      gridToXY(constrain(r, 0, 9), constrain(c, 0, 8), x, y);
      bleAbsTap(x, y);
      Serial.println("OK T");
    }
  } else if (type == 'P' || type == 'p') {
    int x = 0, y = 0;
    if (sscanf(cmd.c_str() + 1, "%d %d", &x, &y) == 2) {
      bleAbsTap(constrain(x, 0, 10000), constrain(y, 0, 10000));
      Serial.println("OK P");
    }
  } else if (type == 'C' || type == 'c') {
    int x0, y0, x1, y1;
    if (sscanf(cmd.c_str() + 1, "%d %d %d %d", &x0, &y0, &x1, &y1) == 4) {
      cfg.x0 = x0; cfg.y0 = y0; cfg.x1 = x1; cfg.y1 = y1;
      saveConfig();
      Serial.println("OK C");
    }
  } else if (type == 'R' || type == 'r') {
    cfg.x0 = DEF_X0; cfg.y0 = DEF_Y0; cfg.x1 = DEF_X1; cfg.y1 = DEF_Y1;
    cfg.delayMs = DEF_DELAY;
    saveConfig();
    Serial.println("OK R");
  } else if (type == 'S' || type == 's') {
    Serial.printf("ST C3 ipad=%d %d %d %d %d %d\n", ipadConnected ? 1 : 0, cfg.x0, cfg.y0, cfg.x1, cfg.y1, cfg.delayMs);
  }
}

void setup() {
  Serial.begin(115200);
  loadConfig();
  saveConfig();

  // 启动 BLE HID 蓝牙鼠标服务（供 iPad 直接在「设置 → 蓝牙」中配对）
  BLEDevice::init("Xiangqi-C3-Mouse");
  BLEServer *pServer = BLEDevice::createServer();
  pServer->setCallbacks(new HidServerCB());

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

  BLEAdvertising *pAdv = pServer->getAdvertising();
  pAdv->setAppearance(HID_MOUSE);
  pAdv->addServiceUUID(hid->hidService()->getUUID());
  pAdv->setScanResponse(true);
  pAdv->start();

  Serial.println("[READY] Xiangqi-C3-Mouse BLE HID started! Pair on iPad Bluetooth.");
}

String serialBuf = "";

void loop() {
  if (needRestartAdv) {
    needRestartAdv = false;
    delay(300);
    BLEDevice::startAdvertising();
    Serial.println("[BLE-HID] Advertising restarted");
  }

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
  delay(2);
}
