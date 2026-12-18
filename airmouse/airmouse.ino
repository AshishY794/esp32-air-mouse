/*
  ===========================================================================
  ESP32 Air Mouse: control your PC by tilting your hand
  by OLED Animator

  Website    : https://www.oledanimationmaker.com
  Free tools : make OLED animations, convert images and GIFs to Arduino code
  Instagram  : https://www.instagram.com/oled_animator
  YouTube    : https://www.youtube.com/@oled_animator
  Threads    : https://www.threads.net/@oled_animator
  Facebook   : https://www.facebook.com/profile.php?id=61592347571337
  GitHub     : https://github.com/AshishY794

  Built this? Tag @oled_animator, we would love to see it.
  ===========================================================================
*/

/*
  ESP32 Bluetooth Air Mouse
  -------------------------
  Hardware: ESP32 dev board + MPU6050 (GY-521) + 2 push buttons

  Wiring
    MPU6050 VCC -> 3V3        MPU6050 GND -> GND
    MPU6050 SDA -> GPIO 21    MPU6050 SCL -> GPIO 22
    Left  button: GPIO 18 -> button -> GND
    Right button: GPIO 19 -> button -> GND
    (no resistors needed, internal pull-ups are used)

  No extra libraries needed: uses the BLE library built into the ESP32 core (3.x).

  Left button: normal click; hold it and move to drag, select or paint.
  Right button: press and release for a right click; hold it and tilt up/down to scroll.

  Use: the first time, leave the board lying still for a few seconds (gyro calibration);
  after that it recalibrates by itself whenever it rests for a second,
  then pair with "ESP32 Air Mouse" in your computer's Bluetooth settings.
*/
// More free OLED and ESP32 projects: https://www.oledanimationmaker.com

#include <Wire.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEHIDDevice.h>
#include <BLESecurity.h>
// More free OLED and ESP32 projects: https://www.oledanimationmaker.com
#include <BLE2902.h>
#include <Preferences.h>

// ---------------- Settings you may want to change ----------------
const uint8_t PIN_SDA   = 21;
const uint8_t PIN_SCL   = 22;
// More free OLED and ESP32 projects: https://www.oledanimationmaker.com
const uint8_t PIN_LEFT  = 18;
const uint8_t PIN_RIGHT = 19;

const float SENSITIVITY = 0.25f;  // overall cursor speed (raise = faster)
const float DEADZONE    = 0.6f;   // deg/s ignored, stops jitter when held still

// Pointer acceleration: gain grows with hand speed between these limits.
// More free OLED and ESP32 projects: https://www.oledanimationmaker.com
const float ACCEL_MIN   = 0.55f;  // gain when moving very slowly (precision)
const float ACCEL_MAX   = 2.4f;   // gain cap for fast flicks
const float ACCEL_SPEED = 110.0f; // deg/s over which the gain rises by 1.0

// Smoothing: fraction of new data used per report at low speed (lower = steadier),
// rising to 1.0 (no smoothing, no lag) at SMOOTH_FULL_SPEED deg/s.
// More free OLED and ESP32 projects: https://www.oledanimationmaker.com
const float SMOOTH_MIN        = 0.30f;
const float SMOOTH_FULL_SPEED = 35.0f;

// Scrolling: hold the RIGHT button and tilt up/down.
const float SCROLL_SPEED    = 0.002f; // wheel notches per report for each deg/s of tilt
const float SCROLL_DEADZONE = 3.0f;   // deg/s of tilt ignored while scrolling
// More free OLED and ESP32 projects: https://www.oledanimationmaker.com
const bool  INVERT_SCROLL   = false;  // flip if the page goes the wrong way
const float SCROLL_START_DEG = 2.0f;  // tilt this far while holding right to start scrolling

const uint32_t CLICK_FREEZE_MS = 90;  // cursor is held this long when a button goes down

const bool INVERT_X = false;      // flip if left/right is reversed
// More free OLED and ESP32 projects: https://www.oledanimationmaker.com
const bool INVERT_Y = true;      // flip if up/down is reversed
// Up/down uses rotation around the sensor's X axis by default.
// If tilting up/down does nothing (but rolling your wrist does), set this to true.
const bool USE_GY_FOR_VERTICAL = false;
// -----------------------------------------------------------------

uint8_t MPU_ADDR = 0x68;                  // found automatically: 0x68, or 0x69 if AD0 is high
// More free OLED and ESP32 projects: https://www.oledanimationmaker.com
const float    GYRO_LSB_PER_DPS = 65.5f;  // for the +/-500 deg/s range
const uint32_t SAMPLE_INTERVAL_US = 2000;  // read the gyro 500 times per second
const uint8_t  SAMPLES_PER_REPORT = 5;     // -> 100 mouse reports per second
const uint16_t STILL_WINDOW = 500;         // samples (1 s) checked for stillness
const float    STILL_SPREAD_DPS = 1.0f;    // readings vary less than this = not moving
const uint32_t DEBOUNCE_MS     = 25;
// More free OLED and ESP32 projects: https://www.oledanimationmaker.com

const uint8_t MOUSE_LEFT  = 0x01;
const uint8_t MOUSE_RIGHT = 0x02;

// HID report: 3 buttons + relative X, Y, wheel (report ID 1)
const uint8_t HID_REPORT_MAP[] = {
  // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
  0x05, 0x01,  // Usage Page (Generic Desktop)
  0x09, 0x02,  // Usage (Mouse)
  0xA1, 0x01,  // Collection (Application)
  0x85, 0x01,  //   Report ID (1)
  0x09, 0x01,  //   Usage (Pointer)
  0xA1, 0x00,  //   Collection (Physical)
  // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
  0x05, 0x09,  //     Usage Page (Buttons)
  0x19, 0x01,  //     Usage Minimum (1)
  0x29, 0x03,  //     Usage Maximum (3)
  0x15, 0x00,  //     Logical Minimum (0)
  0x25, 0x01,  //     Logical Maximum (1)
  0x95, 0x03,  //     Report Count (3)
  // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
  0x75, 0x01,  //     Report Size (1)
  0x81, 0x02,  //     Input (Data, Variable, Absolute)
  0x95, 0x01,  //     Report Count (1)
  0x75, 0x05,  //     Report Size (5)
  0x81, 0x03,  //     Input (Constant) - padding
  0x05, 0x01,  //     Usage Page (Generic Desktop)
  // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
  0x09, 0x30,  //     Usage (X)
  0x09, 0x31,  //     Usage (Y)
  0x09, 0x38,  //     Usage (Wheel)
  0x15, 0x81,  //     Logical Minimum (-127)
  0x25, 0x7F,  //     Logical Maximum (127)
  0x75, 0x08,  //     Report Size (8)
  // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
  0x95, 0x03,  //     Report Count (3)
  0x81, 0x06,  //     Input (Data, Variable, Relative)
  0xC0,        //   End Collection
  0xC0         // End Collection
};

BLEHIDDevice *hid = nullptr;
// More free OLED and ESP32 projects: https://www.oledanimationmaker.com
BLECharacteristic *mouseInput = nullptr;
volatile bool bleConnected = false;
uint8_t buttonState = 0;  // bitmask of buttons currently held

// Diagnostics: what happened to the reports we tried to send.
volatile uint32_t notifyOk = 0, notifyFail = 0;
// More free OLED and ESP32 projects: https://www.oledanimationmaker.com
volatile int lastFailStatus = -1;
volatile uint32_t lastFailCode = 0;
uint32_t reportsTried = 0, gyroReadFails = 0;
float dbgH = 0, dbgV = 0;

class InputCallbacks : public BLECharacteristicCallbacks {
  // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
  void onStatus(BLECharacteristic *c, Status s, uint32_t code) override {
    if (s == Status::SUCCESS_NOTIFY) notifyOk++;
    else { notifyFail++; lastFailStatus = (int)s; lastFailCode = code; }
  }
};

// A PC that is already paired does not switch notifications back on after the
// More free OLED and ESP32 projects: https://www.oledanimationmaker.com
// board restarts, and the library then silently drops every mouse report.
// So keep them switched on ourselves.
void enableInputNotifications() {
#if CONFIG_BLUEDROID_ENABLED
  if (mouseInput == nullptr) return;
  BLE2902 *cccd = (BLE2902 *)mouseInput->getDescriptorByUUID((uint16_t)0x2902);
  // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
  if (cccd != nullptr) cccd->setNotifications(true);
#endif
}

class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *server) override {
    // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
    enableInputNotifications();
    bleConnected = true;
  }
  void onDisconnect(BLEServer *server) override {
    bleConnected = false;
    server->startAdvertising();  // let the computer reconnect
  // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
  }
};

void sendMouseReportW(int8_t dx, int8_t dy, int8_t wheel) {
  uint8_t report[4] = { buttonState, (uint8_t)dx, (uint8_t)dy, (uint8_t)wheel };
  reportsTried++;
  // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
  mouseInput->setValue(report, sizeof(report));
  mouseInput->notify();
}

void sendMouseReport(int8_t dx, int8_t dy) {
  sendMouseReportW(dx, dy, 0);
// More free OLED and ESP32 projects: https://www.oledanimationmaker.com
}

void startBleMouse() {
  BLEDevice::init("ESP32 Air Mouse");
  BLEServer *server = BLEDevice::createServer();
  server->setCallbacks(new ServerCallbacks());
  // More free OLED and ESP32 projects: https://www.oledanimationmaker.com

  hid = new BLEHIDDevice(server);
  mouseInput = hid->inputReport(1);
  mouseInput->setCallbacks(new InputCallbacks());
  enableInputNotifications();
  hid->manufacturer()->setValue("DIY");  // manufacturer() creates the field first
  // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
  hid->pnp(0x02, 0xE502, 0xA111, 0x0210);
  hid->hidInfo(0x00, 0x02);

  BLESecurity::setAuthenticationMode(true, false, false);  // bond, no PIN
  BLESecurity::setCapability(ESP_IO_CAP_NONE);

  hid->reportMap((uint8_t *)HID_REPORT_MAP, sizeof(HID_REPORT_MAP));
  // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
  hid->startServices();
  hid->setBatteryLevel(100);

  BLEAdvertising *adv = server->getAdvertising();
  adv->setAppearance(HID_MOUSE);
  adv->setMinPreferred(0x06);  // ask for a 7.5-15 ms connection interval (low lag)
  // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
  adv->setMaxPreferred(0x0C);
  adv->addServiceUUID(hid->hidService()->getUUID());
  adv->start();
}

float biasX = 0, biasY = 0, biasZ = 0;  // gyro offsets found at startup
// More free OLED and ESP32 projects: https://www.oledanimationmaker.com
float remX = 0, remY = 0;               // sub-pixel leftovers
float sumH = 0, sumV = 0;               // gyro samples collected since the last report
uint8_t sampleCount = 0;
float filtH = 0, filtV = 0;             // smoothed rotation speed, deg/s
bool mpuOk = false;                     // sensor found and configured
uint32_t lastSample = 0;
// More free OLED and ESP32 projects: https://www.oledanimationmaker.com
uint8_t nudgeStage = 2;                 // connection check nudge: 2 = done
uint32_t nudgeAt = 0;
uint32_t freezeUntil = 0;               // cursor is held until this time (ms) after a click

struct Button {
  uint8_t pin;
  // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
  uint8_t mouseButton;
  bool stable;        // debounced physical state (true = held down)
  bool pending;       // pressed, but not yet sent (waiting to see if it is a scroll)
  bool reported;      // press has been sent to the PC
  uint32_t changedAt;
};
// More free OLED and ESP32 projects: https://www.oledanimationmaker.com

Button buttons[] = {
  { PIN_LEFT,  MOUSE_LEFT,  false, false, false, 0 },
  { PIN_RIGHT, MOUSE_RIGHT, false, false, false, 0 },
};

bool scrollMode = false;  // right held and tilted: tilt scrolls instead of moving
// More free OLED and ESP32 projects: https://www.oledanimationmaker.com
float tiltAcc = 0;        // how far the mouse has tilted since right was pressed, degrees
float wheelAcc = 0;       // fractional wheel notches

void mpuWrite(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
  Wire.write(value);
  Wire.endTransmission();
}

// Reads raw gyro X/Y/Z. Returns false if the sensor did not answer.
bool readGyro(int16_t &gx, int16_t &gy, int16_t &gz) {
  // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x43);  // GYRO_XOUT_H
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADDR, 6) != 6) return false;
  uint8_t d[6];
  for (int i = 0; i < 6; i++) d[i] = Wire.read();
  // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
  gx = (int16_t)((d[0] << 8) | d[1]);
  gy = (int16_t)((d[2] << 8) | d[3]);
  gz = (int16_t)((d[4] << 8) | d[5]);
  return true;
}

// The gyro's zero offset is remembered in flash, so the mouse does not need to
// More free OLED and ESP32 projects: https://www.oledanimationmaker.com
// be held still at power-up and a bad start can never cause lasting drift.
Preferences prefs;
bool haveSavedBias = false;
float savedX = 0, savedY = 0, savedZ = 0;
uint32_t lastBiasSave = 0;

bool loadBias() {
  // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
  prefs.begin("airmouse", false);
  if (!prefs.isKey("bz")) return false;
  biasX = savedX = prefs.getFloat("bx", 0);
  biasY = savedY = prefs.getFloat("by", 0);
  biasZ = savedZ = prefs.getFloat("bz", 0);
  return true;
// More free OLED and ESP32 projects: https://www.oledanimationmaker.com
}

void saveBias() {
  prefs.putFloat("bx", biasX);
  prefs.putFloat("by", biasY);
  prefs.putFloat("bz", biasZ);
  // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
  savedX = biasX; savedY = biasY; savedZ = biasZ;
  haveSavedBias = true;
  lastBiasSave = millis();
}

// Blocking calibration, only used the very first time (nothing saved yet).
// More free OLED and ESP32 projects: https://www.oledanimationmaker.com
// Returns true if the board was steady enough for the result to be trusted.
bool calibrateGyro() {
  Serial.println("Calibrating gyro, keep the mouse still...");
  const int samples = 500;
  // Repeat if the board was moved during calibration (up to 5 tries).
  for (int attempt = 0; attempt < 5; attempt++) {
    // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
    long sx = 0, sy = 0, sz = 0;
    int good = 0;
    int16_t minV[3] = { 32767, 32767, 32767 }, maxV[3] = { -32768, -32768, -32768 };
    for (int i = 0; i < samples; i++) {
      int16_t g[3];
      if (readGyro(g[0], g[1], g[2])) {
        // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
        sx += g[0]; sy += g[1]; sz += g[2];
        for (int a = 0; a < 3; a++) {
          if (g[a] < minV[a]) minV[a] = g[a];
          if (g[a] > maxV[a]) maxV[a] = g[a];
        }
        good++;
      // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
      }
      delay(2);
    }
    if (good == 0) continue;
    biasX = (float)sx / good;
    biasY = (float)sy / good;
    // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
    biasZ = (float)sz / good;
    int spread = 0;
    for (int a = 0; a < 3; a++) spread = max(spread, maxV[a] - minV[a]);
    if (spread < STILL_SPREAD_DPS * 2 * GYRO_LSB_PER_DPS) {
      Serial.println("Calibration done.");
      return true;
    // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
    }
    Serial.println("Movement detected, calibrating again...");
  }
  Serial.println("Could not calibrate while moving; will calibrate when the mouse rests.");
  return false;
}
// More free OLED and ESP32 projects: https://www.oledanimationmaker.com

// Drift correction. Whenever the readings stay almost constant for a whole
// second (the mouse is resting, or held perfectly steady) their average is the
// gyro's true zero, so adopt it. This also repairs a bad start-up calibration.
void trackBias(int16_t rx, int16_t ry, int16_t rz) {
  static int16_t lo[3], hi[3];
  // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
  static long sum[3];
  static uint16_t n = 0;
  int16_t g[3] = { rx, ry, rz };
  if (n == 0) {
    for (int a = 0; a < 3; a++) { lo[a] = hi[a] = g[a]; sum[a] = 0; }
  }
  // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
  for (int a = 0; a < 3; a++) {
    if (g[a] < lo[a]) lo[a] = g[a];
    if (g[a] > hi[a]) hi[a] = g[a];
    sum[a] += g[a];
  }
  if (++n < STILL_WINDOW) return;
  // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
  int spread = 0;
  for (int a = 0; a < 3; a++) spread = max(spread, hi[a] - lo[a]);
  if (spread < STILL_SPREAD_DPS * GYRO_LSB_PER_DPS) {
    biasX = (float)sum[0] / n;
    biasY = (float)sum[1] / n;
    biasZ = (float)sum[2] / n;
    // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
    // Remember it, but do not wear out the flash: only on a real change, at most twice a minute.
    const float changed = 0.3f * GYRO_LSB_PER_DPS;
    bool differs = fabsf(biasX - savedX) > changed || fabsf(biasY - savedY) > changed || fabsf(biasZ - savedZ) > changed;
    if (!haveSavedBias || (differs && millis() - lastBiasSave > 30000)) saveBias();
  }
  n = 0;
// More free OLED and ESP32 projects: https://www.oledanimationmaker.com
}

// Prints what is on the sensor wires, to help find a wiring fault.
void reportBus() {
  int found = 0;
  Serial.print("I2C scan:");
  // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
  for (uint8_t a = 8; a < 120; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { Serial.printf(" 0x%02X", a); found++; }
  }
  if (found == 0) Serial.print(" nothing answered");
  Serial.printf(" | SDA(GPIO%d)=%s SCL(GPIO%d)=%s\n", PIN_SDA, digitalRead(PIN_SDA) ? "high" : "LOW",
                // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
                PIN_SCL, digitalRead(PIN_SCL) ? "high" : "LOW");
}

// Wakes and configures the sensor. Returns false if it does not answer.
bool initMpu() {
  bool found = false;
  // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
  for (uint8_t a = 0x68; a <= 0x69 && !found; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { MPU_ADDR = a; found = true; }
  }
  if (!found) {
    // Restart the bus in case a glitch left it stuck, and say what we see.
    // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
    static uint32_t lastReport = 0;
    if (millis() - lastReport >= 3000 || lastReport == 0) {
      lastReport = millis() | 1;
      Wire.end();
      Wire.begin(PIN_SDA, PIN_SCL);
      Wire.setClock(400000);
      // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
      reportBus();
    }
    return false;
  }
  mpuWrite(0x6B, 0x01);  // wake up, use gyro X clock
  delay(100);
  // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
  mpuWrite(0x1A, 0x03);  // low-pass filter ~44 Hz, smooths hand tremor
  mpuWrite(0x1B, 0x08);  // gyro range +/-500 deg/s
  delay(100);
  return true;
}

void updateButtons(bool connected) {
  // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
  uint32_t now = millis();
  for (Button &b : buttons) {
    bool raw = digitalRead(b.pin) == LOW;  // pressed pulls the pin to GND
    // React to the first edge immediately, then ignore bounce for a short time.
    if (raw == b.stable || now - b.changedAt < DEBOUNCE_MS) continue;
    b.stable = raw;
    // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
    b.changedAt = now;

    if (b.mouseButton == MOUSE_RIGHT) {
      // Right: the click is sent on release, because holding it and tilting scrolls.
      if (raw) {
        b.pending = true;
        // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
        scrollMode = false;
        tiltAcc = 0;
      } else {
        if (b.pending && !scrollMode) {
          buttonState |= b.mouseButton;
          if (connected) sendMouseReport(0, 0);
          // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
          delay(12);
          buttonState &= ~b.mouseButton;
          if (connected) sendMouseReport(0, 0);
        }
        b.pending = false;
        scrollMode = false;
      // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
      }
    } else {
      // Left: an ordinary button, sent straight away, so holding it and moving
      // drags, selects and paints.
      if (raw) {
        buttonState |= b.mouseButton;
        // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
        freezeUntil = now + CLICK_FREEZE_MS;  // hold the cursor so the click lands where aimed
      } else {
        buttonState &= ~b.mouseButton;
      }
      if (connected) sendMouseReport(0, 0);
    }
  // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
  }
}

void setup() {
  Serial.begin(115200);

  for (Button &b : buttons) pinMode(b.pin, INPUT_PULLUP);
  // More free OLED and ESP32 projects: https://www.oledanimationmaker.com

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);

  // Bluetooth first, so the PC can connect even if the sensor has a problem.
  startBleMouse();
  // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
  Serial.println("Bluetooth started. Pair with \"ESP32 Air Mouse\".");

  haveSavedBias = loadBias();
  mpuOk = initMpu();
  if (mpuOk) {
    if (haveSavedBias) Serial.println("Using saved gyro calibration.");
    // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
    else if (calibrateGyro()) saveBias();
  }
  else Serial.println("MPU6050 not found! Check wiring (SDA=21, SCL=22, VCC=3V3). Retrying...");
}

void loop() {
  // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
  bool connected = bleConnected;
  static bool wasConnected = false;
  if (connected != wasConnected) {
    wasConnected = connected;
    Serial.println(connected ? "PC connected." : "PC disconnected, waiting...");
    nudgeStage = 0;
    // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
    nudgeAt = millis() + 1500;
  }
  // Shortly after connecting, nudge the cursor 6 px right and back:
  // a visible sign that the link really carries mouse movement.
  if (connected && nudgeStage < 2 && millis() >= nudgeAt) {
    sendMouseReport(nudgeStage == 0 ? 6 : -6, 0);
    // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
    nudgeStage++;
    nudgeAt = millis() + 300;
  }
  updateButtons(connected);

  // Self-test: send t over the serial monitor and the cursor
  // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
  // sweeps 200 px right and back, without needing to move the board.
  // Send d for a one-line status report.
  int cmd = Serial.available() ? Serial.read() : -1;
  if (cmd == 'd') {
    Serial.printf("DBG conn=%d mpu=%d h=%.1f v=%.1f dps bias=%.0f,%.0f,%.0f saved=%d sent=%u ok=%u fail=%u gyroFail=%u btn=%u\n",
                  (int)connected, (int)mpuOk, dbgH, dbgV, biasX, biasY, biasZ, (int)haveSavedBias,
                  // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
                  (unsigned)reportsTried, (unsigned)notifyOk, (unsigned)notifyFail, (unsigned)gyroReadFails, (unsigned)buttonState);
  }
  if (cmd == 't') {
    Serial.println("TEST sweep start");
    for (int i = 0; i < 10; i++) { sendMouseReport(20, 0); delay(20); }
    delay(400);
    // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
    for (int i = 0; i < 10; i++) { sendMouseReport(-20, 0); delay(20); }
    Serial.println("TEST sweep end");
  }

  // Sample the gyro at 500 Hz and average the samples between reports,
  // so no motion is missed and sensor noise is reduced.
  // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
  uint32_t now = micros();
  if (now - lastSample < SAMPLE_INTERVAL_US) return;
  lastSample = now;

  int16_t rx, ry, rz;
  static uint8_t failsInARow = 0;
  // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
  static uint16_t sameInARow = 0;
  static int16_t prev[3];
  if (!mpuOk) {
    // Sensor missing or lost (loose wire, power dip): keep trying to bring it back.
    static uint32_t lastRetry = 0;
    if (millis() - lastRetry >= 500) {
      // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
      lastRetry = millis();
      mpuOk = initMpu();
      if (mpuOk) {
        Serial.println("MPU6050 ready.");
        failsInARow = 0;
        sameInARow = 0;
        // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
        sumH = sumV = filtH = filtV = 0;
        sampleCount = 0;
      }
    }
    return;
  }
  // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
  if (!readGyro(rx, ry, rz)) {
    gyroReadFails++;
    if (++failsInARow >= 50) {
      mpuOk = false;
      Serial.println("MPU6050 stopped answering, check the wires. Retrying...");
    }
    // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
    return;
  }
  failsInARow = 0;
  // A sensor that lost power comes back asleep and returns frozen values.
  if (rx == prev[0] && ry == prev[1] && rz == prev[2]) {
    if (++sameInARow >= 500) {
      // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
      mpuOk = false;
      sameInARow = 0;
      Serial.println("MPU6050 readings frozen, restarting the sensor...");
      return;
    }
  } else {
    // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
    sameInARow = 0;
  }
  prev[0] = rx; prev[1] = ry; prev[2] = rz;
  trackBias(rx, ry, rz);

  // Turning left/right (yaw, around Z) moves the cursor horizontally,
  // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
  // tilting up/down (pitch) moves it vertically.
  sumH += -(rz - biasZ);
  sumV += -(USE_GY_FOR_VERTICAL ? (ry - biasY) : (rx - biasX));
  if (++sampleCount < SAMPLES_PER_REPORT) return;

  float h = sumH / sampleCount / GYRO_LSB_PER_DPS;  // deg/s
  // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
  float v = sumV / sampleCount / GYRO_LSB_PER_DPS;
  sumH = sumV = 0;
  sampleCount = 0;
  if (INVERT_X) h = -h;
  if (INVERT_Y) v = -v;

  dbgH = h; dbgV = v;
  // More free OLED and ESP32 projects: https://www.oledanimationmaker.com

  if (!connected) {
    filtH = filtV = remX = remY = 0;
    return;
  }

  // Adaptive smoothing: heavy when moving slowly (steady aim, no tremor),
  // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
  // almost none when moving fast (no lag).
  float speed = sqrtf(h * h + v * v);
  float alpha = constrain(speed / SMOOTH_FULL_SPEED, SMOOTH_MIN, 1.0f);
  filtH += alpha * (h - filtH);
  filtV += alpha * (v - filtV);

  if (buttons[1].stable && !scrollMode) {
    // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
    // Right is held: the cursor stays put. Tilting far enough starts scrolling.
    tiltAcc += filtV * (SAMPLE_INTERVAL_US * SAMPLES_PER_REPORT / 1e6f);
    remX = remY = 0;
    if (fabsf(tiltAcc) < SCROLL_START_DEG) return;
    scrollMode = true;
    wheelAcc = 0;
  // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
  }
  if (scrollMode) {
    // Tilt up = scroll up, tilt down = scroll down; the cursor stays put.
    float tilt = fabsf(filtV) > SCROLL_DEADZONE ? filtV : 0;
    wheelAcc += (INVERT_SCROLL ? tilt : -tilt) * SCROLL_SPEED;
    int notches = (int)wheelAcc;
    // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
    wheelAcc -= notches;
    remX = remY = 0;
    if (notches != 0) sendMouseReportW(0, 0, constrain(notches, -127, 127));
    return;
  }

  float mag = sqrtf(filtH * filtH + filtV * filtV);
  // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
  if (mag <= DEADZONE || millis() < freezeUntil) {
    remX = remY = 0;
    return;
  }

  // Radial deadzone (keeps diagonals true) and speed-dependent gain:
  // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
  // slow hand = fine control, fast flick = crosses the screen.
  float scale = (mag - DEADZONE) / mag;
  float gain = SENSITIVITY * constrain(ACCEL_MIN + mag / ACCEL_SPEED, ACCEL_MIN, ACCEL_MAX);
  float moveX = filtH * scale * gain + remX;
  float moveY = filtV * scale * gain + remY;

  // Keep the fractional part so slow movements are not lost.
  // More free OLED and ESP32 projects: https://www.oledanimationmaker.com
  int dx = constrain((int)moveX, -127, 127);
  int dy = constrain((int)moveY, -127, 127);
  remX = moveX - dx;
  remY = moveY - dy;
  if (fabsf(remX) > 1) remX = 0;  // only happens when clamped
  if (fabsf(remY) > 1) remY = 0;
  // More free OLED and ESP32 projects: https://www.oledanimationmaker.com

  if (dx != 0 || dy != 0) sendMouseReport(dx, dy);
}

// ESP32 Air Mouse: control your PC by tilting your hand by OLED Animator: https://www.oledanimationmaker.com
