// HomeCon – Hardware-Test
// Testet: Display (I2C), IMU LSM6DS3TR-C, alle Taster am MCP23017, Drehgeber EC11
//
// Pinbelegung (laut Schaltplan):
//   I2C SDA = IO8, SCL = IO9
//   Drehgeber A = IO4, B = IO5, Taster = IO6
//   MCP23017 @ 0x20, LSM6DS3TR-C @ 0x6A, Display @ 0x3C (oder 0x3D)

#include <Arduino.h>
#include <Wire.h>
#include <U8g2lib.h>

// ---------------- Pins & Adressen ----------------
constexpr int PIN_SDA    = 8;
constexpr int PIN_SCL    = 9;
constexpr int PIN_ENC_A  = 4;
constexpr int PIN_ENC_B  = 5;
constexpr int PIN_ENC_SW = 6;

constexpr uint8_t MCP_ADDR = 0x20;
constexpr uint8_t IMU_ADDR = 0x6A;

// 2,42"-OLED (128x64). Die haben fast immer einen SSD1309.
// Falls das Display schwarz bleibt: Zeile unten gegen die SSD1306-Variante tauschen.
U8G2_SSD1309_128X64_NONAME0_F_HW_I2C display(U8G2_R0, U8X8_PIN_NONE);
// U8G2_SSD1306_128X64_NONAME_F_HW_I2C display(U8G2_R0, U8X8_PIN_NONE);

// ---------------- Taster am MCP23017 ----------------
// bit = Pin-Nummer im 16-Bit-Wort (GPA0..7 = 0..7, GPB0..7 = 8..15)
// bit 255 = Drehgeber-Taster (haengt direkt am ESP)
struct Button {
  const char* shortName;  // fuer die Kaestchen am Display
  const char* longName;   // fuer "zuletzt gedrueckt"
  uint8_t bit;
};

const Button BUTTONS[] = {
  {"S1",  "SW1",       0},
  {"S2",  "SW2",       1},
  {"S3",  "SW3",       2},
  {"SD1", "SIDE-SW1",  3},
  {"SD2", "SIDE-SW2",  4},
  {"MOD", "SW-MODE",   5},
  {"ENC", "ENC-TASTE", 255},
  {"K1",  "SW1-KREUZ", 8},
  {"K2",  "SW2-KREUZ", 9},
  {"K3",  "SW3-KREUZ", 10},
  {"K4",  "SW4-KREUZ", 11},
  {"+",   "SW-PLUS",   12},
  {"-",   "SW-MINUS",  13},
  {"M+",  "SW+MODE",   14},
};
constexpr int NUM_BUTTONS = sizeof(BUTTONS) / sizeof(BUTTONS[0]);

// ---------------- Zustand ----------------
bool mcpOk = false;
bool imuOk = false;
uint8_t displayAddr = 0x3C;

uint16_t mcpPressed = 0;     // Bit = 1 -> gedrueckt
bool encPressed = false;
const char* lastPressed = "-";

float ax = 0, ay = 0, az = 0;   // g
float gx = 0, gy = 0, gz = 0;   // Grad/s

// ---------------- Drehgeber (Interrupt) ----------------
volatile int32_t encRaw = 0;
volatile uint8_t encState = 0;
// Quadratur-Tabelle: alter Zustand (2 Bit) + neuer Zustand (2 Bit) -> Schritt
const int8_t QDEC[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};

void IRAM_ATTR encoderISR() {
  uint8_t s = (digitalRead(PIN_ENC_A) << 1) | digitalRead(PIN_ENC_B);
  encState = ((encState << 2) | s) & 0x0F;
  encRaw += QDEC[encState];
}

// ---------------- I2C-Helfer ----------------
bool i2cWrite(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool i2cRead(uint8_t addr, uint8_t reg, uint8_t* buf, uint8_t len) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, len) != len) return false;
  for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

bool i2cPresent(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

// ---------------- MCP23017 ----------------
// Register (IOCON.BANK = 0, Default)
constexpr uint8_t MCP_IODIRA = 0x00, MCP_IODIRB = 0x01;
constexpr uint8_t MCP_GPPUA  = 0x0C, MCP_GPPUB  = 0x0D;
constexpr uint8_t MCP_GPIOA  = 0x12;

bool mcpInit() {
  if (!i2cPresent(MCP_ADDR)) return false;
  // GPA7/GPB7 laut Datenblatt nur Ausgang -> als Ausgang, Rest Eingang
  bool ok = i2cWrite(MCP_ADDR, MCP_IODIRA, 0x7F);
  ok &= i2cWrite(MCP_ADDR, MCP_IODIRB, 0x7F);
  ok &= i2cWrite(MCP_ADDR, MCP_GPPUA, 0x7F);  // interne Pull-ups ein
  ok &= i2cWrite(MCP_ADDR, MCP_GPPUB, 0x7F);
  return ok;
}

bool mcpRead(uint16_t& pressed) {
  uint8_t buf[2];
  if (!i2cRead(MCP_ADDR, MCP_GPIOA, buf, 2)) return false;  // GPIOA, dann GPIOB
  uint16_t raw = buf[0] | (uint16_t(buf[1]) << 8);
  pressed = ~raw & 0x7F7F;  // Taster ziehen auf GND -> LOW = gedrueckt
  return true;
}

// ---------------- LSM6DS3TR-C ----------------
constexpr uint8_t IMU_WHO_AM_I = 0x0F;  // erwartet 0x6A
constexpr uint8_t IMU_CTRL1_XL = 0x10;
constexpr uint8_t IMU_CTRL2_G  = 0x11;
constexpr uint8_t IMU_CTRL3_C  = 0x12;
constexpr uint8_t IMU_OUTX_L_G = 0x22;  // danach Gyro XYZ, dann Accel XYZ

bool imuInit() {
  uint8_t id = 0;
  if (!i2cRead(IMU_ADDR, IMU_WHO_AM_I, &id, 1) || id != 0x6A) {
    Serial.printf("IMU WHO_AM_I = 0x%02X (erwartet 0x6A)\n", id);
    return false;
  }
  bool ok = true;
  ok &= i2cWrite(IMU_ADDR, IMU_CTRL3_C, 0x44);   // BDU + Auto-Increment
  ok &= i2cWrite(IMU_ADDR, IMU_CTRL1_XL, 0x40);  // Accel 104 Hz, +-2 g
  ok &= i2cWrite(IMU_ADDR, IMU_CTRL2_G, 0x40);   // Gyro 104 Hz, 250 dps
  return ok;
}

bool imuRead() {
  uint8_t b[12];
  if (!i2cRead(IMU_ADDR, IMU_OUTX_L_G, b, 12)) return false;
  auto s16 = [&](int i) { return int16_t(b[i] | (b[i + 1] << 8)); };
  const float G_SENS = 0.00875f;   // dps/LSB bei 250 dps
  const float A_SENS = 0.000061f;  // g/LSB bei +-2 g
  gx = s16(0) * G_SENS;  gy = s16(2) * G_SENS;  gz = s16(4) * G_SENS;
  ax = s16(6) * A_SENS;  ay = s16(8) * A_SENS;  az = s16(10) * A_SENS;
  return true;
}

// ---------------- I2C-Scan beim Start ----------------
void scanAndShow() {
  char line[32];
  display.clearBuffer();
  display.setFont(u8g2_font_6x10_tf);
  display.drawStr(0, 10, "HomeCon HW-Test");
  display.drawStr(0, 22, "I2C-Scan:");
  int y = 34, x = 0;
  Serial.println("I2C-Scan:");
  for (uint8_t a = 1; a < 127; a++) {
    if (i2cPresent(a)) {
      Serial.printf("  gefunden: 0x%02X\n", a);
      snprintf(line, sizeof(line), "0x%02X", a);
      display.drawStr(x, y, line);
      x += 32;
      if (x > 100) { x = 0; y += 12; }
    }
  }
  display.sendBuffer();
  delay(2000);
}

// ---------------- Anzeige ----------------
void drawScreen(int32_t encCount) {
  char line[40];
  display.clearBuffer();
  display.setFont(u8g2_font_5x8_tf);
  display.setFontMode(1);
  display.setDrawColor(1);

  // Zeile 1+2: IMU
  if (imuOk) {
    snprintf(line, sizeof(line), "A %+5.2f %+5.2f %+5.2f", ax, ay, az);
    display.drawStr(0, 8, line);
    snprintf(line, sizeof(line), "G %+5.0f %+5.0f %+5.0f", gx, gy, gz);
    display.drawStr(0, 17, line);
  } else {
    display.drawStr(0, 8, "IMU FEHLER (0x6A)");
  }

  // Zeile 3: Drehgeber + zuletzt gedrueckt
  snprintf(line, sizeof(line), "Enc %+4ld  %s", (long)encCount, mcpOk ? lastPressed : "MCP FEHLER");
  display.drawStr(0, 27, line);

  // Kaestchen fuer alle Taster (2 Reihen a 7)
  const int W = 18, H = 15;
  for (int i = 0; i < NUM_BUTTONS; i++) {
    const Button& b = BUTTONS[i];
    bool on = (b.bit == 255) ? encPressed : (mcpPressed >> b.bit) & 1;
    int x = (i % 7) * W + 1;
    int y = 33 + (i / 7) * (H + 1);
    display.setDrawColor(1);
    if (on) display.drawBox(x, y, W - 2, H);
    else    display.drawFrame(x, y, W - 2, H);
    display.setDrawColor(2);  // XOR -> Schrift immer lesbar
    int tw = display.getStrWidth(b.shortName);
    display.drawStr(x + (W - 2 - tw) / 2, y + 11, b.shortName);
  }
  display.setDrawColor(1);
  display.sendBuffer();
}

// ---------------- Setup / Loop ----------------
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\nHomeCon HW-Test");

  Wire.begin(PIN_SDA, PIN_SCL, 400000);

  // Display-Adresse automatisch waehlen
  if (!i2cPresent(0x3C) && i2cPresent(0x3D)) displayAddr = 0x3D;
  display.setI2CAddress(displayAddr << 1);
  display.setBusClock(400000);
  display.begin();

  scanAndShow();

  mcpOk = mcpInit();
  imuOk = imuInit();
  Serial.printf("MCP23017: %s, IMU: %s, Display @0x%02X\n",
                mcpOk ? "OK" : "FEHLER", imuOk ? "OK" : "FEHLER", displayAddr);

  pinMode(PIN_ENC_A, INPUT_PULLUP);
  pinMode(PIN_ENC_B, INPUT_PULLUP);
  pinMode(PIN_ENC_SW, INPUT_PULLUP);
  encState = (digitalRead(PIN_ENC_A) << 1) | digitalRead(PIN_ENC_B);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), encoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_B), encoderISR, CHANGE);
}

void loop() {
  static uint16_t prevMcp = 0;
  static bool prevEnc = false;
  static int32_t prevCount = 0;
  static uint32_t lastPrint = 0;

  // Taster MCP
  if (mcpOk) {
    uint16_t p;
    if (mcpRead(p)) mcpPressed = p;
    uint16_t newPress = mcpPressed & ~prevMcp;
    for (int i = 0; i < NUM_BUTTONS && newPress; i++) {
      if (BUTTONS[i].bit != 255 && (newPress >> BUTTONS[i].bit) & 1) {
        lastPressed = BUTTONS[i].longName;
        Serial.printf("gedrueckt: %s\n", lastPressed);
      }
    }
    prevMcp = mcpPressed;
  }

  // Drehgeber-Taster
  encPressed = digitalRead(PIN_ENC_SW) == LOW;
  if (encPressed && !prevEnc) {
    lastPressed = "ENC-TASTE";
    Serial.println("gedrueckt: ENC-TASTE");
  }
  prevEnc = encPressed;

  // Drehgeber: 4 Flanken = 1 Raste
  noInterrupts();
  int32_t raw = encRaw;
  interrupts();
  int32_t count = raw / 4;
  if (count != prevCount) {
    Serial.printf("Drehgeber: %ld\n", (long)count);
    prevCount = count;
  }

  // IMU
  if (imuOk) imuRead();

  if (millis() - lastPrint > 500) {
    lastPrint = millis();
    if (imuOk)
      Serial.printf("A[g] %+.2f %+.2f %+.2f  G[dps] %+.1f %+.1f %+.1f\n", ax, ay, az, gx, gy, gz);
  }

  drawScreen(count);
  delay(20);  // ~40 fps reicht locker
}
