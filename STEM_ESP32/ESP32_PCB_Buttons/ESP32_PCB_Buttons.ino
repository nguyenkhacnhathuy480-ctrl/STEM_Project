#include <Arduino.h>
#include <DHT.h>
#include <Wire.h>
#include <U8g2lib.h>

constexpr uint8_t BUZZER_PIN = 14;
constexpr uint8_t POT_PIN = 34;
constexpr uint8_t SERVO_PIN = 13;
constexpr uint8_t DHT_PIN = 32;
constexpr uint8_t OLED_SDA = 21;
constexpr uint8_t OLED_SCL = 22;
constexpr uint32_t OLED_I2C_HZ = 100000;
constexpr uint32_t LED_PWM_HZ = 1000;
constexpr uint8_t LED_PWM_BITS = 10;
constexpr uint16_t LED_PWM_MAX = (1u << LED_PWM_BITS) - 1;
constexpr uint32_t SERVO_PWM_HZ = 50;
constexpr uint8_t SERVO_PWM_BITS = 14;
constexpr uint32_t SERVO_PERIOD_US = 1000000 / SERVO_PWM_HZ;
constexpr int SERVO_MIN_ANGLE = 0;
constexpr int SERVO_MAX_ANGLE = 90;
constexpr int SERVO_ANGLE_SPAN = SERVO_MAX_ANGLE - SERVO_MIN_ANGLE;
constexpr int SERVO_MIN_PULSE_US = 1000;
constexpr int SERVO_MAX_PULSE_US = 2000;
constexpr uint16_t ADC_MAX = 4095;
constexpr uint8_t POT_SAMPLES = 8;
constexpr uint32_t POT_INTERVAL_MS = 30;
constexpr uint32_t SERVO_POT_INTERVAL_MS = 8;
constexpr int SERVO_ADC_END_MARGIN = 64;
constexpr uint32_t DHT_STARTUP_MS = 1000;
constexpr uint32_t DHT_INTERVAL_MS = 2500;

constexpr uint32_t DEBOUNCE_MS = 25;
constexpr uint32_t BEEP_MS = 100;
constexpr uint32_t BEEP_GAP_MS = 60;
constexpr uint32_t OLED_STARTUP_MS = 300;
constexpr uint32_t OLED_RETRY_MS = 2000;
constexpr uint8_t OLED_TILE_COLS = 16;
constexpr uint8_t OLED_TILE_ROWS = 8;

struct Button {
  uint8_t pin;
  const char* label;
  bool rawPressed = false;
  bool pressed = false;
  uint32_t changedAt = 0;
};

// The order and GPIO numbers follow the labels printed on the PCB.
Button buttons[] = {
    {16, "BUTTON 1"},
    {18, "BUTTON 2"},
    {17, "BUTTON 3"},
    {19, "BUTTON 4"},
};
constexpr size_t BUTTON_COUNT = sizeof(buttons) / sizeof(buttons[0]);
constexpr size_t LED_SELECT_BUTTON = 0;  // BUTTON 1
constexpr size_t SERVO_BUTTON = 1;       // BUTTON 2
constexpr size_t TEMPERATURE_BUTTON = 2; // BUTTON 3
constexpr size_t DISPLAY_BUTTON = 3;     // BUTTON 4

struct Led {
  uint8_t pin;
  const char* color;
  uint8_t brightness = 0;
};

Led leds[] = {{25, "XANH"}, {27, "DO"}, {26, "VANG"}};
constexpr size_t LED_COUNT = sizeof(leds) / sizeof(leds[0]);
size_t selectedLed = 0;
uint32_t lastPotReadAt = 0;
int servoAngle = (SERVO_MIN_ANGLE + SERVO_MAX_ANGLE) / 2;
bool servoReady = false;
enum class ControlMode { Led, Servo, Temperature };
ControlMode controlMode = ControlMode::Led;
void selectControlMode(ControlMode nextMode);
enum class TemperatureState { Waiting, Valid, Error };
TemperatureState temperatureState = TemperatureState::Waiting;
DHT dht(DHT_PIN, DHT11);
uint32_t lastDhtReadAt = 0;
int temperatureC = 0;

// DisplayModule recommends the SSD1306 128x64 profile for its SSD1315 OLED.
U8G2_SSD1306_128X64_NONAME_F_HW_I2C oled(U8G2_R0, U8X8_PIN_NONE, OLED_SCL, OLED_SDA);
bool oledBusReady = false;
bool oledReady = false;
bool oledProbed = false;
bool oledFrameSent = false;
uint8_t oledTransferError = 0;
uint32_t lastOledCheckAt = 0;
int lastButton = -1;
bool showOverview = false;
bool displayDirty = true;
uint8_t nextOledRow = OLED_TILE_ROWS;

enum class BuzzerPhase { Idle, Beeping, Gap };
BuzzerPhase buzzerPhase = BuzzerPhase::Idle;
uint32_t buzzerChangedAt = 0;
unsigned int pendingBeeps = 0;

uint8_t oledI2cTransfer(u8x8_t* display, uint8_t message, uint8_t length, void* data) {
  if (message != U8X8_MSG_BYTE_END_TRANSFER) {
    return u8x8_byte_arduino_hw_i2c(display, message, length, data);
  }

  // U8g2's default Arduino callback discards the I2C transfer status.
  const uint8_t error = Wire.endTransmission();
  if (error != 0) {
    oledTransferError = error;
  }
  return error == 0;
}

void updateLedDuty() {
  const Led& led = leds[selectedLed];
  const uint32_t duty = (led.brightness * uint32_t{LED_PWM_MAX} + 50) / 100;
  ledcWrite(led.pin, duty);
  displayDirty = true;
}

uint32_t samplePotentiometer() {
  uint32_t total = 0;
  for (uint8_t i = 0; i < POT_SAMPLES; ++i) {
    total += analogRead(POT_PIN);
  }
  return total;
}

uint8_t potPercent(uint32_t total) {
  constexpr uint32_t sampleMax = ADC_MAX * POT_SAMPLES;
  return (total * 100 + sampleMax / 2) / sampleMax;
}

void activateSelectedLed() {
  leds[selectedLed].brightness = potPercent(samplePotentiometer());
  updateLedDuty();
}

void readPotentiometer(bool forceServo) {
  const uint32_t total = samplePotentiometer();
  if (controlMode == ControlMode::Servo) {
    // Small end bands let the knob reach both commands despite ADC variation.
    constexpr int sampleMin = SERVO_ADC_END_MARGIN * POT_SAMPLES;
    constexpr int sampleMax = (ADC_MAX - SERVO_ADC_END_MARGIN) * POT_SAMPLES;
    constexpr int sampleSpan = sampleMax - sampleMin;
    const int offset = constrain(static_cast<int>(total), sampleMin, sampleMax) - sampleMin;
    const int angle = SERVO_MIN_ANGLE + (offset * SERVO_ANGLE_SPAN + sampleSpan / 2) / sampleSpan;
    if (forceServo || angle != servoAngle) {
      servoAngle = angle;
      if (servoReady) {
        const uint32_t pulseUs = map(angle, SERVO_MIN_ANGLE, SERVO_MAX_ANGLE,
                                     SERVO_MIN_PULSE_US, SERVO_MAX_PULSE_US);
        const uint32_t duty = (pulseUs * (1UL << SERVO_PWM_BITS) + SERVO_PERIOD_US / 2) / SERVO_PERIOD_US;
        ledcWrite(SERVO_PIN, duty);
      }
      displayDirty = true;
    }
    return;
  }

  Led& led = leds[selectedLed];
  const uint8_t brightness = potPercent(total);
  if (brightness != led.brightness) {
    led.brightness = brightness;
    updateLedDuty();
  }
}

void updateTemperature(uint32_t now) {
  if (now - lastDhtReadAt < DHT_INTERVAL_MS) {
    return;
  }
  lastDhtReadAt = now;
  const float reading = dht.readTemperature();
  if (!isfinite(reading)) {
    if (temperatureState != TemperatureState::Error) {
      Serial.println("Loi DHT11 tren GPIO32. Se thu lai.");
      displayDirty = true;
    }
    temperatureState = TemperatureState::Error;
    return;
  }
  const int rounded = lroundf(reading);
  if (temperatureState != TemperatureState::Valid || rounded != temperatureC) {
    displayDirty = true;
  }
  temperatureC = rounded;
  temperatureState = TemperatureState::Valid;
  Serial.printf("DHT11: %d C\n", temperatureC);
}

void selectControlMode(ControlMode nextMode) {
  if (controlMode == nextMode) {
    return;
  }
  if (controlMode == ControlMode::Led) {
    ledcWrite(leds[selectedLed].pin, 0);
  } else if (controlMode == ControlMode::Servo && servoReady) {
    ledcWrite(SERVO_PIN, 0);
  }

  controlMode = nextMode;
  displayDirty = true;
  if (controlMode == ControlMode::Led) {
    activateSelectedLed();
    Serial.println("CHE DO LED");
  } else if (controlMode == ControlMode::Servo) {
    readPotentiometer(true);
    Serial.println("CHE DO SERVO");
  } else {
    Serial.println("CHE DO NHIET DO");
  }
}

void scanButtons(uint32_t now) {
  for (size_t i = 0; i < BUTTON_COUNT; ++i) {
    Button& button = buttons[i];
    const bool reading = digitalRead(button.pin) == LOW;
    if (reading != button.rawPressed) {
      button.rawPressed = reading;
      button.changedAt = now;
    }
    if (button.rawPressed == button.pressed || now - button.changedAt < DEBOUNCE_MS) {
      continue;
    }
    button.pressed = button.rawPressed;
    displayDirty = true;
    if (button.pressed) {
      lastButton = i;
      ++pendingBeeps;
      Serial.println(button.label);
      if (i == DISPLAY_BUTTON) {
        showOverview = !showOverview;
        Serial.println(showOverview ? "OLED TONG QUAN" : "OLED DIEU KHIEN");
      } else if (i == LED_SELECT_BUTTON) {
        if (controlMode == ControlMode::Led) {
          ledcWrite(leds[selectedLed].pin, 0);
          selectedLed = (selectedLed + 1) % LED_COUNT;
          activateSelectedLed();
          Serial.printf("LED %s\n", leds[selectedLed].color);
        } else {
          selectControlMode(ControlMode::Led);
        }
      } else if (i == SERVO_BUTTON) {
        selectControlMode(ControlMode::Servo);
      } else if (i == TEMPERATURE_BUTTON) {
        selectControlMode(ControlMode::Temperature);
      }
    }
  }
}

void updateBuzzer(uint32_t now) {
  if (buzzerPhase == BuzzerPhase::Beeping && now - buzzerChangedAt >= BEEP_MS) {
    digitalWrite(BUZZER_PIN, LOW);
    buzzerPhase = BuzzerPhase::Gap;
    buzzerChangedAt = now;
  }
  if (buzzerPhase == BuzzerPhase::Gap && now - buzzerChangedAt >= BEEP_GAP_MS) {
    buzzerPhase = BuzzerPhase::Idle;
  }
  if (buzzerPhase == BuzzerPhase::Idle && pendingBeeps > 0) {
    --pendingBeeps;
    digitalWrite(BUZZER_PIN, HIGH);
    buzzerPhase = BuzzerPhase::Beeping;
    buzzerChangedAt = now;
  }
}

void drawOverview() {
  oled.setFont(u8g2_font_5x8_tr);
  oled.drawStr(2, 9, "TONG QUAN");
  const char* modeName = "LED";
  if (controlMode == ControlMode::Servo) {
    modeName = "SERVO";
  } else if (controlMode == ControlMode::Temperature) {
    modeName = "DHT11";
  }
  const uint8_t modeWidth = oled.getStrWidth(modeName);
  oled.drawRBox(125 - modeWidth - 6, 1, modeWidth + 6, 10, 2);
  oled.setDrawColor(0);
  oled.drawStr(122 - modeWidth, 9, modeName);
  oled.setDrawColor(1);

  char value[12];
  constexpr uint8_t barX = 37;
  constexpr uint8_t barWidth = 62;
  constexpr uint8_t barFillWidth = barWidth - 4;
  for (size_t i = 0; i < LED_COUNT; ++i) {
    const uint8_t y = 14 + i * 9;
    if (controlMode == ControlMode::Led && i == selectedLed) {
      oled.drawDisc(4, y + 2, 2);
    }
    oled.drawStr(10, y + 6, leds[i].color);
    const uint8_t brightness = leds[i].brightness;
    oled.drawRFrame(barX, y, barWidth, 6, 2);
    const uint8_t fill = (brightness * barFillWidth + 50) / 100;
    if (fill > 0) {
      oled.drawBox(barX + 2, y + 2, fill, 2);
    }
    snprintf(value, sizeof(value), "%u%%", unsigned(brightness));
    oled.drawStr(126 - oled.getStrWidth(value), y + 6, value);
  }

  oled.drawHLine(2, 41, 124);
  oled.drawStr(3, 51, "GOC SERVO");
  oled.drawStr(68, 51, "NHIET DO");
  oled.drawVLine(62, 45, 18);
  oled.setFont(u8g2_font_helvB10_tr);
  snprintf(value, sizeof(value), "%d", servoAngle);
  oled.drawStr(3, 63, value);
  oled.drawCircle(6 + oled.getStrWidth(value), 55, 2);
  if (temperatureState == TemperatureState::Valid) {
    snprintf(value, sizeof(value), "%d", temperatureC);
    oled.drawStr(68, 63, value);
    const uint8_t unitX = 71 + oled.getStrWidth(value);
    oled.drawCircle(unitX, 55, 2);
    oled.drawStr(unitX + 4, 63, "C");
  } else {
    oled.drawStr(68, 63, "--");
  }
}

void drawDisplayFrame() {
  oled.clearBuffer();
  oled.setDrawColor(1);
  oled.setFontMode(1);
  if (showOverview) {
    drawOverview();
    return;
  }

  const char* heading = "CHE DO";
  const char* mode = "";
  const char* measurement = "";
  const char* hint = nullptr;
  int reading = 0;
  int barPercent = 0;
  bool readingReady = true;
  switch (controlMode) {
    case ControlMode::Led:
      heading = "LED CHON";
      mode = leds[selectedLed].color;
      measurement = "DO SANG";
      reading = barPercent = leds[selectedLed].brightness;
      break;
    case ControlMode::Servo:
      mode = "SERVO";
      measurement = "GOC DAT";
      reading = servoAngle;
      barPercent = ((servoAngle - SERVO_MIN_ANGLE) * 100 + SERVO_ANGLE_SPAN / 2) / SERVO_ANGLE_SPAN;
      break;
    case ControlMode::Temperature:
      mode = "DHT11";
      measurement = "NHIET DO";
      reading = temperatureC;
      readingReady = temperatureState == TemperatureState::Valid;
      if (temperatureState == TemperatureState::Waiting) {
        hint = "DANG DOC CAM BIEN";
      } else if (temperatureState == TemperatureState::Error) {
        hint = "KIEM TRA DHT11";
      }
      break;
  }

  oled.setFont(u8g2_font_5x8_tr);
  oled.drawStr(3, 9, heading);
  oled.drawStr(75, 8, measurement);
  oled.drawVLine(58, 4, 26);

  oled.setFont(u8g2_font_helvB10_tr);
  oled.drawStr(3, 28, mode);
  if (controlMode == ControlMode::Led) {
    oled.drawStr(115, 30, "%");
  } else if (controlMode == ControlMode::Servo) {
    oled.drawCircle(120, 15, 3);
  } else if (readingReady) {
    oled.drawCircle(117, 16, 2);
    oled.drawStr(116, 30, "C");
  }
  char value[12] = "--";
  if (readingReady) {
    snprintf(value, sizeof(value), "%d", reading);
  }
  oled.setFont(u8g2_font_logisoso20_tn);
  oled.drawStr(112 - oled.getStrWidth(value), 31, value);

  if (hint) {
    oled.setFont(u8g2_font_5x8_tr);
    oled.drawStr((128 - oled.getStrWidth(hint)) / 2, 40, hint);
  } else if (controlMode != ControlMode::Temperature) {
    constexpr uint8_t barWidth = 124;
    constexpr uint8_t barFillWidth = barWidth - 4;
    const uint8_t filled = (barPercent * barFillWidth + 50) / 100;
    oled.drawRFrame(2, 33, barWidth, 8, 2);
    if (filled > 0) {
      oled.drawBox(4, 35, filled, 4);
    }
  }

  oled.setFont(u8g2_font_5x8_tr);
  for (size_t i = 0; i < BUTTON_COUNT; ++i) {
    const uint8_t x = 2 + (i % 2) * 63;
    const uint8_t y = 43 + (i / 2) * 11;
    if (lastButton == static_cast<int>(i)) {
      oled.drawRBox(x, y, 61, 10, 2);
      oled.setDrawColor(0);
    } else {
      oled.drawRFrame(x, y, 61, 10, 2);
    }
    oled.drawStr(x + 6, y + 8, buttons[i].label);
    if (buttons[i].pressed) {
      oled.drawDisc(x + 53, y + 5, 2);
    }
    oled.setDrawColor(1);
  }
}

void updateDisplay() {
  if (nextOledRow == OLED_TILE_ROWS) {
    if (!displayDirty) {
      return;
    }
    drawDisplayFrame();
    displayDirty = false;
    nextOledRow = 0;
  }
  // Return to the buttons and buzzer between I2C transfers.
  oled.updateDisplayArea(0, nextOledRow, OLED_TILE_COLS, 1);
  ++nextOledRow;
  if (nextOledRow == OLED_TILE_ROWS && !oledFrameSent && oledTransferError == 0) {
    oledFrameSent = true;
    Serial.println("OLED: da gui du giao dien 128x64.");
  }
}

void probeDisplay() {
  const uint8_t addresses[] = {0x3C, 0x3D};
  uint8_t errors[2] = {};
  for (size_t i = 0; i < sizeof(addresses); ++i) {
    Wire.beginTransmission(addresses[i]);
    errors[i] = Wire.endTransmission();
    if (errors[i] != 0) {
      continue;
    }

    oled.setI2CAddress(addresses[i] << 1);
    oled.setBusClock(OLED_I2C_HZ);
    oledTransferError = 0;
    oled.initDisplay();
    oled.setPowerSave(0);
    errors[i] = oledTransferError;
    if (errors[i] != 0) {
      continue;
    }
    displayDirty = true;
    nextOledRow = OLED_TILE_ROWS;
    oledFrameSent = false;
    oledReady = true;
    Serial.printf("OLED OK: 0x%02X\n", addresses[i]);
    return;
  }
  if (!oledProbed) {
    Serial.printf("OLED chua phan hoi: 0x3C=%u, 0x3D=%u. Se thu lai.\n",
                  errors[0], errors[1]);
  }
}

void serviceDisplay(uint32_t now) {
  if (!oledBusReady) {
    return;
  }
  if (!oledReady) {
    const uint32_t interval = oledProbed ? OLED_RETRY_MS : OLED_STARTUP_MS;
    if (now - lastOledCheckAt >= interval) {
      lastOledCheckAt = now;
      probeDisplay();
      oledProbed = true;
    }
    return;
  }

  // Check the display even when the interface has not changed for a while.
  if (now - lastOledCheckAt >= OLED_RETRY_MS) {
    lastOledCheckAt = now;
    oled.setPowerSave(0);
  }
  if (oledTransferError == 0) {
    updateDisplay();
  }
  if (oledTransferError != 0) {
    Serial.printf("OLED mat ket noi, loi I2C %u. Se thu lai.\n", unsigned(oledTransferError));
    oledReady = false;
    lastOledCheckAt = now;
  }
}

void setup() {
  Serial.begin(115200);
  Serial.println("BUTTON 1-4 | LED THEO BIEN TRO | SERVO 0-90 | OLED TONG QUAN");
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  for (Button& button : buttons) {
    pinMode(button.pin, INPUT_PULLUP);
    button.rawPressed = button.pressed = digitalRead(button.pin) == LOW;
    button.changedAt = millis();
  }
  for (const Led& led : leds) {
    pinMode(led.pin, OUTPUT);
    digitalWrite(led.pin, LOW);
    if (ledcAttach(led.pin, LED_PWM_HZ, LED_PWM_BITS)) {
      ledcWrite(led.pin, 0);
    } else {
      Serial.printf("Khong khoi tao duoc PWM GPIO%u\n", led.pin);
    }
  }
  pinMode(SERVO_PIN, OUTPUT);
  digitalWrite(SERVO_PIN, LOW);
  servoReady = ledcAttach(SERVO_PIN, SERVO_PWM_HZ, SERVO_PWM_BITS);
  if (servoReady) {
    ledcWrite(SERVO_PIN, 0);
  } else {
    Serial.println("Khong khoi tao duoc PWM servo GPIO13.");
  }
  analogReadResolution(12);
  activateSelectedLed();
  lastPotReadAt = millis();
  dht.begin();
  lastDhtReadAt = millis() - (DHT_INTERVAL_MS - DHT_STARTUP_MS);
  oledBusReady = Wire.begin(OLED_SDA, OLED_SCL, OLED_I2C_HZ);
  if (oledBusReady) {
    Wire.setTimeOut(20);
    oled.getU8x8()->byte_cb = oledI2cTransfer;
    lastOledCheckAt = millis();
  } else {
    Serial.println("Khong khoi tao duoc I2C.");
  }
}

void loop() {
  const uint32_t now = millis();
  scanButtons(now);
  updateBuzzer(now);
  const uint32_t potInterval = controlMode == ControlMode::Servo ? SERVO_POT_INTERVAL_MS : POT_INTERVAL_MS;
  if (controlMode == ControlMode::Temperature) {
    updateTemperature(now);
  } else if (now - lastPotReadAt >= potInterval) {
    lastPotReadAt = now;
    readPotentiometer(false);
  }

  serviceDisplay(now);
}
