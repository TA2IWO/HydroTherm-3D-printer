/*
  ENDER 3 V2 - COOLING CONTROLLER
  ESP32-C6 SuperMini (MakerGO)

  GPIO0  : Water NTC
  GPIO1  : Printer 24V voltage detection (100k + 10k divider)
  GPIO2  : Pump MOSFET
  GPIO3  : Relay
  GPIO4  : Buzzer
  GPIO6  : Physical button
  GPIO8  : External WS2812B strip DATA (lighting only)
  GPIO15 : Onboard blue LED - Fan simulation only

  NOTE: The onboard RGB LED is also wired to GPIO8 and shares the strip
        data line. With the strip on GPIO8, pixel 0 is kept black so the
        onboard RGB LED stays off (strip then lights 14 LEDs).
        If the strip data wire is moved to GPIO7, set
        STRIP_LED_PIN to 7 and SKIP_FIRST_PIXEL to false
        (all 15 LEDs are then used for lighting).

  HOMESPAN: Single accessory (no bridge) containing 4 services:
            temperature sensor, light, fan percentage (read-only,
            shown through a humidity sensor service), melody switch.

  BUTTON: Short press toggles light. Long press fades color temperature
          in one direction and stops at the limit (warm yellow / cool white).
          Direction alternates on every long press. When a limit is
          reached the strip blinks twice.

  Libraries:
  - HomeSpan
  - Adafruit NeoPixel
  - Preferences
*/

#include <Arduino.h>
#include <HomeSpan.h>
#include <Adafruit_NeoPixel.h>
#include <Preferences.h>
#include <math.h>

// ============================================================
// PIN CONFIGURATION
// ============================================================

#define WATER_NTC_PIN       0
#define PRINTER_VOLTAGE_PIN 1
#define PUMP_MOSFET_PIN     2
#define RELAY_PIN           3
#define BUZZER_PIN          4
#define BUTTON_PIN          6

#define STRIP_LED_PIN       8
#define FAN_LED_PIN         15

// true  : strip on GPIO8 (shares data with onboard RGB LED), pixel 0 stays black
// false : strip on GPIO7 (or any pin not shared with the onboard RGB LED)
#define SKIP_FIRST_PIXEL    true

// Set to false if the onboard blue LED turns on when the pin is LOW
#define FAN_LED_ACTIVE_HIGH true

// ============================================================
// EXTERNAL WS2812B STRIP
// ============================================================

#define LED_COUNT 15

#if SKIP_FIRST_PIXEL
  #define LED_OFFSET 1
#else
  #define LED_OFFSET 0
#endif

#define LED_DATA_COUNT (LED_COUNT + LED_OFFSET)

Adafruit_NeoPixel strip(
  LED_DATA_COUNT,
  STRIP_LED_PIN,
  NEO_GRB + NEO_KHZ800
);

// ============================================================
// NTC CONFIGURATION
// ============================================================

#define NTC_FIXED_RESISTOR  10000.0
#define NTC_R25             10000.0
#define NTC_BETA            3950.0
#define NTC_T25             298.15

#define NTC_SUPPLY_MV       3300.0
#define NTC_SAMPLES         8

// ============================================================
// VOLTAGE DIVIDER
// ============================================================

#define VOLTAGE_DIVIDER_RATIO       11.0
#define VOLTAGE_CALIBRATION         1.000
#define PRINTER_VOLTAGE_THRESHOLD   10.0
#define VOLTAGE_SAMPLES             4

// ============================================================
// FAN TEMPERATURE SETTINGS
// ============================================================

#define FAN_START_TEMP      35.0
#define FAN_MAX_TEMP        40.0

#define FAN_MIN_PERCENT     20
#define FAN_MAX_PERCENT     60

// Onboard LED brightness (percent) for the fan simulation
#define FAN_LED_MIN_PERCENT 20
#define FAN_LED_MAX_PERCENT 100

// ============================================================
// COLOR TEMPERATURE LIMITS (mired)
// 154 = coolest white, 370 = warmest yellow
// ============================================================

#define MIRED_WHITE         154
#define MIRED_YELLOW        370

// ============================================================
// TIMING
// ============================================================

#define TEMP_INTERVAL       2000UL
#define VOLTAGE_INTERVAL    500UL

#define SHUTDOWN_DELAY      600000UL
#define RELAY_OFF_DELAY     5000UL

#define BUTTON_DEBOUNCE     40UL
#define LONG_PRESS_TIME     700UL

#define COLOR_FADE_INTERVAL 30UL
// Time for a full transition from one limit to the other
#define COLOR_FADE_TIME     6000UL

// Duration of each off / on step of the limit blink (2 blinks total)
#define BLINK_STEP_TIME     150UL
#define BLINK_STEP_COUNT    4

#define RELAY_ACTIVE_HIGH true

// ============================================================
// GLOBAL VARIABLES
// ============================================================

float waterTemperature = NAN;
float printerVoltage = 0.0;

int fanPercent = 0;

bool pumpRunning = false;
bool fanRunning = false;

bool melodyEnabled = true;
bool printerVoltageDropped = false;

bool lightOn = false;

int lightBrightness = 70;
int lightMired = MIRED_YELLOW;

unsigned long lastVoltageTime = 0;
unsigned long lastTempRead = 0;
unsigned long lastVoltageRead = 0;
unsigned long shutdownStartTime = 0;

bool buttonStableState = HIGH;
bool buttonLastReading = HIGH;

unsigned long buttonChangeTime = 0;
unsigned long buttonPressTime = 0;

bool buttonLongPress = false;
bool colorFadeActive = false;

// Direction of the next fade: true = toward yellow, false = toward white
bool colorFadeToYellow = true;
float colorFadeValue = MIRED_YELLOW;

unsigned long lastColorFade = 0;

// Limit blink (strip only)
bool blinkActive = false;
bool blinkOffPhase = false;
int blinkStep = 0;
unsigned long blinkStepTime = 0;

// ============================================================
// HOMESPAN CHARACTERISTICS
// ============================================================

SpanCharacteristic *waterTempCharacteristic = nullptr;

SpanCharacteristic *fanSpeedCharacteristic = nullptr;

SpanCharacteristic *melodyPowerCharacteristic = nullptr;

SpanCharacteristic *lightPowerCharacteristic = nullptr;
SpanCharacteristic *lightColorTempCharacteristic = nullptr;

// ============================================================
// STORAGE
// ============================================================

Preferences preferences;

// ============================================================
// MELODY
// ============================================================

const int melodyNotes[] = {
  1000, 1300, 1600, 2000, 2500, 1800, 2200
};

const int melodyDurations[] = {
  200, 200, 250, 300, 400, 300, 500
};

const int melodyPauses[] = {
  50, 50, 50, 50, 50, 50, 100
};

const int melodyCount = 7;

bool melodyPlaying = false;
int melodyIndex = 0;

unsigned long melodyStepTime = 0;
bool melodyNoteActive = false;

// ============================================================
// SHUTDOWN STATE
// ============================================================

enum ShutdownState {
  SYSTEM_RUNNING,
  SHUTDOWN_MELODY,
  SHUTDOWN_WAIT,
  SYSTEM_POWER_OFF
};

ShutdownState shutdownState = SYSTEM_RUNNING;

// ============================================================
// FUNCTION DECLARATIONS
// ============================================================

void renderLEDs();
void updateFanIndicator();

float readWaterTemperature();
float readPrinterVoltage();

void pumpOn();
void pumpOff();

void updateFanControl();
void updateButton();
void updateTemperature();
void updatePrinterDetection();
void updateShutdown();
void updateMelody();

void startBlink();
void updateBlink();

void startMelody();
void stopMelody();

void restorePrinterPower();

uint32_t getWhiteColor(int mired);
void createAccessoryInfo();

// ============================================================
// HOMEKIT TEMPERATURE SENSOR
// ============================================================

struct WaterTemperatureSensor :
  Service::TemperatureSensor {

  WaterTemperatureSensor() :
    Service::TemperatureSensor() {

    waterTempCharacteristic =
      new Characteristic::CurrentTemperature(25.0);

    waterTempCharacteristic->setRange(-40, 125);

    new Characteristic::Name("Water Temperature");
  }
};

// ============================================================
// HOMEKIT LIGHT
// ============================================================

struct CoolingLight : Service::LightBulb {

  SpanCharacteristic *power;
  SpanCharacteristic *brightness;
  SpanCharacteristic *colorTemperature;

  CoolingLight() : Service::LightBulb() {

    power = new Characteristic::On(false);

    brightness = new Characteristic::Brightness(70);
    brightness->setRange(1, 100);

    colorTemperature =
      new Characteristic::ColorTemperature(MIRED_YELLOW);
    colorTemperature->setRange(MIRED_WHITE, MIRED_YELLOW);

    new Characteristic::Name("Cooling Lighting");

    lightPowerCharacteristic = power;
    lightColorTempCharacteristic = colorTemperature;
  }

  boolean update() override {

    lightOn = power->getNewVal();

    lightBrightness = brightness->getNewVal();

    lightMired = colorTemperature->getNewVal();

    colorFadeValue = (float)lightMired;

    renderLEDs();

    return true;
  }
};

// ============================================================
// HOMEKIT FAN (READ-ONLY MONITORING)
// Shown as a humidity sensor so Home displays only a percentage
// value, without a control slider.
// ============================================================

struct CoolingFan : Service::HumiditySensor {

  CoolingFan() : Service::HumiditySensor() {

    fanSpeedCharacteristic =
      new Characteristic::CurrentRelativeHumidity(0);

    fanSpeedCharacteristic->setRange(0, 100);

    new Characteristic::Name("Radiator Fan");
  }
};

// ============================================================
// HOMEKIT MELODY SWITCH
// ============================================================

struct MelodySwitch : Service::Switch {

  MelodySwitch() : Service::Switch() {

    melodyPowerCharacteristic =
      new Characteristic::On(melodyEnabled);

    new Characteristic::Name("Print Finish Melody");
  }

  boolean update() override {

    melodyEnabled =
      melodyPowerCharacteristic->getNewVal();

    preferences.putBool("melody", melodyEnabled);

    if (!melodyEnabled) {
      stopMelody();
    }

    return true;
  }
};

// ============================================================
// ACCESSORY INFORMATION
// ============================================================

void createAccessoryInfo() {

  new Service::AccessoryInformation();

  new Characteristic::Identify();

  new Characteristic::Name("Ender 3 V2 Cooling");

  new Characteristic::Manufacturer("Selim Burak Kul");

  new Characteristic::Model("ESP32-C6 Cooling Controller");

  new Characteristic::SerialNumber("ENDER3V2-001");

  new Characteristic::FirmwareRevision("1.0.0");
}

// ============================================================
// NTC TEMPERATURE
// 3.3V -- 10k fixed -- ADC -- NTC -- GND
// ============================================================

float readWaterTemperature() {

  uint32_t sum = 0;

  for (int i = 0; i < NTC_SAMPLES; i++) {
    sum += analogReadMilliVolts(WATER_NTC_PIN);
  }

  float millivolts = (float)sum / NTC_SAMPLES;

  if (millivolts <= 20.0 || millivolts >= 3050.0) {
    return NAN;
  }

  float resistance =
    NTC_FIXED_RESISTOR *
    millivolts /
    (NTC_SUPPLY_MV - millivolts);

  float temperatureKelvin =
    1.0 /
    (
      log(resistance / NTC_R25) / NTC_BETA +
      1.0 / NTC_T25
    );

  return temperatureKelvin - 273.15;
}

// ============================================================
// PRINTER VOLTAGE
// ============================================================

float readPrinterVoltage() {

  uint32_t sum = 0;

  for (int i = 0; i < VOLTAGE_SAMPLES; i++) {
    sum += analogReadMilliVolts(PRINTER_VOLTAGE_PIN);
  }

  float adcVoltage = ((float)sum / VOLTAGE_SAMPLES) / 1000.0;

  return adcVoltage *
         VOLTAGE_DIVIDER_RATIO *
         VOLTAGE_CALIBRATION;
}

// ============================================================
// PUMP
// ============================================================

void pumpOn() {

  digitalWrite(PUMP_MOSFET_PIN, HIGH);

  pumpRunning = true;
}

void pumpOff() {

  digitalWrite(PUMP_MOSFET_PIN, LOW);

  pumpRunning = false;
}

// ============================================================
// ONBOARD BLUE LED - FAN INDICATOR
// GPIO15 ONLY
// 0%        -> off
// 20% fan   -> 20% LED brightness
// 60% fan   -> 100% LED brightness (linear in between)
// ============================================================

void updateFanIndicator() {

  int ledPercent = 0;

  if (fanPercent > 0) {

    ledPercent =
      FAN_LED_MIN_PERCENT +
      ((fanPercent - FAN_MIN_PERCENT) *
       (FAN_LED_MAX_PERCENT - FAN_LED_MIN_PERCENT)) /
      (FAN_MAX_PERCENT - FAN_MIN_PERCENT);
  }

  ledPercent = constrain(ledPercent, 0, 100);

  int ledBrightness = (ledPercent * 255) / 100;

  if (!FAN_LED_ACTIVE_HIGH) {
    ledBrightness = 255 - ledBrightness;
  }

  analogWrite(FAN_LED_PIN, ledBrightness);
}

// ============================================================
// FAN CONTROL
// ============================================================

void updateFanControl() {

  if (isnan(waterTemperature)) {

    fanPercent = 0;
    fanRunning = false;
  }

  else if (waterTemperature < FAN_START_TEMP) {

    fanPercent = 0;
    fanRunning = false;
  }

  else if (waterTemperature >= FAN_MAX_TEMP) {

    fanPercent = FAN_MAX_PERCENT;
    fanRunning = true;
  }

  else {

    float ratio =
      (waterTemperature - FAN_START_TEMP) /
      (FAN_MAX_TEMP - FAN_START_TEMP);

    fanPercent =
      FAN_MIN_PERCENT +
      (int)(
        ratio *
        (FAN_MAX_PERCENT - FAN_MIN_PERCENT)
      );

    fanRunning = true;
  }

  if (shutdownState != SYSTEM_RUNNING) {

    fanPercent = 0;
    fanRunning = false;
  }

  // Only the onboard blue LED (GPIO15) is controlled here.
  updateFanIndicator();

  if (fanSpeedCharacteristic) {

    fanSpeedCharacteristic->setVal(
      (float)fanPercent
    );
  }
}

// ============================================================
// COLOR TEMPERATURE
// ============================================================

uint32_t getWhiteColor(int mired) {

  float ratio =
    constrain((370.0 - mired) / 216.0, 0.0, 1.0);

  uint8_t red =
    255 - (54 * ratio);

  uint8_t green =
    147 + (79 * ratio);

  uint8_t blue =
    41 + (214 * ratio);

  return strip.Color(red, green, blue);
}

// ============================================================
// EXTERNAL WS2812B STRIP
// Lighting only. Pixel 0 stays black when SKIP_FIRST_PIXEL is
// true, so the onboard RGB LED (shared GPIO8 data) stays off.
// During the limit blink "off" phase the strip is black.
// ============================================================

void renderLEDs() {

  uint8_t brightnessValue =
    map(lightBrightness, 0, 100, 0, 255);

  strip.setBrightness(brightnessValue);

  uint32_t lightColor =
    getWhiteColor(lightMired);

#if SKIP_FIRST_PIXEL
  strip.setPixelColor(0, 0);
#endif

  for (int i = LED_OFFSET; i < LED_DATA_COUNT; i++) {

    if (lightOn && !blinkOffPhase) {
      strip.setPixelColor(i, lightColor);
    }
    else {
      strip.setPixelColor(i, 0);
    }
  }

  strip.show();
}

// ============================================================
// LIMIT BLINK (NON-BLOCKING)
// Off - On - Off - On  => two blinks
// ============================================================

void startBlink() {

  blinkActive = true;
  blinkStep = 0;
  blinkStepTime = millis();
  blinkOffPhase = true;

  renderLEDs();
}

void updateBlink() {

  if (!blinkActive) {
    return;
  }

  unsigned long now = millis();

  if (now - blinkStepTime < BLINK_STEP_TIME) {
    return;
  }

  blinkStepTime = now;
  blinkStep++;

  if (blinkStep >= BLINK_STEP_COUNT) {

    blinkActive = false;
    blinkOffPhase = false;
  }

  else {

    // Even steps: off, odd steps: on
    blinkOffPhase = (blinkStep % 2 == 0);
  }

  renderLEDs();
}

// ============================================================
// PHYSICAL BUTTON
// SHORT PRESS: LIGHT ON/OFF
// LONG PRESS: COLOR TEMPERATURE FADE IN ONE DIRECTION,
//             STOPS AT YELLOW OR WHITE LIMIT (NO LOOP)
//             AND BLINKS TWICE AT THE LIMIT
// RELEASE: FADE STOPS, NEXT LONG PRESS GOES THE OTHER WAY
// ============================================================

void updateButton() {

  bool reading = digitalRead(BUTTON_PIN);

  if (reading != buttonLastReading) {

    buttonChangeTime = millis();

    buttonLastReading = reading;
  }

  if (millis() - buttonChangeTime < BUTTON_DEBOUNCE) {
    return;
  }

  if (reading != buttonStableState) {

    buttonStableState = reading;

    if (buttonStableState == LOW) {

      buttonPressTime = millis();

      buttonLongPress = false;
      colorFadeActive = false;
    }

    else {

      if (!buttonLongPress) {

        lightOn = !lightOn;

        renderLEDs();

        if (lightPowerCharacteristic) {
          lightPowerCharacteristic->setVal(lightOn);
        }
      }

      else {

        // Fade finished: report final color temperature to HomeKit
        if (lightColorTempCharacteristic) {
          lightColorTempCharacteristic->setVal(lightMired);
        }

        // Next long press goes in the opposite direction
        colorFadeToYellow = !colorFadeToYellow;
      }

      colorFadeActive = false;
    }
  }

  if (buttonStableState == LOW) {

    if (
      !buttonLongPress &&
      millis() - buttonPressTime >= LONG_PRESS_TIME
    ) {

      buttonLongPress = true;
      colorFadeActive = true;

      lightOn = true;

      // Cancel any running limit blink
      blinkActive = false;
      blinkOffPhase = false;

      // If already at a limit, go the other way
      if (lightMired <= MIRED_WHITE) {
        colorFadeToYellow = true;
      }
      else if (lightMired >= MIRED_YELLOW) {
        colorFadeToYellow = false;
      }

      colorFadeValue = (float)lightMired;
      lastColorFade = millis();

      renderLEDs();

      if (lightPowerCharacteristic) {
        lightPowerCharacteristic->setVal(true);
      }
    }
  }

  if (colorFadeActive) {

    unsigned long now = millis();

    if (now - lastColorFade >= COLOR_FADE_INTERVAL) {

      float step =
        (float)(MIRED_YELLOW - MIRED_WHITE) *
        (float)(now - lastColorFade) /
        (float)COLOR_FADE_TIME;

      lastColorFade = now;

      bool limitReached = false;

      if (colorFadeToYellow) {

        colorFadeValue += step;

        if (colorFadeValue >= MIRED_YELLOW) {
          colorFadeValue = MIRED_YELLOW;
          colorFadeActive = false;   // reached yellow limit, stop
          limitReached = true;
        }
      }

      else {

        colorFadeValue -= step;

        if (colorFadeValue <= MIRED_WHITE) {
          colorFadeValue = MIRED_WHITE;
          colorFadeActive = false;   // reached white limit, stop
          limitReached = true;
        }
      }

      lightMired = (int)(colorFadeValue + 0.5);

      renderLEDs();

      if (limitReached) {
        startBlink();
      }
    }
  }
}

// ============================================================
// MELODY
// ============================================================

void startMelody() {

  if (!melodyEnabled) {

    melodyPlaying = false;

    noTone(BUZZER_PIN);

    return;
  }

  melodyPlaying = true;
  melodyIndex = 0;
  melodyNoteActive = false;
  melodyStepTime = 0;
}

void stopMelody() {

  melodyPlaying = false;
  melodyNoteActive = false;
  melodyIndex = 0;

  noTone(BUZZER_PIN);
}

void updateMelody() {

  if (!melodyPlaying) {
    return;
  }

  unsigned long now = millis();

  if (now < melodyStepTime) {
    return;
  }

  if (melodyIndex >= melodyCount) {

    noTone(BUZZER_PIN);

    melodyPlaying = false;

    return;
  }

  if (!melodyNoteActive) {

    tone(
      BUZZER_PIN,
      melodyNotes[melodyIndex]
    );

    melodyNoteActive = true;

    melodyStepTime =
      now + melodyDurations[melodyIndex];
  }

  else {

    noTone(BUZZER_PIN);

    melodyNoteActive = false;

    melodyStepTime =
      now + melodyPauses[melodyIndex];

    melodyIndex++;
  }
}

// ============================================================
// TEMPERATURE UPDATE
// ============================================================

void updateTemperature() {

  if (millis() - lastTempRead < TEMP_INTERVAL) {
    return;
  }

  lastTempRead = millis();

  waterTemperature = readWaterTemperature();

  if (!isnan(waterTemperature) &&
      waterTemperature > -40.0 &&
      waterTemperature < 125.0) {

    if (waterTempCharacteristic) {

      waterTempCharacteristic->setVal(
        waterTemperature
      );
    }
  }

  updateFanControl();
}

// ============================================================
// RESTORE PRINTER POWER
// ============================================================

void restorePrinterPower() {

  stopMelody();

  shutdownState = SYSTEM_RUNNING;

  digitalWrite(
    RELAY_PIN,
    RELAY_ACTIVE_HIGH ? HIGH : LOW
  );

  pumpOn();

  updateFanControl();

  renderLEDs();
}

// ============================================================
// PRINTER VOLTAGE MONITOR
// ============================================================

void updatePrinterDetection() {

  if (millis() - lastVoltageRead < VOLTAGE_INTERVAL) {
    return;
  }

  lastVoltageRead = millis();

  printerVoltage = readPrinterVoltage();

  if (printerVoltage >= PRINTER_VOLTAGE_THRESHOLD) {

    lastVoltageTime = millis();

    printerVoltageDropped = false;

    if (shutdownState != SYSTEM_RUNNING) {
      restorePrinterPower();
    }
  }

  else {

    printerVoltageDropped = true;
  }

  if (
    printerVoltageDropped &&
    shutdownState == SYSTEM_RUNNING &&
    millis() - lastVoltageTime >= SHUTDOWN_DELAY
  ) {

    shutdownState = SHUTDOWN_MELODY;
  }
}

// ============================================================
// SHUTDOWN SEQUENCE
// ============================================================

void updateShutdown() {

  switch (shutdownState) {

    case SYSTEM_RUNNING:

      break;

    case SHUTDOWN_MELODY:

      pumpOff();

      updateFanControl();

      startMelody();

      shutdownStartTime = millis();

      shutdownState = SHUTDOWN_WAIT;

      break;

    case SHUTDOWN_WAIT:

      if (
        !melodyPlaying &&
        millis() - shutdownStartTime >= RELAY_OFF_DELAY
      ) {

        if (printerVoltage < PRINTER_VOLTAGE_THRESHOLD) {

          digitalWrite(
            RELAY_PIN,
            RELAY_ACTIVE_HIGH ? LOW : HIGH
          );

          shutdownState = SYSTEM_POWER_OFF;
        }

        else {

          restorePrinterPower();
        }
      }

      break;

    case SYSTEM_POWER_OFF:

      break;
  }
}

// ============================================================
// SETUP
// ============================================================

void setup() {

  Serial.begin(115200);

  delay(500);

  pinMode(PUMP_MOSFET_PIN, OUTPUT);
  pinMode(RELAY_PIN, OUTPUT);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(BUZZER_PIN, OUTPUT);

  // Onboard blue LED (GPIO15): fan simulation only
  pinMode(FAN_LED_PIN, OUTPUT);
  analogWrite(FAN_LED_PIN, FAN_LED_ACTIVE_HIGH ? 0 : 255);

  digitalWrite(PUMP_MOSFET_PIN, LOW);

  digitalWrite(
    RELAY_PIN,
    RELAY_ACTIVE_HIGH ? HIGH : LOW
  );

  noTone(BUZZER_PIN);

  analogReadResolution(12);

  analogSetPinAttenuation(
    WATER_NTC_PIN,
    ADC_11db
  );

  analogSetPinAttenuation(
    PRINTER_VOLTAGE_PIN,
    ADC_11db
  );

  preferences.begin("cooling", false);

  melodyEnabled =
    preferences.getBool("melody", true);

  // External WS2812B strip
  strip.begin();
  strip.clear();
  strip.setBrightness(150);
  strip.show();

  lightOn = false;

  // Start pump at boot
  pumpOn();

  lastVoltageTime = millis();

  // ==========================================================
  // HOMESPAN INITIALIZATION
  // ==========================================================

  homeSpan.setLogLevel(1);

  // HomeSpan exclusively manages Wi-Fi.
  // No WiFi.begin() or WiFi.scanNetworks() calls.

  // Single accessory (no bridge)
  homeSpan.begin(
    Category::Fans,
    "Ender 3 V2 Cooling",
    "EnderCooling"
  );

  // One accessory holding all four services
  new SpanAccessory();

  createAccessoryInfo();

  new WaterTemperatureSensor();   // Water Temperature
  new CoolingLight();             // Cooling Lighting
  new CoolingFan();               // Radiator Fan (read-only %)
  new MelodySwitch();             // Print Finish Melody

  // Initial values
  waterTemperature = readWaterTemperature();

  updateFanControl();

  renderLEDs();
}

// ============================================================
// MAIN LOOP
// ============================================================

void loop() {

  homeSpan.poll();

  updateButton();

  updateBlink();

  updateTemperature();

  updatePrinterDetection();

  updateMelody();

  updateShutdown();
}
