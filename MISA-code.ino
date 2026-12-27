#include <Arduino.h>
#include "esp_camera.h"
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <Ticker.h>

// ==========================================
// SMART RIDE - AI THINKER ESP32-CAM
// OV2640 + 2N2222 + 5V ACTIVE BUZZER + BLE
// ==========================================

// GPIO 13 connects through the 1k resistor
// to the 2N2222 base.
#define BUZZER_PIN 13

// BLE identifiers: the phone app must use
// these exact same UUIDs.
#define SERVICE_UUID \
  "4fafc201-1fb5-459e-8fcc-c5c9c331914b"

#define CHARACTERISTIC_UUID \
  "beb5483e-36e1-4688-b7f5-ea07361b26a8"

// ==========================================
// AI THINKER ESP32-CAM CAMERA PIN ASSIGNMENTS
// ==========================================

#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27

#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5

#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

// ==========================================
// DETECTION SETTINGS
// ==========================================

// A signal light is small, bright, red and roughly round.
#define MIN_RED_RATIO  0.003f  // smaller is noise
#define MAX_RED_RATIO  0.15f   // larger is not a light
#define MIN_RED_LEVEL  150     // brightness needed (0-255)
#define MIN_FILL       0.35f   // how solid the spot is
#define EXPOSURE       80      // 0-1200, lower = darker

// Require repeated detections to reduce
// alerts from momentary colour changes.
#define FRAMES_TO_TRIGGER 3
#define FRAMES_TO_CLEAR   4

// ==========================================
// GLOBAL VARIABLES
// ==========================================

BLECharacteristic *pCharacteristic = nullptr;

volatile bool deviceConnected = false;
volatile bool redActive = false;
Ticker buzzerTicker;

int redFrameCount = 0;
int clearFrameCount = 0;

// ==========================================
// BLE CONNECTION CALLBACKS
// ==========================================

class SmartRideCallbacks : public BLEServerCallbacks {

  void onConnect(BLEServer *server) override {
    deviceConnected = true;
    Serial.println("Phone connected!");
  }

  void onDisconnect(BLEServer *server) override {
    deviceConnected = false;

    Serial.println("Phone disconnected");

    BLEDevice::startAdvertising();
  }
};

// ==========================================
// SEND BLUETOOTH MESSAGE
// ==========================================

void sendBLEMessage(const char *message) {

  Serial.print("Message: ");
  Serial.println(message);

  if (pCharacteristic == nullptr) return;

  // Always store the latest state so the app can read it.
  pCharacteristic->setValue(message);

  if (deviceConnected) {
    pCharacteristic->notify();
    Serial.println("BLE notification sent");
  }
}

// ==========================================
// INITIALISE BLUETOOTH
// ==========================================

void setupBLE() {

  BLEDevice::init("SmartRide");

  BLEServer *server = BLEDevice::createServer();

  server->setCallbacks(new SmartRideCallbacks());

  BLEService *service =
    server->createService(SERVICE_UUID);

  pCharacteristic = service->createCharacteristic(
    CHARACTERISTIC_UUID,
    BLECharacteristic::PROPERTY_READ |
    BLECharacteristic::PROPERTY_NOTIFY
  );

  pCharacteristic->addDescriptor(new BLE2902());

  pCharacteristic->setValue("READY");

  service->start();

  BLEAdvertising *advertising =
    BLEDevice::getAdvertising();

  advertising->addServiceUUID(SERVICE_UUID);
  advertising->setScanResponse(true);

  BLEDevice::startAdvertising();

  Serial.println("Bluetooth is advertising");
  Serial.println("Bluetooth name: SmartRide");
}

// ==========================================
// INITIALISE CAMERA
// ==========================================

bool setupCamera() {

  camera_config_t config = {};

  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;

  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;

  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;

  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;

  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;

  config.xclk_freq_hz = 20000000;

  // RGB565 is required for this simple
  // colour-detection algorithm.
  config.pixel_format = PIXFORMAT_RGB565;

  config.frame_size = FRAMESIZE_QVGA;

  config.jpeg_quality = 12;

  config.fb_count = 1;

  config.fb_location = CAMERA_FB_IN_PSRAM;

  config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;

  esp_err_t result = esp_camera_init(&config);

  if (result != ESP_OK) {

    Serial.print("Camera initialisation failed: 0x");
    Serial.println(result, HEX);

    return false;
  }

  // Fixed low exposure: lights stay bright,
  // ordinary red objects turn dark.
  sensor_t *sensor = esp_camera_sensor_get();
  sensor->set_exposure_ctrl(sensor, 0);
  sensor->set_aec_value(sensor, EXPOSURE);
  sensor->set_gain_ctrl(sensor, 0);
  sensor->set_agc_gain(sensor, 0);

  Serial.println("Camera initialised successfully");

  return true;
}

// ==========================================
// DETECT RED COLOUR
// ==========================================

bool detectRed(camera_fb_t *frame) {

  if (frame == nullptr) {
    return false;
  }

  if (frame->format != PIXFORMAT_RGB565) {
    return false;
  }

  int redPixels = 0;
  int totalSamples = 0;

  // Box around all the red pixels.
  int minX = frame->width, maxX = 0;
  int minY = frame->height, maxY = 0;

  int width = frame->width;
  int height = frame->height;

  // Look only at the central 60% of the image.
  // Aim the camera so the model traffic signal
  // appears in this area.
  int xStart = width * 20 / 100;
  int xEnd   = width * 80 / 100;

  int yStart = height * 20 / 100;
  int yEnd   = height * 80 / 100;

  // Sample every second pixel.
  for (int y = yStart; y < yEnd; y += 2) {

    for (int x = xStart; x < xEnd; x += 2) {

      // The camera sends the high byte first.
      size_t i = (size_t)(y * width + x) * 2;
      uint16_t pixel = (frame->buf[i] << 8) | frame->buf[i + 1];

      // Extract RGB565 colour values.
      int r5 = (pixel >> 11) & 0x1F;
      int g6 = (pixel >> 5) & 0x3F;
      int b5 = pixel & 0x1F;

      // Convert to approximate 8-bit values.
      int r = r5 * 255 / 31;
      int g = g6 * 255 / 63;
      int b = b5 * 255 / 31;

      // Red-colour test.
      if (
        r >= MIN_RED_LEVEL &&
        r > g * 1.35 + 20 &&
        r > b * 1.35 + 20
      ) {
        redPixels++;
        minX = min(minX, x);
        maxX = max(maxX, x);
        minY = min(minY, y);
        maxY = max(maxY, y);
      }

      totalSamples++;
    }
  }

  float redRatio = 0.0f;

  if (totalSamples > 0) {
    redRatio = (float)redPixels / totalSamples;
  }

  Serial.print("Red pixel ratio: ");
  Serial.println(redRatio, 4);

  if (redRatio < MIN_RED_RATIO || redRatio > MAX_RED_RATIO) {
    return false;
  }

  // Size of the box, counted in samples (every 2nd pixel).
  int boxW = (maxX - minX) / 2 + 1;
  int boxH = (maxY - minY) / 2 + 1;

  float shape = (float)boxW / boxH;
  float fill = (float)redPixels / (boxW * boxH);

  return shape > 0.6f && shape < 1.7f && fill >= MIN_FILL;
}

// ==========================================
// CONTROL WARNING AND BUZZER
// ==========================================

void updateWarning(bool redDetected) {

  if (redDetected) {

    if (redFrameCount < FRAMES_TO_TRIGGER) {
      redFrameCount++;
    }

    clearFrameCount = 0;

  } else {

    if (clearFrameCount < FRAMES_TO_CLEAR) {
      clearFrameCount++;
    }

    redFrameCount = 0;
  }

  // Turn warning on after 3 consecutive detections.
  if (
    !redActive &&
    redFrameCount >= FRAMES_TO_TRIGGER
  ) {

    redActive = true;

    Serial.println("RED SIGNAL DETECTED!");

    // Send Bluetooth alert once.
    sendBLEMessage("RED");
  }

  // Turn warning off after 4 clear frames.
  if (
    redActive &&
    clearFrameCount >= FRAMES_TO_CLEAR
  ) {

    redActive = false;

    Serial.println("RED SIGNAL CLEARED");

    sendBLEMessage("CLEAR");
  }
}

// Runs every 50 ms, independent of the camera loop.
// Beep pattern: 200 ms ON, 700 ms OFF.
void updateBuzzer() {
  static int tick = 0;

  if (!redActive) {
    tick = 0;
    digitalWrite(BUZZER_PIN, LOW);
    return;
  }

  digitalWrite(BUZZER_PIN, tick < 4 ? HIGH : LOW);
  tick = (tick + 1) % 18;
}

// ==========================================
// SETUP
// ==========================================

void setup() {

  Serial.begin(115200);

  pinMode(BUZZER_PIN, OUTPUT);

  digitalWrite(BUZZER_PIN, LOW);

  Serial.println();
  Serial.println("==========================");
  Serial.println("      SMART RIDE");
  Serial.println("==========================");

  // Power-on self test: one short beep.
  digitalWrite(BUZZER_PIN, HIGH);
  delay(200);
  digitalWrite(BUZZER_PIN, LOW);

  // Check camera memory.
  if (!psramFound()) {

    Serial.println("ERROR: Camera PSRAM not detected.");

    while (true) {
      digitalWrite(BUZZER_PIN, LOW);
      delay(1000);
    }
  }

  // Start camera.
  if (!setupCamera()) {

    Serial.println("ERROR: Camera setup failed.");

    while (true) {
      digitalWrite(BUZZER_PIN, LOW);
      delay(1000);
    }
  }

  // Start BLE.
  setupBLE();

  buzzerTicker.attach_ms(50, updateBuzzer);

  Serial.println("==========================");
  Serial.println("SMART RIDE READY");
  Serial.println("==========================");
}

// ==========================================
// MAIN LOOP
// ==========================================

void loop() {

  camera_fb_t *frame = esp_camera_fb_get();

  if (frame == nullptr) {

    Serial.println("Camera capture failed");

    digitalWrite(BUZZER_PIN, LOW);

    delay(100);
    return;
  }

  bool redDetected = detectRed(frame);

  // Return camera memory before processing
  // the warning state.
  esp_camera_fb_return(frame);

  updateWarning(redDetected);

  delay(100);
}