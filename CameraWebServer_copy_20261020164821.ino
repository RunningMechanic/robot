#include <Arduino.h>
#include "esp_camera.h"
#include <WiFi.h>
#include "board_config.h"
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

// Access Point settings (WPA2 requires password length >= 8)
const char *ssid = "ESP32-CAM";
const char *password = "ESP32CAM";

// External LED GPIO
int ledPin = 13;

// TB6612FNG motor driver GPIO
// ※ 実配線に合わせて変更してください（GPIO 34〜39 は入力専用のためPWM/出力不可）
int motorPinPwmA = 14;  // TB6612FNG PWMA
int motorPinAin1 = 15;  // TB6612FNG AIN1
int motorPinAin2 = 16;  // TB6612FNG AIN2

int motorPinPwmB = 33;  // TB6612FNG PWMB
int motorPinBin1 = 4;   // TB6612FNG BIN1
int motorPinBin2 = -1;  // 必要なら空きGPIOを指定（未使用時は -1）

// カメラ初期化のON/OFF（0にするとカメラなしでWi-Fi/HTTPだけ動作。電源診断用）
#define ENABLE_CAMERA 1

void startCameraServer();
void setupLedFlash();
void setupMotorControl();

bool cameraReady = false;

void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);

  Serial.begin(115200);
  Serial.setDebugOutput(true);
  delay(1000);
  Serial.println("\n[BOOT] Starting setup...");

  if (ledPin >= 0) {
    pinMode(ledPin, OUTPUT);
    digitalWrite(ledPin, LOW);
    Serial.printf("[INIT] ledPin=%d ready\n", ledPin);
  }

  WiFi.disconnect(true);
  delay(100);
  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);

  IPAddress local_IP(192, 168, 4, 1);
  IPAddress gateway(192, 168, 4, 1);
  IPAddress subnet(255, 255, 255, 0);

  if (!WiFi.softAPConfig(local_IP, gateway, subnet)) {
    Serial.println("[WARN] AP IP configuration failed.");
  }

  if (!WiFi.softAP(ssid, password)) {
    Serial.println("[WARN] AP start failed.");
  } else {
    Serial.printf("[WIFI] AP started: SSID=%s IP=http://%s\n", ssid, WiFi.softAPIP().toString().c_str());
  }

#if ENABLE_CAMERA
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
  config.xclk_freq_hz = 10000000;
  config.pixel_format = PIXFORMAT_RGB565;
  config.frame_size = FRAMESIZE_QVGA;
  config.fb_count = 1;
  config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;

  if (psramFound()) {
    Serial.println("[CAM] PSRAM found");
    config.fb_location = CAMERA_FB_IN_PSRAM;
    config.fb_count = 1;
    config.grab_mode = CAMERA_GRAB_LATEST;
  } else {
    Serial.println("[CAM] PSRAM not found");
    config.fb_location = CAMERA_FB_IN_DRAM;
    config.frame_size = FRAMESIZE_QQVGA;
  }

  Serial.println("[CAM] Initializing camera...");
  esp_err_t err = esp_camera_init(&config);

  if (err != ESP_OK) {
    Serial.printf("[CAM] RGB565 init failed (0x%x). Retrying with JPEG...\n", err);
    esp_camera_deinit();

    config.pixel_format = PIXFORMAT_JPEG;
    config.frame_size = FRAMESIZE_QVGA;
    config.fb_count = 1;
    if (!psramFound()) {
      config.frame_size = FRAMESIZE_QQVGA;
    }

    err = esp_camera_init(&config);
  }

  if (err == ESP_OK) {
    cameraReady = true;
    Serial.println("[CAM] Camera initialized successfully");

    sensor_t *sensor = esp_camera_sensor_get();
    if (sensor != nullptr) {
      Serial.printf("[CAM] Sensor PID: 0x%04X\n", sensor->id.PID);
      if (sensor->id.PID == OV2640_PID || sensor->id.PID == 0x009B) {
        sensor->set_framesize(sensor, FRAMESIZE_QVGA);
        sensor->set_hmirror(sensor, 1);
        sensor->set_vflip(sensor, 1);
      }
    }

#if defined(LED_GPIO_NUM)
    setupLedFlash();
#endif
  } else {
    Serial.printf("[CAM] Camera init failed: 0x%x\n", err);
  }
#else
  cameraReady = true;  // HTTPサーバーだけ起動（カメラなし診断モード）
  Serial.println("[CAM] DISABLED (ENABLE_CAMERA=0) - Wi-Fi/HTTP only");
#endif

  if (cameraReady) {
    startCameraServer();
    Serial.println("[HTTP] Server started: http://192.168.4.1");
    Serial.println("[HTTP] Controller UI: http://192.168.4.1/controller");
  } else {
    Serial.println("[HTTP] Server skipped because camera failed.");
  }

  Serial.println("[MOTOR] Initializing TB6612FNG...");
  setupMotorControl();
  Serial.println("[BOOT] Setup finished safely.");
}

void loop() {
  delay(100);
}