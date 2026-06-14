#include <Arduino.h>
#include "esp_camera.h"
#include <WiFi.h>

// SD Card Libraries
#include "FS.h"
#include "SD_MMC.h"

// ===========================
// Select camera model in board_config.h
// ===========================
#include "board_config.h"

// ===========================
// Access Point credentials
// ===========================
const char* ap_ssid = "ESP32-CAM";
const char* ap_password = "12345678";

// Global variables to track the 2-second auto startup command
unsigned long powerOnTime = 0;
bool autoCommandSent = false;

// State machine variables to repeat instructions while held
char currentMoveCommand = 'S';       // Stores current moving direction ('F', 'B', 'L', 'R', or 'S')
unsigned long lastCommandSentTime = 0;
const unsigned long REPEAT_INTERVAL = 100; // Time in milliseconds between repetitive commands

// =======================================================
// SHARED VIDEO VARIABLES (Linked directly to app_httpd.cpp)
// =======================================================
extern bool isRecordingVideo;
extern bool wasRecordingLastCycle;
extern File videoFile;
extern uint32_t frameCount;
extern uint32_t moviSize;
extern unsigned long startRecTime;

void startCameraServer();
void setupLedFlash();

// External function from app_httpd.cpp to manually control the hardware LED intensity
#if defined(LED_GPIO_NUM)
extern void enable_led(bool en);
extern int led_duty;
#endif

// =======================================================
// THE CAR CONTROL FUNCTION (Updates the desired state)
// =======================================================
void car_control(const char *dir) {
  if (strcmp(dir, "F") == 0) {
    currentMoveCommand = 'F';
  } 
  else if (strcmp(dir, "B") == 0) {
    currentMoveCommand = 'B';
  } 
  else if (strcmp(dir, "L") == 0) {
    currentMoveCommand = 'L';
  } 
  else if (strcmp(dir, "R") == 0) {
    currentMoveCommand = 'R';
  } 
  else if (strcmp(dir, "S") == 0) {
    currentMoveCommand = 'S';
    // Send immediate Stop to the primary hardware serial port
    Serial.print('S');
  }
  else if (strcmp(dir, "auto") == 0) {
    currentMoveCommand = 'S'; // Default to stop repeating directional inputs in auto mode
    Serial.print('A');
  }
  else if (strcmp(dir, "manual") == 0) {
    currentMoveCommand = 'S';
    Serial.print('M');
  }
  else if (strcmp(dir, "led_on") == 0) {
#if defined(LED_GPIO_NUM)
    led_duty = 255;
    enable_led(true);
#endif
  }
  else if (strcmp(dir, "led_off") == 0) {
#if defined(LED_GPIO_NUM)
    led_duty = 0;
    enable_led(false);
#endif
  }
}

void setup() {
  // Main Hardware Serial link shared by STM32 communication
  Serial.begin(115200);
  Serial.setDebugOutput(false); // Turned off to prevent debug logs from confusing the STM32

  // Send an initial STOP command to the STM32 safely on initialization
  car_control("S");

  // Mount and initialize SD Card hardware interface in 1-bit mode for ESP32-CAM pin safety
  // This utilizes Pins 2, 14, and 15 natively without code conflicts
  if (!SD_MMC.begin("/sdcard", true)) {
    // SD Fail handling (silent to prevent UART corruption)
  }

  camera_config_t config;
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
  config.frame_size = FRAMESIZE_UXGA;
  config.pixel_format = PIXFORMAT_JPEG;
  config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
  config.fb_location = CAMERA_FB_IN_PSRAM;
  config.jpeg_quality = 12;
  config.fb_count = 1;

  if (config.pixel_format == PIXFORMAT_JPEG) {
    if (psramFound()) {
      config.jpeg_quality = 10;
      config.fb_count = 2;
      config.grab_mode = CAMERA_GRAB_LATEST;
    } else {
      config.frame_size = FRAMESIZE_SVGA;
      config.fb_location = CAMERA_FB_IN_DRAM;
    }
  } else {
    config.frame_size = FRAMESIZE_240X240;
#if CONFIG_IDF_TARGET_ESP32S3
    config.fb_count = 2;
#endif
  }

  // Camera init
  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    return;
  }

  sensor_t *s = esp_camera_sensor_get();
  if (s->id.PID == OV3660_PID) {
    s->set_vflip(s, 1);
    s->set_brightness(s, 1);
    s->set_saturation(s, -2);
  }

  if (config.pixel_format == PIXFORMAT_JPEG) {
    s->set_framesize(s, FRAMESIZE_QVGA); 
  }

#if defined(LED_GPIO_NUM)
  setupLedFlash();
#endif

  // ===========================
  // START ACCESS POINT MODE
  // ===========================
  WiFi.mode(WIFI_AP);
  WiFi.softAP(ap_ssid, ap_password);
  WiFi.setSleep(false);

  // Start camera server
  startCameraServer();

  // Save the timestamp when the setup finishes completely
  powerOnTime = millis();
}

void loop() {
  unsigned long currentMillis = millis();

  // Check if 2 seconds (2000ms) has passed since boot to send 'A'
  if (!autoCommandSent && (currentMillis - powerOnTime >= 2000)) {
    car_control("auto"); // Automatically sends 'A' over UART
    autoCommandSent = true;
  }

  // Continuously repeat the movement direction if not stopped ('S')
  if (currentMoveCommand != 'S') {
    if (currentMillis - lastCommandSentTime >= REPEAT_INTERVAL) {
      Serial.print(currentMoveCommand);
      lastCommandSentTime = currentMillis;
    }
  }

  // Free up processor resources for Wi-Fi and camera tasks
  delay(10);
}