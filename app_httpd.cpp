// Copyright 2015-2016 Espressif Systems (Shanghai) PTE LTD
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "Arduino.h"
#include "esp_http_server.h"
#include "esp_timer.h"
#include "esp_camera.h"
#include "img_converters.h"
#include "fb_gfx.h"
#include "esp32-hal-ledc.h"
#include "sdkconfig.h"
#include "camera_index.h"
#include "board_config.h"

// SD Card Libraries
#include "FS.h"
#include "SD_MMC.h"

#if defined(ARDUINO_ARCH_ESP32) && defined(CONFIG_ARDUHAL_ESP_LOG)
#include "esp32-hal-log.h"
#endif

// Forward declarations to fix the scope compilation error
static esp_err_t parse_get(httpd_req_t *req, char **obuf);
static esp_err_t capture_sd_handler(httpd_req_t *req);
static esp_err_t video_sd_handler(httpd_req_t *req);
static esp_err_t stream_handler(httpd_req_t *req);
static esp_err_t list_files_handler(httpd_req_t *req);
static esp_err_t view_file_handler(httpd_req_t *req);
static esp_err_t delete_file_handler(httpd_req_t *req);

// Car motor control (implemented in CameraWebServer.ino)
extern void car_control(const char *dir);

// LED FLASH setup
#if defined(LED_GPIO_NUM)
#define CONFIG_LED_MAX_INTENSITY 255

int led_duty = 0;
bool isStreaming = false;

#endif

// Global variables to safely manage recording state across async HTTP threads
bool isRecordingVideo = false;
bool wasRecordingLastCycle = false;
File videoFile;
uint32_t frameCount = 0;
uint32_t moviSize = 0;
unsigned long startRecTime = 0;

// --- EXPLICIT STRUCTURES ADAPTED FROM JAMES ZAHARY'S HHFHFHF.TXT ---
#define AVIOFFSET 240

static const uint8_t james_avi_header[AVIOFFSET] = {
  0x52, 0x49, 0x46, 0x46, 0xD8, 0x01, 0x0E, 0x00, 0x41, 0x56, 0x49, 0x20, 0x4C, 0x49, 0x53, 0x54,
  0xD0, 0x00, 0x00, 0x00, 0x68, 0x64, 0x72, 0x6C, 0x61, 0x76, 0x69, 0x68, 0x38, 0x00, 0x00, 0x00,
  0xA0, 0x86, 0x01, 0x00, 0x80, 0x66, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x10, 0x00, 0x00, 0x00,
  0x64, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x80, 0x02, 0x00, 0x00, 0xe0, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x4C, 0x49, 0x53, 0x54, 0x84, 0x00, 0x00, 0x00,
  0x73, 0x74, 0x72, 0x6C, 0x73, 0x74, 0x72, 0x68, 0x30, 0x00, 0x00, 0x00, 0x76, 0x69, 0x64, 0x73,
  0x4D, 0x4A, 0x50, 0x47, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x01, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0A, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x73, 0x74, 0x72, 0x66,
  0x28, 0x00, 0x00, 0x00, 0x28, 0x00, 0x00, 0x00, 0x80, 0x02, 0x00, 0x00, 0xe0, 0x01, 0x00, 0x00,
  0x01, 0x00, 0x18, 0x00, 0x4D, 0x4A, 0x50, 0x47, 0x00, 0x84, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x49, 0x4E, 0x46, 0x4F,
  0x10, 0x00, 0x00, 0x00, 0x6A, 0x61, 0x6D, 0x65, 0x73, 0x7A, 0x61, 0x68, 0x61, 0x72, 0x79, 0x20,
  0x76, 0x35, 0x30, 0x20, 0x4C, 0x49, 0x53, 0x54, 0x00, 0x01, 0x0E, 0x00, 0x6D, 0x6F, 0x76, 0x69
};

// Exact mathematical Little-Endian quartet writer routine from jameszah code
static void inline print_quartet(unsigned long i, File &fd) {
  uint8_t y[4];
  y[0] = i % 0x100;
  y[1] = (i >> 8) % 0x100;
  y[2] = (i >> 16) % 0x100;
  y[3] = (i >> 24) % 0x100;
  fd.write(y, 4);
}

typedef struct {
  httpd_req_t *req;
  size_t len;
} jpg_chunking_t;

#define PART_BOUNDARY "123456789000000000000987654321"
static const char *_STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char *_STREAM_BOUNDARY = "\r\n--" PART_BOUNDARY "\r\n";
static const char *_STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\nX-Timestamp: %d.%06d\r\n\r\n";

httpd_handle_t stream_httpd = NULL;
httpd_handle_t camera_httpd = NULL;

typedef struct {
  size_t size;   //number of values used for filtering
  size_t index;  //current value index
  size_t count;  //value count
  int sum;
  int *values;  //array to be filled with values
} ra_filter_t;

static ra_filter_t ra_filter;

static ra_filter_t *ra_filter_init(ra_filter_t *filter, size_t sample_size) {
  memset(filter, 0, sizeof(ra_filter_t));

  filter->values = (int *)malloc(sample_size * sizeof(int));
  if (!filter->values) {
    return NULL;
  }
  memset(filter->values, 0, sample_size * sizeof(int));

  filter->size = sample_size;
  return filter;
}

#if ARDUHAL_LOG_LEVEL >= ARDUHAL_LOG_LEVEL_INFO
static int ra_filter_run(ra_filter_t *filter, int value) {
  if (!filter->values) {
    return value;
  }
  filter->sum -= filter->values[filter->index];
  filter->values[filter->index] = value;
  filter->sum += filter->values[filter->index];
  filter->index++;
  filter->index = filter->index % filter->size;
  if (filter->count < filter->size) {
    filter->count++;
  }
  return filter->sum / filter->count;
}
#endif

#if defined(LED_GPIO_NUM)
void enable_led(bool en) {  // Turn LED On or Off
  int duty = en ? led_duty : 0;
  if (en && isStreaming && (led_duty > CONFIG_LED_MAX_INTENSITY)) {
    duty = CONFIG_LED_MAX_INTENSITY;
  }
  ledcWrite(LED_GPIO_NUM, duty);
  log_i("Set LED intensity to %d", duty);
}
#endif

static esp_err_t bmp_handler(httpd_req_t *req) {
  camera_fb_t *fb = NULL;
  esp_err_t res = ESP_OK;
#if ARDUHAL_LOG_LEVEL >= ARDUHAL_LOG_LEVEL_INFO
  int64_t fr_start = esp_timer_get_time();
#endif
  fb = esp_camera_fb_get();
  if (!fb) {
    log_e("Camera capture failed");
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }

  httpd_resp_set_type(req, "image/x-windows-bmp");
  httpd_resp_set_hdr(req, "Content-Disposition", "inline; filename=capture.bmp");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

  char ts[32];
  snprintf(ts, 32, "%" PRIu32 ".%06" PRIu32, (uint32_t)fb->timestamp.tv_sec, (uint32_t)fb->timestamp.tv_usec);
  httpd_resp_set_hdr(req, "X-Timestamp", (const char *)ts);

  uint8_t *buf = NULL;
  size_t buf_len = 0;
  bool converted = frame2bmp(fb, &buf, &buf_len);
  esp_camera_fb_return(fb);
  if (!converted) {
    log_e("BMP Conversion failed");
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }
  res = httpd_resp_send(req, (const char *)buf, buf_len);
  free(buf);
#if ARDUHAL_LOG_LEVEL >= ARDUHAL_LOG_LEVEL_INFO
  int64_t fr_end = esp_timer_get_time();
#endif
  log_i("BMP: %" PRId32 "ms, %" PRIu32 "B", (int32_t)((fr_end - fr_start) / 1000), (uint32_t)buf_len);
  return res;
}

static size_t jpg_encode_stream(void *arg, size_t index, const void *data, size_t len) {
  jpg_chunking_t *j = (jpg_chunking_t *)arg;
  if (!index) {
    j->len = 0;
  }
  if (httpd_resp_send_chunk(j->req, (const char *)data, len) != ESP_OK) {
    return 0;
  }
  j->len += len;
  return len;
}

static esp_err_t capture_handler(httpd_req_t *req) {
  camera_fb_t *fb = NULL;
  esp_err_t res = ESP_OK;
#if ARDUHAL_LOG_LEVEL >= ARDUHAL_LOG_LEVEL_INFO
  int64_t fr_start = esp_timer_get_time();
#endif

#if defined(LED_GPIO_NUM)
  enable_led(true);
  vTaskDelay(150 / portTICK_PERIOD_MS);  
  fb = esp_camera_fb_get();              
  enable_led(false);
#else
  fb = esp_camera_fb_get();
#endif

  if (!fb) {
    log_e("Camera capture failed");
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }

  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Content-Disposition", "inline; filename=capture.jpg");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

  char ts[32];
  snprintf(ts, 32, "%" PRIu32 ".%06" PRIu32, (uint32_t)fb->timestamp.tv_sec, (uint32_t)fb->timestamp.tv_usec);
  httpd_resp_set_hdr(req, "X-Timestamp", (const char *)ts);

#if ARDUHAL_LOG_LEVEL >= ARDUHAL_LOG_LEVEL_INFO
  size_t fb_len = 0;
#endif
  if (fb->format == PIXFORMAT_JPEG) {
#if ARDUHAL_LOG_LEVEL >= ARDUHAL_LOG_LEVEL_INFO
    fb_len = fb->len;
#endif
    res = httpd_resp_send(req, (const char *)fb->buf, fb->len);
  } else {
    jpg_chunking_t jchunk = {req, 0};
    res = frame2jpg_cb(fb, 80, jpg_encode_stream, &jchunk) ? ESP_OK : ESP_FAIL;
    httpd_resp_send_chunk(req, NULL, 0);
#if ARDUHAL_LOG_LEVEL >= ARDUHAL_LOG_LEVEL_INFO
    fb_len = jchunk.len;
#endif
  }
  esp_camera_fb_return(fb);
#if ARDUHAL_LOG_LEVEL >= ARDUHAL_LOG_LEVEL_INFO
  int64_t fr_end = esp_timer_get_time();
#endif
  log_i("JPG: %" PRIu32 "B %" PRId32 " ms", (uint32_t)fb_len, (int32_t)((fr_end - fr_start) / 1000));
  return res;
}

// Captures a photo and saves it directly to the SD Card
static esp_err_t capture_sd_handler(httpd_req_t *req) {
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    log_e("Camera capture failed for SD card save");
    return httpd_resp_send_500(req);
  }

  char path[32];
  snprintf(path, sizeof(path), "/photo_%lu.jpg", millis());

  File file = SD_MMC.open(path, FILE_WRITE);
  if (!file) {
    log_e("Failed to open file on SD card for writing");
    esp_camera_fb_return(fb);
    return httpd_resp_send_500(req);
  }

  file.write(fb->buf, fb->len);
  file.close();
  esp_camera_fb_return(fb);

  log_i("Saved photo to SD Card: %s", path);
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, "Photo Saved", 11);
}

// Starts or Stops record state loop for processing background SD video data
static esp_err_t video_sd_handler(httpd_req_t *req) {
  char *buf = NULL;
  char cmd[8] = {0};

  if (parse_get(req, &buf) == ESP_OK) {
    if (httpd_query_key_value(buf, "cmd", cmd, sizeof(cmd)) == ESP_OK) {
      if (strcmp(cmd, "start") == 0) {
        isRecordingVideo = true;
        log_i("SD Video Recording Signal: STARTED");
      } else if (strcmp(cmd, "stop") == 0) {
        isRecordingVideo = false;
        log_i("SD Video Recording Signal: STOPPED");
      }
    }
    free(buf);
  }

  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, "OK", 2);
}

// The core video streaming loop which intercepts frames to pipeline them to the SD MMC
static esp_err_t stream_handler(httpd_req_t *req) {
  camera_fb_t *fb = NULL;
  struct timeval _timestamp;
  esp_err_t res = ESP_OK;
  size_t _jpg_buf_len = 0;
  uint8_t *_jpg_buf = NULL;
  char *part_buf[128];
  
  static int64_t last_frame = 0;
  if (!last_frame) {
    last_frame = esp_timer_get_time();
  }

  res = httpd_resp_set_type(req, _STREAM_CONTENT_TYPE);
  if (res != ESP_OK) {
    return res;
  }

  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "X-Framerate", "60");

#if defined(LED_GPIO_NUM)
  isStreaming = true;
  enable_led(true);
#endif

  while (true) {
    // -------------------------------------------------------------
    // VIDEO RECORD HANDLING: Open File & Write James Zahary Header Template
    // -------------------------------------------------------------
    if (isRecordingVideo && !wasRecordingLastCycle) {
      char vPath[32];
      snprintf(vPath, sizeof(vPath), "/video_%lu.avi", millis());
      videoFile = SD_MMC.open(vPath, FILE_WRITE);
      if (videoFile) {
        frameCount = 0;
        moviSize = 0;
        startRecTime = millis();
        wasRecordingLastCycle = true;
        
        // Write standard 240-byte continuous AVI signature structure array block
        videoFile.write(james_avi_header, AVIOFFSET); 
        Serial.print("Started writing structural AVI container: ");
        Serial.println(vPath);
      }
    }

    fb = esp_camera_fb_get();
    if (!fb) {
      log_e("Camera capture failed");
      res = ESP_FAIL;
    } else {
      _timestamp.tv_sec = fb->timestamp.tv_sec;
      _timestamp.tv_usec = fb->timestamp.tv_usec;
      if (fb->format != PIXFORMAT_JPEG) {
        bool jpeg_converted = frame2jpg(fb, 80, &_jpg_buf, &_jpg_buf_len);
        esp_camera_fb_return(fb);
        fb = NULL;
        if (!jpeg_converted) {
          log_e("JPEG compression failed");
          res = ESP_FAIL;
        }
      } else {
        _jpg_buf_len = fb->len;
        _jpg_buf = fb->buf;
      }
    }

    // Write individual frames safely onto SD Card if active
    if (isRecordingVideo && wasRecordingLastCycle && videoFile && res == ESP_OK && _jpg_buf_len > 0) {
      // Align data stream layout parameters to keep sizes even
      uint32_t remainderBytes = _jpg_buf_len % 2;
      uint32_t padded_len = _jpg_buf_len + remainderBytes;
      
      // Write '00dc' (Video Frame Chunk ID) signature marker tag
      videoFile.write((uint8_t *)"00dc", 4);
      print_quartet(padded_len, videoFile);
      
      // Transfer continuous JPEG payload byte stream directly to the underlying physical block
      videoFile.write(_jpg_buf, _jpg_buf_len);
      
      if (remainderBytes > 0) {
        uint8_t paddingByte = 0;
        videoFile.write(&paddingByte, 1);
      }
      
      // Update offset positions (Tag(4) + Size(4) + Data Payload Boundaries)
      moviSize += (padded_len + 8);
      frameCount++;
    }

    // -------------------------------------------------------------
    // VIDEO RECORD HANDLING: Tail Indexing & Master Header Seek Overwrites
    // -------------------------------------------------------------
    if (!isRecordingVideo && wasRecordingLastCycle && videoFile) {
      wasRecordingLastCycle = false; 

      uint32_t recDurationMs = millis() - startRecTime;
      uint32_t fps = (frameCount * 1000) / (recDurationMs > 0 ? recDurationMs : 1000);
      if (fps == 0 || fps > 60) fps = 22; // Set safe fallback layout standard
      
      uint32_t usPerFrame = 1000000 / fps;
      
      // Append secondary index list block ('idx1') right after movie stream data chunks
      uint32_t indexChunkSize = frameCount * 16;
      videoFile.write((uint8_t *)"idx1", 4);
      print_quartet(indexChunkSize, videoFile);

      // Write continuous dummy keyframe map metadata index tracking sequences
      // Processes frame entries linearly to match basic indices configurations safely without bloating heap arrays
      uint32_t simulatedOffset = 4; // Start right inside the inner boundaries layout tracking parameters
      for (uint32_t f = 0; f < frameCount; f++) {
        videoFile.write((uint8_t *)"00dc", 4);  // Frame chunk name tag
        print_quartet(0x10, videoFile);         // Keyframe identifier flag (AVIIF_KEYFRAME)
        print_quartet(simulatedOffset, videoFile); // Calculated step relative context location
        print_quartet(_jpg_buf_len, videoFile); // Estimated fallback frame metrics allocation boundary size
        simulatedOffset += (_jpg_buf_len + (_jpg_buf_len % 2) + 8);
      }

      // Compute finalized RIFF container configuration variables totals
      unsigned long total_riff_size = AVIOFFSET + moviSize + indexChunkSize - 8;

      // Rewind back to head file sections to overwrite values with true dynamic calculations metrics
      if (videoFile.seek(0)) {
        // Correct master RIFF file length block parameters
        videoFile.seek(4);
        print_quartet(total_riff_size, videoFile);

        // Patch microseconds per frame duration parameters
        videoFile.seek(32);
        print_quartet(usPerFrame, videoFile);

        // Update main header total frame counters properties
        videoFile.seek(48);
        print_quartet(frameCount, videoFile);

        // Overwrite general video stream parameters scale properties fields
        videoFile.seek(132);
        print_quartet(fps, videoFile);

        // Update secondary stream layout total frame metrics parameters
        videoFile.seek(140);
        print_quartet(frameCount, videoFile);

        // Overwrite video stream boundaries internal chunk dimensions size data parameter fields
        videoFile.seek(236);
        print_quartet(moviSize + 4, videoFile);
      }
      
      videoFile.close();
      Serial.print("Video finalized successfully at FPS: ");
      Serial.println(fps);
    }

    if (res == ESP_OK) {
      res = httpd_resp_send_chunk(req, _STREAM_BOUNDARY, strlen(_STREAM_BOUNDARY));
    }
    if (res == ESP_OK) {
      size_t hlen = snprintf((char *)part_buf, 128, _STREAM_PART, _jpg_buf_len, _timestamp.tv_sec, _timestamp.tv_usec);
      res = httpd_resp_send_chunk(req, (const char *)part_buf, hlen);
    }
    if (res == ESP_OK) {
      res = httpd_resp_send_chunk(req, (const char *)_jpg_buf, _jpg_buf_len);
    }
    if (fb) {
      esp_camera_fb_return(fb);
      fb = NULL;
      _jpg_buf = NULL;
    } else if (_jpg_buf) {
      free(_jpg_buf);
      _jpg_buf = NULL;
    }
    if (res != ESP_OK) {
      log_e("Send frame failed");
      break;
    }
    int64_t fr_end = esp_timer_get_time();

    int64_t frame_time = fr_end - last_frame;
    last_frame = fr_end;

    frame_time /= 1000;
#if ARDUHAL_LOG_LEVEL >= ARDUHAL_LOG_LEVEL_INFO
    uint32_t avg_frame_time = ra_filter_run(&ra_filter, frame_time);
#endif
    log_i(
      "MJPG: %" PRIu32 "B %" PRId32 "ms (%.1ffps), AVG: %" PRIu32 "ms (%.1ffps)", (uint32_t)_jpg_buf_len, (int32_t)frame_time, 1000.0 / frame_time,
      avg_frame_time, 1000.0 / avg_frame_time
    );
  }

  if (videoFile) {
    videoFile.close();
    wasRecordingLastCycle = false;
  }

#if defined(LED_GPIO_NUM)
  isStreaming = false;
  enable_led(false);
#endif

  return res;
}

static esp_err_t parse_get(httpd_req_t *req, char **obuf) {
  char *buf = NULL;
  size_t buf_len = 0;

  buf_len = httpd_req_get_url_query_len(req) + 1;
  if (buf_len > 1) {
    buf = (char *)malloc(buf_len);
    if (!buf) {
      httpd_resp_send_500(req);
      return ESP_FAIL;
    }
    if (httpd_req_get_url_query_str(req, buf, buf_len) == ESP_OK) {
      *obuf = buf;
      return ESP_OK;
    }
    free(buf);
  }
  httpd_resp_send_404(req);
  return ESP_FAIL;
}

static esp_err_t cmd_handler(httpd_req_t *req) {
  char *buf = NULL;
  char variable[32];
  char value[32];

  if (parse_get(req, &buf) != ESP_OK) {
    return ESP_FAIL;
  }
  if (httpd_query_key_value(buf, "var", variable, sizeof(variable)) != ESP_OK || httpd_query_key_value(buf, "val", value, sizeof(value)) != ESP_OK) {
    free(buf);
    httpd_resp_send_404(req);
    return ESP_FAIL;
  }
  free(buf);

  int val = atoi(value);
  log_i("%s = %d", variable, val);
  sensor_t *s = esp_camera_sensor_get();
  int res = 0;

  if (!strcmp(variable, "framesize")) {
    if (s->pixformat == PIXFORMAT_JPEG) {
      res = s->set_framesize(s, (framesize_t)val);
    }
  } else if (!strcmp(variable, "quality")) {
    res = s->set_quality(s, val);
  } else if (!strcmp(variable, "contrast")) {
    res = s->set_contrast(s, val);
  } else if (!strcmp(variable, "brightness")) {
    res = s->set_brightness(s, val);
  } else if (!strcmp(variable, "saturation")) {
    res = s->set_saturation(s, val);
  } else if (!strcmp(variable, "gainceiling")) {
    res = s->set_gainceiling(s, (gainceiling_t)val);
  } else if (!strcmp(variable, "colorbar")) {
    res = s->set_colorbar(s, val);
  } else if (!strcmp(variable, "awb")) {
    res = s->set_whitebal(s, val);
  } else if (!strcmp(variable, "agc")) {
    res = s->set_gain_ctrl(s, val);
  } else if (!strcmp(variable, "aec")) {
    res = s->set_exposure_ctrl(s, val);
  } else if (!strcmp(variable, "hmirror")) {
    res = s->set_hmirror(s, val);
  } else if (!strcmp(variable, "vflip")) {
    res = s->set_vflip(s, val);
  } else if (!strcmp(variable, "awb_gain")) {
    res = s->set_awb_gain(s, val);
  } else if (!strcmp(variable, "agc_gain")) {
    res = s->set_agc_gain(s, val);
  } else if (!strcmp(variable, "aec_value")) {
    res = s->set_aec_value(s, val);
  } else if (!strcmp(variable, "aec2")) {
    res = s->set_aec2(s, val);
  } else if (!strcmp(variable, "dcw")) {
    res = s->set_dcw(s, val);
  } else if (!strcmp(variable, "bpc")) {
    res = s->set_bpc(s, val);
  } else if (!strcmp(variable, "wpc")) {
    res = s->set_wpc(s, val);
  } else if (!strcmp(variable, "raw_gma")) {
    res = s->set_raw_gma(s, val);
  } else if (!strcmp(variable, "lenc")) {
    res = s->set_lenc(s, val);
  } else if (!strcmp(variable, "special_effect")) {
    res = s->set_special_effect(s, val);
  } else if (!strcmp(variable, "wb_mode")) {
    res = s->set_wb_mode(s, val);
  } else if (!strcmp(variable, "ae_level")) {
    res = s->set_ae_level(s, val);
  }
#if defined(LED_GPIO_NUM)
  else if (!strcmp(variable, "led_intensity")) {
    led_duty = val;
    if (isStreaming) {
      enable_led(true);
    }
  }
#endif
  else {
    log_i("Unknown command: %s", variable);
    res = -1;
  }

  if (res < 0) {
    return httpd_resp_send_500(req);
  }

  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, NULL, 0);
}

static int print_reg(char *p, char *end, sensor_t *s, uint16_t reg, uint32_t mask) {
  return snprintf(p, end - p, "\"0x%04x\":%d,", reg, s->get_reg(s, reg, mask));
}

static esp_err_t status_handler(httpd_req_t *req) {
  static char json_response[1024];

  sensor_t *s = esp_camera_sensor_get();
  char *p = json_response;
  char *end = json_response + sizeof(json_response);
  *p++ = '{';

  if (s->id.PID == OV5640_PID || s->id.PID == OV3660_PID) {
    for (int reg = 0x3400; reg < 0x3406; reg += 2) {
      p += print_reg(p, end, s, reg, 0xFFF);  
    }
    p += print_reg(p, end, s, 0x3406, 0xFF);

    p += print_reg(p, end, s, 0x3500, 0xFFFF0);  
    p += print_reg(p, end, s, 0x3503, 0xFF);
    p += print_reg(p, end, s, 0x350a, 0x3FF);   
    p += print_reg(p, end, s, 0x350c, 0xFFFF);  

    for (int reg = 0x5480; reg <= 0x5490; reg++) {
      p += print_reg(p, end, s, reg, 0xFF);
    }

    for (int reg = 0x5380; reg <= 0x538b; reg++) {
      p += print_reg(p, end, s, reg, 0xFF);
    }

    for (int reg = 0x5580; reg < 0x558a; reg++) {
      p += print_reg(p, end, s, reg, 0xFF);
    }
    p += print_reg(p, end, s, 0x558a, 0x1FF);  
  } else if (s->id.PID == OV2640_PID) {
    p += print_reg(p, end, s, 0xd3, 0xFF);
    p += print_reg(p, end, s, 0x111, 0xFF);
    p += print_reg(p, end, s, 0x132, 0xFF);
  }

  p += snprintf(p, end - p, "\"xclk\":%u,", s->xclk_freq_hz / 1000000);
  p += snprintf(p, end - p, "\"pixformat\":%u,", s->pixformat);
  p += snprintf(p, end - p, "\"framesize\":%u,", s->status.framesize);
  p += snprintf(p, end - p, "\"quality\":%u,", s->status.quality);
  p += snprintf(p, end - p, "\"brightness\":%d,", s->status.brightness);
  p += snprintf(p, end - p, "\"contrast\":%d,", s->status.contrast);
  p += snprintf(p, end - p, "\"saturation\":%d,", s->status.saturation);
  p += snprintf(p, end - p, "\"sharpness\":%d,", s->status.sharpness);
  p += snprintf(p, end - p, "\"special_effect\":%u,", s->status.special_effect);
  p += snprintf(p, end - p, "\"wb_mode\":%u,", s->status.wb_mode);
  p += snprintf(p, end - p, "\"awb\":%u,", s->status.awb);
  p += snprintf(p, end - p, "\"awb_gain\":%u,", s->status.awb_gain);
  p += snprintf(p, end - p, "\"aec\":%u,", s->status.aec);
  p += snprintf(p, end - p, "\"aec2\":%u,", s->status.aec2);
  p += snprintf(p, end - p, "\"ae_level\":%d,", s->status.ae_level);
  p += snprintf(p, end - p, "\"aec_value\":%u,", s->status.aec_value);
  p += snprintf(p, end - p, "\"agc\":%u,", s->status.agc);
  p += snprintf(p, end - p, "\"agc_gain\":%u,", s->status.agc_gain);
  p += snprintf(p, end - p, "\"gainceiling\":%u,", s->status.gainceiling);
  p += snprintf(p, end - p, "\"bpc\":%u,", s->status.bpc);
  p += snprintf(p, end - p, "\"wpc\":%u,", s->status.wpc);
  p += snprintf(p, end - p, "\"raw_gma\":%u,", s->status.raw_gma);
  p += snprintf(p, end - p, "\"lenc\":%u,", s->status.lenc);
  p += snprintf(p, end - p, "\"hmirror\":%u,", s->status.hmirror);
  p += snprintf(p, end - p, "\"vflip\":%u,", s->status.vflip);
  p += snprintf(p, end - p, "\"dcw\":%u,", s->status.dcw);
  p += snprintf(p, end - p, "\"colorbar\":%u", s->status.colorbar);
#if defined(LED_GPIO_NUM)
  p += snprintf(p, end - p, ",\"led_intensity\":%u", led_duty);
#else
  p += snprintf(p, end - p, ",\"led_intensity\":%d", -1);
#endif
  *p++ = '}';
  *p++ = 0;
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, json_response, strlen(json_response));
}

static esp_err_t xclk_handler(httpd_req_t *req) {
  char *buf = NULL;
  char _xclk[32];

  if (parse_get(req, &buf) != ESP_OK) {
    return ESP_FAIL;
  }
  if (httpd_query_key_value(buf, "xclk", _xclk, sizeof(_xclk)) != ESP_OK) {
    free(buf);
    httpd_resp_send_404(req);
    return ESP_FAIL;
  }
  free(buf);

  int xclk = atoi(_xclk);
  log_i("Set XCLK: %d MHz", xclk);

  sensor_t *s = esp_camera_sensor_get();
  int res = s->set_xclk(s, LEDC_TIMER_0, xclk);
  if (res) {
    return httpd_resp_send_500(req);
  }

  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, NULL, 0);
}

static esp_err_t reg_handler(httpd_req_t *req) {
  char *buf = NULL;
  char _reg[32];
  char _mask[32];
  char _val[32];

  if (parse_get(req, &buf) != ESP_OK) {
    return ESP_FAIL;
  }
  if (httpd_query_key_value(buf, "reg", _reg, sizeof(_reg)) != ESP_OK || httpd_query_key_value(buf, "mask", _mask, sizeof(_mask)) != ESP_OK
      || httpd_query_key_value(buf, "val", _val, sizeof(_val)) != ESP_OK) {
    free(buf);
    httpd_resp_send_404(req);
    return ESP_FAIL;
  }
  free(buf);

  int reg = atoi(_reg);
  int mask = atoi(_mask);
  int val = atoi(_val);
  log_i("Set Register: reg: 0x%02x, mask: 0x%02x, value: 0x%02x", reg, mask, val);

  sensor_t *s = esp_camera_sensor_get();
  int res = s->set_reg(s, reg, mask, val);
  if (res) {
    return httpd_resp_send_500(req);
  }

  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, NULL, 0);
}

static esp_err_t greg_handler(httpd_req_t *req) {
  char *buf = NULL;
  char _reg[32];
  char _mask[32];

  if (parse_get(req, &buf) != ESP_OK) {
    return ESP_FAIL;
  }
  if (httpd_query_key_value(buf, "reg", _reg, sizeof(_reg)) != ESP_OK || httpd_query_key_value(buf, "mask", _mask, sizeof(_mask)) != ESP_OK) {
    free(buf);
    httpd_resp_send_404(req);
    return ESP_FAIL;
  }
  free(buf);

  int reg = atoi(_reg);
  int mask = atoi(_mask);
  sensor_t *s = esp_camera_sensor_get();
  int res = s->get_reg(s, reg, mask);
  if (res < 0) {
    return httpd_resp_send_500(req);
  }
  log_i("Get Register: reg: 0x%02x, mask: 0x%02x, value: 0x%02x", reg, mask, res);

  char buffer[20];
  const char *val = itoa(res, buffer, 10);
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, val, strlen(val));
}

static int parse_get_var(char *buf, const char *key, int def) {
  char _int[16];
  if (httpd_query_key_value(buf, key, _int, sizeof(_int)) != ESP_OK) {
    return def;
  }
  return atoi(_int);
}

static esp_err_t pll_handler(httpd_req_t *req) {
  char *buf = NULL;

  if (parse_get(req, &buf) != ESP_OK) {
    return ESP_FAIL;
  }

  int bypass = parse_get_var(buf, "bypass", 0);
  int mul = parse_get_var(buf, "mul", 0);
  int sys = parse_get_var(buf, "sys", 0);
  int root = parse_get_var(buf, "root", 0);
  int pre = parse_get_var(buf, "pre", 0);
  int seld5 = parse_get_var(buf, "seld5", 0);
  int pclken = parse_get_var(buf, "pclken", 0);
  int pclk = parse_get_var(buf, "pclk", 0);
  free(buf);

  log_i("Set Pll: bypass: %d, mul: %d, sys: %d, root: %d, pre: %d, seld5: %d, pclken: %d, pclk: %d", bypass, mul, sys, root, pre, seld5, pclken, pclk);
  sensor_t *s = esp_camera_sensor_get();
  int res = s->set_pll(s, bypass, mul, sys, root, pre, seld5, pclken, pclk);
  if (res) {
    return httpd_resp_send_500(req);
  }

  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, NULL, 0);
}

static esp_err_t win_handler(httpd_req_t *req) {
  char *buf = NULL;

  if (parse_get(req, &buf) != ESP_OK) {
    return ESP_FAIL;
  }

  int startX = parse_get_var(buf, "sx", 0);
  int startY = parse_get_var(buf, "sy", 0);
  int endX = parse_get_var(buf, "ex", 0);
  int endY = parse_get_var(buf, "ey", 0);
  int offsetX = parse_get_var(buf, "offx", 0);
  int offsetY = parse_get_var(buf, "offy", 0);
  int totalX = parse_get_var(buf, "tx", 0);
  int totalY = parse_get_var(buf, "ty", 0);  
  int outputX = parse_get_var(buf, "ox", 0);
  int outputY = parse_get_var(buf, "oy", 0);
  bool scale = parse_get_var(buf, "scale", 0) == 1;
  bool binning = parse_get_var(buf, "binning", 0) == 1;
  free(buf);

  log_i(
    "Set Window: Start: %d %d, End: %d %d, Offset: %d %d, Total: %d %d, Output: %d %d, Scale: %u, Binning: %u", startX, startY, endX, endY, offsetX, offsetY,
    totalX, totalY, outputX, outputY, scale, binning  
  );
  sensor_t *s = esp_camera_sensor_get();
  int res = s->set_res_raw(s, startX, startY, endX, endY, offsetX, offsetY, totalX, totalY, outputX, outputY, scale, binning);  
  if (res) {
    return httpd_resp_send_500(req);
  }

  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, NULL, 0);
}

static esp_err_t car_control_handler(httpd_req_t *req) {
  char *buf = NULL;
  char dir[8] = {0};

  if (parse_get(req, &buf) != ESP_OK) {
    return ESP_FAIL;
  }
  if (httpd_query_key_value(buf, "dir", dir, sizeof(dir)) != ESP_OK) {
    free(buf);
    httpd_resp_send_404(req);
    return ESP_FAIL;
  }
  free(buf);

  log_i("Car control: %s", dir);
  car_control(dir);

  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, "OK", 2);
}

// Handler to pull directory collection array and drop it as JSON strings
static esp_err_t list_files_handler(httpd_req_t *req) {
  File root = SD_MMC.open("/");
  if (!root) {
    log_e("Failed to open directory");
    return httpd_resp_send_500(req);
  }
  if (!root.isDirectory()) {
    log_e("Not a directory");
    return httpd_resp_send_500(req);
  }

  // Large static payload structure to compile entries safely
  static char json_buf[2048];
  char *p = json_buf;
  char *end = json_buf + sizeof(json_buf);

  p += snprintf(p, end - p, "[");
  File file = root.openNextFile();
  bool first = true;

  while (file) {
    if (!file.isDirectory()) {
      if (!first) {
        p += snprintf(p, end - p, ",");
      }
      first = false;
      p += snprintf(p, end - p, "{\"name\":\"%s\",\"size\":%d}", file.name(), (int)file.size());
    }
    file = root.openNextFile();
  }
  p += snprintf(p, end - p, "]");

  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, json_buf, strlen(json_buf));
}

// Serves the requested resource directly out of physical clusters onto TCP packets
static esp_err_t view_file_handler(httpd_req_t *req) {
  char *buf = NULL;
  char filename[64] = {0};

  if (parse_get(req, &buf) != ESP_OK) {
    return ESP_FAIL;
  }
  if (httpd_query_key_value(buf, "file", filename, sizeof(filename)) != ESP_OK) {
    free(buf);
    return httpd_resp_send_404(req);
  }
  free(buf);

  // Safely prepend root context identifier to lookup path string matching rules
  char filepath[128];
  if (filename[0] == '/') {
    snprintf(filepath, sizeof(filepath), "%s", filename);
  } else {
    snprintf(filepath, sizeof(filepath), "/%s", filename);
  }

  File file = SD_MMC.open(filepath, FILE_READ);
  if (!file || file.isDirectory()) {
    log_e("Failed to open file or object is target path directory context: %s", filepath);
    return httpd_resp_send_404(req);
  }

  // Detect mime extension maps to flag dynamic header attributes
  String nameStr = String(filename);
  if (nameStr.endsWith(".jpg") || nameStr.endsWith(".jpeg")) {
    httpd_resp_set_type(req, "image/jpeg");
  } else if (nameStr.endsWith(".png")) {
    httpd_resp_set_type(req, "image/png");
  } else if (nameStr.endsWith(".avi")) {
    httpd_resp_set_type(req, "video/x-msvideo");
  } else {
    httpd_resp_set_type(req, "application/octet-stream");
  }
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

  // Transfer file chunk stream smoothly without flooding small physical heap regions
  uint8_t chunk[512];
  size_t bytes_read;
  while ((bytes_read = file.read(chunk, sizeof(chunk))) > 0) {
    if (httpd_resp_send_chunk(req, (const char *)chunk, bytes_read) != ESP_OK) {
      file.close();
      return ESP_FAIL;
    }
  }
  httpd_resp_send_chunk(req, NULL, 0);
  file.close();
  return ESP_OK;
}

// Deletes the specified resource off the physical filesystem storage tracks
static esp_err_t delete_file_handler(httpd_req_t *req) {
  char *buf = NULL;
  char filename[64] = {0};

  if (parse_get(req, &buf) != ESP_OK) {
    return ESP_FAIL;
  }
  if (httpd_query_key_value(buf, "file", filename, sizeof(filename)) != ESP_OK) {
    free(buf);
    return httpd_resp_send_404(req);
  }
  free(buf);

  char filepath[128];
  if (filename[0] == '/') {
    snprintf(filepath, sizeof(filepath), "%s", filename);
  } else {
    snprintf(filepath, sizeof(filepath), "/%s", filename);
  }

  if (SD_MMC.exists(filepath)) {
    if (SD_MMC.remove(filepath)) {
      log_i("Successfully deleted file: %s", filepath);
      httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
      return httpd_resp_send(req, "DELETED", 7);
    } else {
      log_e("Failed to execute remove operations sequence on: %s", filepath);
      return httpd_resp_send_500(req);
    }
  }

  return httpd_resp_send_404(req);
}

// Custom control page with Auto / Manual mode switch & SD Storage Media Controls
static const char CAR_INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Final Year Project</title>
  <style>
    body { font-family: Arial, sans-serif; text-align: center; background:#222; color:#eee; margin:0; padding:10px; }
    h2 { margin: 8px 0; }
    #stream { max-width: 100%; border: 2px solid #555; border-radius: 8px; margin-top:8px; }
    .mode-switch { margin: 12px 0; }
    .mode-switch button {
      padding: 10px 24px; font-size: 16px; margin: 0 4px;
      border: none; border-radius: 6px; cursor: pointer; background:#444; color:#eee;
    }
    .mode-switch button.active { background:#2a7; color:#fff; }
    #manualPanel { display:none; margin-top: 16px; }
    .pad {
      display: grid;
      grid-template-columns: 70px 70px 70px;
      grid-template-rows: 70px 70px 70px;
      gap: 8px;
      justify-content: center;
      margin: 0 auto;
    }
    .pad button {
      font-size: 22px; font-weight:bold; border-radius: 10px; border:none;
      background:#2a7; color:#fff; cursor:pointer; user-select:none;
    }
    .pad button:active { background:#185; }
    #f { grid-column: 2; grid-row: 1; }
    #l { grid-column: 1; grid-row: 2; }
    #s { grid-column: 2; grid-row: 2; background:#a33; }
    #r { grid-column: 3; grid-row: 2; }
    #b { grid-column: 2; grid-row: 3; }
    .settings { margin-top: 16px; }
    .settings label { display:inline-block; width:120px; text-align:right; margin-right:8px; }
    
    /* White LED Toggle Button Style */
    .led-container { margin: 15px 0; }
    #ledBtn {
      padding: 12px 35px; font-size: 18px; font-weight: bold;
      border: none; border-radius: 8px; cursor: pointer;
      background: #2a7; color: #fff; transition: background 0.3s;
    }
    #ledBtn.led-on { background: #a33; }

    /* University Logos styling */
    .uni-logo {
      position: absolute;
      top: 10px;
      width: 65px;
      height: auto;
      z-index: 10;
    }
    .logo-left { left: 15px; }
    .logo-right { right: 15px; }

    /* Storage Buttons for SD Card Features */
    .sd-container {
      margin: 15px 0;
      display: flex;
      justify-content: center;
      gap: 15px;
    }
    .sd-btn {
      padding: 12px 25px; font-size: 16px; font-weight: bold;
      border: none; border-radius: 8px; cursor: pointer;
      background: #d32f2f; color: #fff; transition: all 0.2s;
    }
    .sd-btn:active { background: #9a0007; }
    .recording { background: #555 !important; animation: pulse 1.5s infinite; }
    @keyframes pulse {
      0% { opacity: 1; }
      50% { opacity: 0.6; }
      100% { opacity: 1; }
    }
    #timerDisplay {
      font-size: 18px; font-weight: bold; color: #ff5252;
      margin-top: 5px; display: none;
    }

    /* Modal file explorer configurations overlays */
    .modal {
      display: none; position: fixed; z-index: 100; left: 0; top: 0;
      width: 100%; height: 100%; background-color: rgba(0,0,0,0.9);
      overflow-y: auto; box-sizing: border-box; padding: 20px;
    }
    .modal-content {
      background-color: #333; margin: auto; padding: 20px;
      border: 1px solid #888; width: 90%; max-width: 600px; border-radius: 10px;
    }
    .close { color: #aaa; float: right; font-size: 28px; font-weight: bold; cursor: pointer; }
    .close:hover { color: #fff; }
    .file-item {
      display: flex; justify-content: space-between; align-items: center;
      padding: 10px; border-bottom: 1px solid #555; text-align: left;
    }
    .file-item a { color: #2a7; font-weight: bold; text-decoration: none; word-break: break-all; margin-right: 10px; }
    .file-item span { color: #bbb; font-size: 14px; white-space: nowrap; }
    .delete-btn {
      color: #ff5252; font-weight: bold; cursor: pointer; margin-left: 15px;
      padding: 4px 8px; border: 1px solid #ff5252; border-radius: 4px; background: transparent;
    }
    .delete-btn:hover { background: #ff5252; color: #fff; }
    #myFilesBtn { background: #007bff; }

    /* Media query to adjust content spacing away from fixed absolute logos on smaller viewports */
    @media (max-width: 480px) {
      h2 { margin-top: 60px; }
    }
  </style>
</head>
<body>
  <img src="/view_file?file=logo.png" class="uni-logo logo-left" alt="Bouira University Logo Left">
  <img src="/view_file?file=logo.png" class="uni-logo logo-right" alt="Bouira University Logo Right">

  <h2>Final Year Project</h2>
  <div class="mode-switch">
    <button id="autoBtn" class="active" onclick="setMode('auto')">AUTO</button>
    <button id="manualBtn" onclick="setMode('manual')">MANUAL</button>
  </div>

  <div class="led-container">
    <button id="ledBtn" onclick="toggleWhiteLed()">ON</button>
  </div>

  <div class="sd-container">
    <button id="photoSdBtn" class="sd-btn" onclick="takePhotoSD()">TAKE PHOTO</button>
    <button id="videoSdBtn" class="sd-btn" onclick="toggleVideoSD()">START VIDEO</button>
    <button id="myFilesBtn" class="sd-btn" onclick="openFileExplorer()">MY FILES</button>
  </div>
  <div id="timerDisplay">00:00</div>

  <img id="stream" src="" alt="Camera Stream">

 <div id="manualPanel">
  <div class="pad">
    <button id="f" ontouchstart="send('F')" ontouchend="send('S')" onmousedown="send('F')" onmouseup="send('S')">F</button>
    <br>
    <button id="l" ontouchstart="send('L')" ontouchend="send('S')" onmousedown="send('L')" onmouseup="send('S')">L</button>
    
    <button id="s" onclick="send('S')">S</button> 
    
    <button id="r" ontouchstart="send('R')" ontouchend="send('S')" onmousedown="send('R')" onmouseup="send('S')">R</button>
    <br>
    <button id="b" ontouchstart="send('B')" ontouchend="send('S')" onmousedown="send('B')" onmouseup="send('S')">B</button>
  </div>
</div>

  <div class="settings">
    <h3>Camera Settings</h3>
    <div><label>Brightness</label><input type="range" min="-2" max="2" value="0" onchange="setVar('brightness', this.value)"></div>
    <div><label>Contrast</label><input type="range" min="-2" max="2" value="0" onchange="setVar('contrast', this.value)"></div>
    <div><label>Saturation</label><input type="range" min="-2" max="2" value="0" onchange="setVar('saturation', this.value)"></div>
    <div><label>Special Effect</label>
      <select onchange="setVar('special_effect', this.value)">
        <option value="0">No Effect</option>
        <option value="1">Negative</option>
        <option value="2">Grayscale</option>
        <option value="3">Red Tint</option>
        <option value="4">Green Tint</option>
        <option value="5">Blue Tint</option>
        <option value="6">Sepia</option>
      </select>
    </div>
    <div><label>H-Mirror</label><input type="checkbox" onchange="setVar('hmirror', this.checked?1:0)"></div>
    <div><label>V-Flip</label><input type="checkbox" onchange="setVar('vflip', this.checked?1:0)"></div>
    <div><label>Frame Size</label>
      <select onchange="setVar('framesize', this.value)">
        <option value="5">QVGA</option>
        <option value="6">CIF</option>
        <option value="8" selected>VGA</option>
        <option value="9">SVGA</option>
        <option value="10">XGA</option>
        <option value="13">UXGA</option>
      </select>
    </div>
  </div>

  <div id="explorerModal" class="modal">
    <div class="modal-content">
      <span class="close" onclick="closeFileExplorer()">&times;</span>
      <h3>SD Card Storage Files</h3>
      <div id="fileListContainer">Loading directory items...</div>
    </div>
  </div>

<script>
  const baseHost = window.location.hostname;
  const streamPort = (location.port ? (parseInt(location.port) + 1) : 81);
  document.getElementById('stream').src = 'http://' + baseHost + ':' + streamPort + '/stream';

  let mode = 'auto';
  function setMode(m) {
    mode = m;
    document.getElementById('autoBtn').classList.toggle('active', m === 'auto');
    document.getElementById('manualBtn').classList.toggle('active', m === 'manual');
    document.getElementById('manualPanel').style.display = (m === 'manual') ? 'block' : 'none';
    
    fetch('/car_control?dir=' + m).catch(()=>{});
  }

  function send(dir) {
    if (mode !== 'manual') return;
    fetch('/car_control?dir=' + dir).catch(()=>{});
  }

  function setVar(name, val) {
    fetch('/control?var=' + name + '&val=' + val).catch(()=>{});
  }

  let whiteLedState = false;
  function toggleWhiteLed() {
    whiteLedState = !whiteLedState;
    const btn = document.getElementById('ledBtn');
    
    if (whiteLedState) {
      fetch('/control?var=led_intensity&val=255').catch(()=>{});
      btn.innerText = "OFF";
      btn.classList.add('led-on');
    } else {
      fetch('/control?var=led_intensity&val=0').catch(()=>{});
      btn.innerText = "ON";
      btn.classList.remove('led-on');
    }
  }

  // Handles capturing a single photo snapshot to SD
  function takePhotoSD() {
    const btn = document.getElementById('photoSdBtn');
    btn.innerText = "SAVING...";
    btn.disabled = true;
    
    fetch('/capture_sd')
      .then(() => { alert("Photo successfully saved to SD Card!"); })
      .catch(() => { alert("Failed to save photo."); })
      .finally(() => {
        btn.innerText = "TAKE PHOTO";
        btn.disabled = false;
      });
  }

  // Manages video recording state logic and UI duration timer tracking
  let recordingState = false;
  let timerInterval = null;
  let secondsElapsed = 0;

  function toggleVideoSD() {
    recordingState = !recordingState;
    const btn = document.getElementById('videoSdBtn');
    const timerText = document.getElementById('timerDisplay');

    if (recordingState) {
      // Send command to start writing video frames in the stream loop
      fetch('/video_sd?cmd=start').catch(()=>{});
      btn.innerText = "STOP VIDEO";
      btn.classList.add('recording');
      
      // Reset and display running clock timer
      secondsElapsed = 0;
      timerText.innerText = "00:00";
      timerText.style.display = "block";
      timerInterval = setInterval(() => {
        secondsElapsed++;
        let mins = Math.floor(secondsElapsed / 60).toString().padStart(2, '0');
        let secs = (secondsElapsed % 60).toString().padStart(2, '0');
        timerText.innerText = mins + ":" + secs;
      }, 1000);
    } else {
      // Send stop command to finish file encapsulation writing
      fetch('/video_sd?cmd=stop').catch(()=>{});
      btn.innerText = "START VIDEO";
      btn.classList.remove('recording');
      
      clearInterval(timerInterval);
      timerText.style.display = "none";
      alert("Video file compiled and successfully saved to SD Card!");
    }
  }

  // Fetch file items and build list elements
  function openFileExplorer() {
    document.getElementById('explorerModal').style.display = "block";
    const container = document.getElementById('fileListContainer');
    container.innerHTML = "Fetching file directory logs...";

    fetch('/list_files')
      .then(res => res.json())
      .then(data => {
        if(data.length === 0) {
          container.innerHTML = "<p>No recorded assets found on storage drive.</p>";
          return;
        }
        container.innerHTML = "";
        data.forEach(item => {
          const div = document.createElement('div');
          div.className = 'file-item';
          
          const sizeKb = (item.size / 1024).toFixed(1);
          div.innerHTML = `
            <div>
              <a href="/view_file?file=${encodeURIComponent(item.name)}" target="_blank">${item.name}</a> 
              <span>(${sizeKb} KB)</span>
            </div>
            <button class="delete-btn" onclick="deleteFileSD('${item.name}')">🗑️</button>
          `;
          container.appendChild(div);
        });
      })
      .catch(() => {
        container.innerHTML = "Error parsing file map array payload properties index rules metrics configuration.";
      });
  }

  function deleteFileSD(filename) {
    if(!confirm("Are you sure you want to delete " + filename + "?")) return;
    
    fetch('/delete_file?file=' + encodeURIComponent(filename))
      .then(res => {
        if(res.ok) {
          alert("File deleted successfully!");
          openFileExplorer(); // Refresh layout directory dynamically
        } else {
          alert("Could not remove specified asset.");
        }
      })
      .catch(() => { alert("Error trying to process target removal operation request."); });
  }

  function closeFileExplorer() {
    document.getElementById('explorerModal').style.display = "none";
  }

  document.addEventListener('keydown', (e) => {
    if (mode !== 'manual') return;
    switch(e.key.toLowerCase()) {
      case 'w': send('F'); break;
      case 's': send('B'); break;
      case 'a': send('L'); break;
      case 'd': send('R'); break;
      case ' ': send('S'); break;
    }
  });
  document.addEventListener('keyup', (e) => {
    if (mode !== 'manual') return;
    if (['w','a','s','d'].includes(e.key.toLowerCase())) send('S');
  });
</script>
</body>
</html>
)rawliteral";

static esp_err_t index_handler(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, CAR_INDEX_HTML, strlen(CAR_INDEX_HTML));
}

void startCameraServer() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.max_uri_handlers = 16;

  httpd_uri_t index_uri = {
    .uri = "/",
    .method = HTTP_GET,
    .handler = index_handler,
    .user_ctx = NULL
  };

  httpd_uri_t status_uri = {
    .uri = "/status",
    .method = HTTP_GET,
    .handler = status_handler,
    .user_ctx = NULL
  };

  httpd_uri_t cmd_uri = {
    .uri = "/control",
    .method = HTTP_GET,
    .handler = cmd_handler,
    .user_ctx = NULL
  };

  httpd_uri_t capture_uri = {
    .uri = "/capture",
    .method = HTTP_GET,
    .handler = capture_handler,
    .user_ctx = NULL
  };

  httpd_uri_t stream_uri = {
    .uri = "/stream",
    .method = HTTP_GET,
    .handler = stream_handler,
    .user_ctx = NULL
  };

  httpd_uri_t bmp_uri = {
    .uri = "/bmp",
    .method = HTTP_GET,
    .handler = bmp_handler,
    .user_ctx = NULL
  };

  httpd_uri_t xclk_uri = {
    .uri = "/xclk",
    .method = HTTP_GET,
    .handler = xclk_handler,
    .user_ctx = NULL
  };

  httpd_uri_t reg_uri = {
    .uri = "/reg",
    .method = HTTP_GET,
    .handler = reg_handler,
    .user_ctx = NULL
  };

  httpd_uri_t greg_uri = {
    .uri = "/greg",
    .method = HTTP_GET,
    .handler = greg_handler,
    .user_ctx = NULL
  };

  httpd_uri_t pll_uri = {
    .uri = "/pll",
    .method = HTTP_GET,
    .handler = pll_handler,
    .user_ctx = NULL
  };

  httpd_uri_t win_uri = {
    .uri = "/resolution",
    .method = HTTP_GET,
    .handler = win_handler,
    .user_ctx = NULL
  };

  httpd_uri_t car_control_uri = {
    .uri = "/car_control",
    .method = HTTP_GET,
    .handler = car_control_handler,
    .user_ctx = NULL
  };

  // Mount handles to link our buttons with the SD features
  httpd_uri_t capture_sd_uri = {
    .uri = "/capture_sd",
    .method = HTTP_GET,
    .handler = capture_sd_handler,
    .user_ctx = NULL
  };

  httpd_uri_t video_sd_uri = {
    .uri = "/video_sd",
    .method = HTTP_GET,
    .handler = video_sd_handler,
    .user_ctx = NULL
  };

  httpd_uri_t list_files_uri = {
    .uri = "/list_files",
    .method = HTTP_GET,
    .handler = list_files_handler,
    .user_ctx = NULL
  };

  httpd_uri_t view_file_uri = {
    .uri = "/view_file",
    .method = HTTP_GET,
    .handler = view_file_handler,
    .user_ctx = NULL
  };

  httpd_uri_t delete_file_uri = {
    .uri = "/delete_file",
    .method = HTTP_GET,
    .handler = delete_file_handler,
    .user_ctx = NULL
  };

  ra_filter_init(&ra_filter, 20);

  log_i("Starting web server on port: '%u'", config.server_port);
  if (httpd_start(&camera_httpd, &config) == ESP_OK) {
    httpd_register_uri_handler(camera_httpd, &index_uri);
    httpd_register_uri_handler(camera_httpd, &cmd_uri);
    httpd_register_uri_handler(camera_httpd, &status_uri);
    httpd_register_uri_handler(camera_httpd, &capture_uri);
    httpd_register_uri_handler(camera_httpd, &bmp_uri);

    httpd_register_uri_handler(camera_httpd, &xclk_uri);
    httpd_register_uri_handler(camera_httpd, &reg_uri);
    httpd_register_uri_handler(camera_httpd, &greg_uri);
    httpd_register_uri_handler(camera_httpd, &pll_uri);
    httpd_register_uri_handler(camera_httpd, &win_uri);
    httpd_register_uri_handler(camera_httpd, &car_control_uri);
    
    // Registering new SD Card endpoint rules
    httpd_register_uri_handler(camera_httpd, &capture_sd_uri);
    httpd_register_uri_handler(camera_httpd, &video_sd_uri);
    httpd_register_uri_handler(camera_httpd, &list_files_uri);
    httpd_register_uri_handler(camera_httpd, &view_file_uri);
    httpd_register_uri_handler(camera_httpd, &delete_file_uri);
  }

  config.server_port += 1;
  config.ctrl_port += 1;
  log_i("Starting stream server on port: '%u'", config.server_port);
  if (httpd_start(&stream_httpd, &config) == ESP_OK) {
    httpd_register_uri_handler(stream_httpd, &stream_uri);
  }
}

void setupLedFlash() {
#if defined(LED_GPIO_NUM)
  ledcSetup(4, 5000, 8);      // channel 4, 5kHz, 8-bit
  ledcAttachPin(LED_GPIO_NUM, 4);
#else
  log_i("LED flash is disabled -> LED_GPIO_NUM undefined");
#endif
}