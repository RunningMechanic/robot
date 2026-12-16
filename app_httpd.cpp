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

#if defined(ARDUINO_ARCH_ESP32) && defined(CONFIG_ARDUHAL_ESP_LOG)
#include "esp32-hal-log.h"
#endif

#if defined(LED_GPIO_NUM)
#define CONFIG_LED_MAX_INTENSITY 255

int led_duty = 0;
bool isStreaming = false;
static bool flash_pwm_ready = false;
#endif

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
  size_t size;
  size_t index;
  size_t count;
  int sum;
  int *values;
} ra_filter_t;

static ra_filter_t ra_filter;

static ra_filter_t *ra_filter_init(ra_filter_t *filter, size_t sample_size) {
  if (!filter || sample_size == 0) {
    return NULL;
  }
  memset(filter, 0, sizeof(ra_filter_t));
  filter->values = (int *)calloc(sample_size, sizeof(int));
  if (!filter->values) {
    return NULL;
  }
  filter->size = sample_size;
  return filter;
}

#if ARDUHAL_LOG_LEVEL >= ARDUHAL_LOG_LEVEL_INFO
static int ra_filter_run(ra_filter_t *filter, int value) {
  if (!filter || !filter->values || filter->size == 0) {
    return value;
  }
  filter->sum -= filter->values[filter->index];
  filter->values[filter->index] = value;
  filter->sum += filter->values[filter->index];
  filter->index = (filter->index + 1) % filter->size;
  if (filter->count < filter->size) {
    filter->count++;
  }
  return filter->sum / filter->count;
}
#endif

#if defined(LED_GPIO_NUM)
void enable_led(bool en) {
  if (!flash_pwm_ready || LED_GPIO_NUM < 0) {
    return;
  }
  int duty = en ? led_duty : 0;
  if (en && isStreaming && (led_duty > CONFIG_LED_MAX_INTENSITY)) {
    duty = CONFIG_LED_MAX_INTENSITY;
  }
  ledcWrite(LED_GPIO_NUM, (uint32_t)duty);
  log_i("Set LED intensity to %d", duty);
}
#endif

// =========================================================================
// TB6612FNG モータードライバ制御（PWMA/AIN1/AIN2, PWMB/BIN1/BIN2）
// =========================================================================
extern int motorPinPwmA;
extern int motorPinAin1;
extern int motorPinAin2;

extern int motorPinPwmB;
extern int motorPinBin1;
extern int motorPinBin2;

static bool g_pwm_a_ready = false;
static bool g_pwm_b_ready = false;
static int g_motor_speed = 200;
static char g_motor_dir[16] = "stop";

static void safeWritePin(int pin, uint8_t level) {
  if (pin >= 0) {
    digitalWrite(pin, level);
  }
}

static void safeWritePwm(int pin, bool ready, uint32_t duty) {
  if (pin >= 0 && ready) {
    ledcWrite(pin, duty);
  }
}

static void driveChannelTB6612(int pwmPin, bool pwmReady, int in1Pin, int in2Pin, int signedSpeed) {
  if (signedSpeed > 255) signedSpeed = 255;
  if (signedSpeed < -255) signedSpeed = -255;

  if (signedSpeed > 0) {
    safeWritePin(in1Pin, HIGH);
    safeWritePin(in2Pin, LOW);
    safeWritePwm(pwmPin, pwmReady, (uint32_t)signedSpeed);
  } else if (signedSpeed < 0) {
    safeWritePin(in1Pin, LOW);
    safeWritePin(in2Pin, HIGH);
    safeWritePwm(pwmPin, pwmReady, (uint32_t)(-signedSpeed));
  } else {
    safeWritePin(in1Pin, LOW);
    safeWritePin(in2Pin, LOW);
    safeWritePwm(pwmPin, pwmReady, 0);
  }
}

static void applyMotorCommand(const char *dir, int speed) {
  if (!dir) {
    dir = "stop";
  }
  if (speed < 0) speed = 0;
  if (speed > 255) speed = 255;
  g_motor_speed = speed;

  strlcpy(g_motor_dir, dir, sizeof(g_motor_dir));

  if (strcmp(dir, "forward") == 0) {
    driveChannelTB6612(motorPinPwmA, g_pwm_a_ready, motorPinAin1, motorPinAin2, g_motor_speed);
    driveChannelTB6612(motorPinPwmB, g_pwm_b_ready, motorPinBin1, motorPinBin2, g_motor_speed);
  } else if (strcmp(dir, "backward") == 0) {
    driveChannelTB6612(motorPinPwmA, g_pwm_a_ready, motorPinAin1, motorPinAin2, -g_motor_speed);
    driveChannelTB6612(motorPinPwmB, g_pwm_b_ready, motorPinBin1, motorPinBin2, -g_motor_speed);
  } else if (strcmp(dir, "left") == 0) {
    driveChannelTB6612(motorPinPwmA, g_pwm_a_ready, motorPinAin1, motorPinAin2, -g_motor_speed);
    driveChannelTB6612(motorPinPwmB, g_pwm_b_ready, motorPinBin1, motorPinBin2, g_motor_speed);
  } else if (strcmp(dir, "right") == 0) {
    driveChannelTB6612(motorPinPwmA, g_pwm_a_ready, motorPinAin1, motorPinAin2, g_motor_speed);
    driveChannelTB6612(motorPinPwmB, g_pwm_b_ready, motorPinBin1, motorPinBin2, -g_motor_speed);
  } else {
    strlcpy(g_motor_dir, "stop", sizeof(g_motor_dir));
    driveChannelTB6612(motorPinPwmA, g_pwm_a_ready, motorPinAin1, motorPinAin2, 0);
    driveChannelTB6612(motorPinPwmB, g_pwm_b_ready, motorPinBin1, motorPinBin2, 0);
  }
}

void setupMotorControl() {
  const uint32_t pwmFreq = 1000;
  const uint8_t pwmResolution = 8;

  if (motorPinAin1 >= 0) {
    pinMode(motorPinAin1, OUTPUT);
    digitalWrite(motorPinAin1, LOW);
  }
  if (motorPinAin2 >= 0) {
    pinMode(motorPinAin2, OUTPUT);
    digitalWrite(motorPinAin2, LOW);
  }
  if (motorPinBin1 >= 0) {
    pinMode(motorPinBin1, OUTPUT);
    digitalWrite(motorPinBin1, LOW);
  }
  if (motorPinBin2 >= 0) {
    pinMode(motorPinBin2, OUTPUT);
    digitalWrite(motorPinBin2, LOW);
  }

  g_pwm_a_ready = (motorPinPwmA >= 0) ? ledcAttach(motorPinPwmA, pwmFreq, pwmResolution) : false;
  g_pwm_b_ready = (motorPinPwmB >= 0) ? ledcAttach(motorPinPwmB, pwmFreq, pwmResolution) : false;

  log_i("Motor PWM attach: A=%d(pin=%d), B=%d(pin=%d)", g_pwm_a_ready, motorPinPwmA, g_pwm_b_ready, motorPinPwmB);
  applyMotorCommand("stop", g_motor_speed);
}

static esp_err_t bmp_handler(httpd_req_t *req) {
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    log_e("Camera capture failed");
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }

  httpd_resp_set_type(req, "image/x-windows-bmp");
  httpd_resp_set_hdr(req, "Content-Disposition", "inline; filename=capture.bmp");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

  char ts[32];
  snprintf(ts, sizeof(ts), "%" PRIu32 ".%06" PRIu32, (uint32_t)fb->timestamp.tv_sec, (uint32_t)fb->timestamp.tv_usec);
  httpd_resp_set_hdr(req, "X-Timestamp", ts);

  uint8_t *buf = NULL;
  size_t buf_len = 0;
  bool converted = frame2bmp(fb, &buf, &buf_len);
  esp_camera_fb_return(fb);
  if (!converted || !buf) {
    free(buf);
    log_e("BMP Conversion failed");
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }

  esp_err_t res = httpd_resp_send(req, (const char *)buf, buf_len);
  free(buf);
  return res;
}

static size_t jpg_encode_stream(void *arg, size_t index, const void *data, size_t len) {
  jpg_chunking_t *j = (jpg_chunking_t *)arg;
  if (!j || !j->req) {
    return 0;
  }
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
#if defined(LED_GPIO_NUM)
  enable_led(true);
  vTaskDelay(150 / portTICK_PERIOD_MS);
  camera_fb_t *fb = esp_camera_fb_get();
  enable_led(false);
#else
  camera_fb_t *fb = esp_camera_fb_get();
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
  snprintf(ts, sizeof(ts), "%" PRIu32 ".%06" PRIu32, (uint32_t)fb->timestamp.tv_sec, (uint32_t)fb->timestamp.tv_usec);
  httpd_resp_set_hdr(req, "X-Timestamp", ts);

  esp_err_t res = ESP_OK;
  if (fb->format == PIXFORMAT_JPEG) {
    res = httpd_resp_send(req, (const char *)fb->buf, fb->len);
  } else {
    jpg_chunking_t jchunk = {req, 0};
    res = frame2jpg_cb(fb, 80, jpg_encode_stream, &jchunk) ? ESP_OK : ESP_FAIL;
    httpd_resp_send_chunk(req, NULL, 0);
  }
  esp_camera_fb_return(fb);
  return res;
}

static esp_err_t stream_handler(httpd_req_t *req) {
  camera_fb_t *fb = NULL;
  struct timeval _timestamp;
  esp_err_t res = ESP_OK;
  size_t _jpg_buf_len = 0;
  uint8_t *_jpg_buf = NULL;
  char part_buf[128];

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
        if (!jpeg_converted || !_jpg_buf) {
          free(_jpg_buf);
          _jpg_buf = NULL;
          log_e("JPEG compression failed");
          res = ESP_FAIL;
        }
      } else {
        _jpg_buf_len = fb->len;
        _jpg_buf = fb->buf;
      }
    }
    if (res == ESP_OK) {
      res = httpd_resp_send_chunk(req, _STREAM_BOUNDARY, strlen(_STREAM_BOUNDARY));
    }
    if (res == ESP_OK) {
      size_t hlen = snprintf(part_buf, sizeof(part_buf), _STREAM_PART, _jpg_buf_len, _timestamp.tv_sec, _timestamp.tv_usec);
      res = httpd_resp_send_chunk(req, part_buf, hlen);
    }
    if (res == ESP_OK && _jpg_buf) {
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
      break;
    }
    int64_t fr_end = esp_timer_get_time();
    int64_t frame_time = (fr_end - last_frame) / 1000;
    last_frame = fr_end;
#if ARDUHAL_LOG_LEVEL >= ARDUHAL_LOG_LEVEL_INFO
    uint32_t avg_frame_time = ra_filter_run(&ra_filter, (int)frame_time);
    log_i("MJPG: %" PRIu32 "B %" PRId32 "ms, AVG: %" PRIu32 "ms", (uint32_t)_jpg_buf_len, (int32_t)frame_time, avg_frame_time);
#endif
  }

#if defined(LED_GPIO_NUM)
  isStreaming = false;
  enable_led(false);
#endif

  return res;
}

static esp_err_t parse_get(httpd_req_t *req, char **obuf) {
  if (!req || !obuf) {
    return ESP_FAIL;
  }
  size_t qlen = httpd_req_get_url_query_len(req);
  if (qlen == 0) {
    httpd_resp_send_404(req);
    return ESP_FAIL;
  }
  char *buf = (char *)malloc(qlen + 1);
  if (!buf) {
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }
  if (httpd_req_get_url_query_str(req, buf, qlen + 1) == ESP_OK) {
    *obuf = buf;
    return ESP_OK;
  }
  free(buf);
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
  if (httpd_query_key_value(buf, "var", variable, sizeof(variable)) != ESP_OK ||
      httpd_query_key_value(buf, "val", value, sizeof(value)) != ESP_OK) {
    free(buf);
    httpd_resp_send_404(req);
    return ESP_FAIL;
  }
  free(buf);

  int val = atoi(value);
  sensor_t *s = esp_camera_sensor_get();
  int res = 0;

  if (!strcmp(variable, "framesize")) {
    if (s && s->pixformat == PIXFORMAT_JPEG) {
      res = s->set_framesize(s, (framesize_t)val);
    }
  } else if (!strcmp(variable, "quality") && s) {
    res = s->set_quality(s, val);
  } else if (!strcmp(variable, "contrast") && s) {
    res = s->set_contrast(s, val);
  } else if (!strcmp(variable, "brightness") && s) {
    res = s->set_brightness(s, val);
  } else if (!strcmp(variable, "saturation") && s) {
    res = s->set_saturation(s, val);
  } else if (!strcmp(variable, "gainceiling") && s) {
    res = s->set_gainceiling(s, (gainceiling_t)val);
  } else if (!strcmp(variable, "colorbar") && s) {
    res = s->set_colorbar(s, val);
  } else if (!strcmp(variable, "awb") && s) {
    res = s->set_whitebal(s, val);
  } else if (!strcmp(variable, "agc") && s) {
    res = s->set_gain_ctrl(s, val);
  } else if (!strcmp(variable, "aec") && s) {
    res = s->set_exposure_ctrl(s, val);
  } else if (!strcmp(variable, "hmirror") && s) {
    res = s->set_hmirror(s, val);
  } else if (!strcmp(variable, "vflip") && s) {
    res = s->set_vflip(s, val);
  } else if (!strcmp(variable, "awb_gain") && s) {
    res = s->set_awb_gain(s, val);
  } else if (!strcmp(variable, "agc_gain") && s) {
    res = s->set_agc_gain(s, val);
  } else if (!strcmp(variable, "aec_value") && s) {
    res = s->set_aec_value(s, val);
  } else if (!strcmp(variable, "aec2") && s) {
    res = s->set_aec2(s, val);
  } else if (!strcmp(variable, "dcw") && s) {
    res = s->set_dcw(s, val);
  } else if (!strcmp(variable, "bpc") && s) {
    res = s->set_bpc(s, val);
  } else if (!strcmp(variable, "wpc") && s) {
    res = s->set_wpc(s, val);
  } else if (!strcmp(variable, "raw_gma") && s) {
    res = s->set_raw_gma(s, val);
  } else if (!strcmp(variable, "lenc") && s) {
    res = s->set_lenc(s, val);
  } else if (!strcmp(variable, "special_effect") && s) {
    res = s->set_special_effect(s, val);
  } else if (!strcmp(variable, "wb_mode") && s) {
    res = s->set_wb_mode(s, val);
  } else if (!strcmp(variable, "ae_level") && s) {
    res = s->set_ae_level(s, val);
#if defined(LED_GPIO_NUM)
  } else if (!strcmp(variable, "led_intensity")) {
    led_duty = val;
    if (isStreaming) {
      enable_led(true);
    }
#endif
  } else {
    res = -1;
  }

  if (res < 0) {
    return httpd_resp_send_500(req);
  }
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, NULL, 0);
}

static int print_reg(char *p, char *end, sensor_t *s, uint16_t reg, uint32_t mask) {
  if (!p || !end || p >= end || !s) {
    return 0;
  }
  return snprintf(p, (size_t)(end - p), "\"0x%04x\":%d,", reg, s->get_reg(s, reg, mask));
}

static esp_err_t status_handler(httpd_req_t *req) {
  static char json_response[1024];
  sensor_t *s = esp_camera_sensor_get();
  if (!s) {
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }

  char *p = json_response;
  char *end = json_response + sizeof(json_response);
  *p++ = '{';

  if (s->id.PID == OV5640_PID || s->id.PID == OV3660_PID) {
    for (int reg = 0x3400; reg < 0x3406; reg += 2) p += print_reg(p, end, s, reg, 0xFFF);
    p += print_reg(p, end, s, 0x3406, 0xFF);
    p += print_reg(p, end, s, 0x3500, 0xFFFF0);
    p += print_reg(p, end, s, 0x3503, 0xFF);
    p += print_reg(p, end, s, 0x350a, 0x3FF);
    p += print_reg(p, end, s, 0x350c, 0xFFFF);
    for (int reg = 0x5480; reg <= 0x5490; reg++) p += print_reg(p, end, s, reg, 0xFF);
    for (int reg = 0x5380; reg <= 0x538b; reg++) p += print_reg(p, end, s, reg, 0xFF);
    for (int reg = 0x5580; reg < 0x558a; reg++) p += print_reg(p, end, s, reg, 0xFF);
    p += print_reg(p, end, s, 0x558a, 0x1FF);
  } else if (s->id.PID == OV2640_PID) {
    p += print_reg(p, end, s, 0xd3, 0xFF);
    p += print_reg(p, end, s, 0x111, 0xFF);
    p += print_reg(p, end, s, 0x132, 0xFF);
  }

  if (p < end) p += snprintf(p, (size_t)(end - p), "\"xclk\":%u,", s->xclk_freq_hz / 1000000);
  if (p < end) p += snprintf(p, (size_t)(end - p), "\"pixformat\":%u,", s->pixformat);
  if (p < end) p += snprintf(p, (size_t)(end - p), "\"framesize\":%u,", s->status.framesize);
  if (p < end) p += snprintf(p, (size_t)(end - p), "\"quality\":%u,", s->status.quality);
  if (p < end) p += snprintf(p, (size_t)(end - p), "\"brightness\":%d,", s->status.brightness);
  if (p < end) p += snprintf(p, (size_t)(end - p), "\"contrast\":%d,", s->status.contrast);
  if (p < end) p += snprintf(p, (size_t)(end - p), "\"saturation\":%d,", s->status.saturation);
  if (p < end) p += snprintf(p, (size_t)(end - p), "\"sharpness\":%d,", s->status.sharpness);
  if (p < end) p += snprintf(p, (size_t)(end - p), "\"special_effect\":%u,", s->status.special_effect);
  if (p < end) p += snprintf(p, (size_t)(end - p), "\"wb_mode\":%u,", s->status.wb_mode);
  if (p < end) p += snprintf(p, (size_t)(end - p), "\"awb\":%u,", s->status.awb);
  if (p < end) p += snprintf(p, (size_t)(end - p), "\"awb_gain\":%u,", s->status.awb_gain);
  if (p < end) p += snprintf(p, (size_t)(end - p), "\"aec\":%u,", s->status.aec);
  if (p < end) p += snprintf(p, (size_t)(end - p), "\"aec2\":%u,", s->status.aec2);
  if (p < end) p += snprintf(p, (size_t)(end - p), "\"ae_level\":%d,", s->status.ae_level);
  if (p < end) p += snprintf(p, (size_t)(end - p), "\"aec_value\":%u,", s->status.aec_value);
  if (p < end) p += snprintf(p, (size_t)(end - p), "\"agc\":%u,", s->status.agc);
  if (p < end) p += snprintf(p, (size_t)(end - p), "\"agc_gain\":%u,", s->status.agc_gain);
  if (p < end) p += snprintf(p, (size_t)(end - p), "\"gainceiling\":%u,", s->status.gainceiling);
  if (p < end) p += snprintf(p, (size_t)(end - p), "\"bpc\":%u,", s->status.bpc);
  if (p < end) p += snprintf(p, (size_t)(end - p), "\"wpc\":%u,", s->status.wpc);
  if (p < end) p += snprintf(p, (size_t)(end - p), "\"raw_gma\":%u,", s->status.raw_gma);
  if (p < end) p += snprintf(p, (size_t)(end - p), "\"lenc\":%u,", s->status.lenc);
  if (p < end) p += snprintf(p, (size_t)(end - p), "\"hmirror\":%u,", s->status.hmirror);
  if (p < end) p += snprintf(p, (size_t)(end - p), "\"vflip\":%u,", s->status.vflip);
  if (p < end) p += snprintf(p, (size_t)(end - p), "\"dcw\":%u,", s->status.dcw);
  if (p < end) p += snprintf(p, (size_t)(end - p), "\"colorbar\":%u", s->status.colorbar);
#if defined(LED_GPIO_NUM)
  if (p < end) p += snprintf(p, (size_t)(end - p), ",\"led_intensity\":%u", led_duty);
#else
  if (p < end) p += snprintf(p, (size_t)(end - p), ",\"led_intensity\":%d", -1);
#endif
  if (p < end - 1) {
    *p++ = '}';
    *p = '\0';
  } else {
    json_response[sizeof(json_response) - 1] = '\0';
  }

  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, json_response, strlen(json_response));
}

static esp_err_t xclk_handler(httpd_req_t *req) {
  char *buf = NULL;
  char _xclk[32];
  if (parse_get(req, &buf) != ESP_OK) return ESP_FAIL;
  if (httpd_query_key_value(buf, "xclk", _xclk, sizeof(_xclk)) != ESP_OK) {
    free(buf);
    httpd_resp_send_404(req);
    return ESP_FAIL;
  }
  free(buf);
  sensor_t *s = esp_camera_sensor_get();
  if (!s) return httpd_resp_send_500(req);
  if (s->set_xclk(s, LEDC_TIMER_0, atoi(_xclk))) return httpd_resp_send_500(req);
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, NULL, 0);
}

static esp_err_t reg_handler(httpd_req_t *req) {
  char *buf = NULL;
  char _reg[32], _mask[32], _val[32];
  if (parse_get(req, &buf) != ESP_OK) return ESP_FAIL;
  if (httpd_query_key_value(buf, "reg", _reg, sizeof(_reg)) != ESP_OK ||
      httpd_query_key_value(buf, "mask", _mask, sizeof(_mask)) != ESP_OK ||
      httpd_query_key_value(buf, "val", _val, sizeof(_val)) != ESP_OK) {
    free(buf);
    httpd_resp_send_404(req);
    return ESP_FAIL;
  }
  free(buf);
  sensor_t *s = esp_camera_sensor_get();
  if (!s) return httpd_resp_send_500(req);
  if (s->set_reg(s, atoi(_reg), atoi(_mask), atoi(_val))) return httpd_resp_send_500(req);
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, NULL, 0);
}

static esp_err_t greg_handler(httpd_req_t *req) {
  char *buf = NULL;
  char _reg[32], _mask[32];
  if (parse_get(req, &buf) != ESP_OK) return ESP_FAIL;
  if (httpd_query_key_value(buf, "reg", _reg, sizeof(_reg)) != ESP_OK ||
      httpd_query_key_value(buf, "mask", _mask, sizeof(_mask)) != ESP_OK) {
    free(buf);
    httpd_resp_send_404(req);
    return ESP_FAIL;
  }
  free(buf);
  sensor_t *s = esp_camera_sensor_get();
  if (!s) return httpd_resp_send_500(req);
  int res = s->get_reg(s, atoi(_reg), atoi(_mask));
  if (res < 0) return httpd_resp_send_500(req);
  char buffer[20];
  snprintf(buffer, sizeof(buffer), "%d", res);
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, buffer, strlen(buffer));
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
  if (parse_get(req, &buf) != ESP_OK) return ESP_FAIL;
  int bypass = parse_get_var(buf, "bypass", 0);
  int mul = parse_get_var(buf, "mul", 0);
  int sys = parse_get_var(buf, "sys", 0);
  int root = parse_get_var(buf, "root", 0);
  int pre = parse_get_var(buf, "pre", 0);
  int seld5 = parse_get_var(buf, "seld5", 0);
  int pclken = parse_get_var(buf, "pclken", 0);
  int pclk = parse_get_var(buf, "pclk", 0);
  free(buf);
  sensor_t *s = esp_camera_sensor_get();
  if (!s) return httpd_resp_send_500(req);
  if (s->set_pll(s, bypass, mul, sys, root, pre, seld5, pclken, pclk)) return httpd_resp_send_500(req);
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, NULL, 0);
}

static esp_err_t win_handler(httpd_req_t *req) {
  char *buf = NULL;
  if (parse_get(req, &buf) != ESP_OK) return ESP_FAIL;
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
  sensor_t *s = esp_camera_sensor_get();
  if (!s) return httpd_resp_send_500(req);
  if (s->set_res_raw(s, startX, startY, endX, endY, offsetX, offsetY, totalX, totalY, outputX, outputY, scale, binning)) {
    return httpd_resp_send_500(req);
  }
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, NULL, 0);
}

static esp_err_t camera_index_handler(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html");
  httpd_resp_set_hdr(req, "Content-Encoding", "gzip");
  sensor_t *s = esp_camera_sensor_get();
  if (!s) {
    log_e("Camera sensor not found");
    return httpd_resp_send_500(req);
  }
  if (s->id.PID == OV3660_PID) {
    return httpd_resp_send(req, (const char *)index_ov3660_html_gz, index_ov3660_html_gz_len);
  } else if (s->id.PID == OV5640_PID) {
    return httpd_resp_send(req, (const char *)index_ov5640_html_gz, index_ov5640_html_gz_len);
  } else {
    return httpd_resp_send(req, (const char *)index_ov2640_html_gz, index_ov2640_html_gz_len);
  }
}

extern int ledPin;

static esp_err_t index_handler(httpd_req_t *req) {
  static const char html[] =
    "<!DOCTYPE html><html lang=\"en\"><head>"
    "<meta charset=\"UTF-8\">"
    "<meta name=\"viewport\" content=\"width=device-width,initial-scale=1\">"
    "<title>ESP32-CAM Control</title>"
    "<style>"
    "body{margin:0;background:#181818;color:#f2f2f2;font-family:Arial,sans-serif;text-align:center}"
    ".panel{padding:12px;background:#252525;position:sticky;top:0;z-index:2}"
    "h2{font-size:18px;margin:0 0 10px}"
    "button{border:0;border-radius:8px;padding:11px 24px;margin:4px;font-size:16px;font-weight:bold;cursor:pointer}"
    ".on{background:#2eaf62;color:white}.off{background:#d94b4b;color:white}"
    ".link{display:inline-block;margin-left:10px;padding:10px 16px;border-radius:8px;background:#0284c7;color:#fff;text-decoration:none;font-size:14px;font-weight:bold}"
    "#result{font-size:14px;margin-top:6px;min-height:18px}"
    "iframe{display:block;width:100%;height:calc(100vh - 120px);border:0;background:#111}"
    "</style></head><body>"
    "<div class=\"panel\"><h2>LED Control</h2>"
    "<button class=\"on\" onclick=\"setLed('on')\">LED ON</button>"
    "<button class=\"off\" onclick=\"setLed('off')\">LED OFF</button>"
    "<a class=\"link\" href=\"/controller\">WASD Controller</a>"
    "<div id=\"result\">Ready</div></div>"
    "<iframe title=\"Camera controls\" src=\"/camera\"></iframe>"
    "<script>"
    "async function setLed(state){"
    "const out=document.getElementById('result');out.textContent='Sending...';"
    "try{const r=await fetch('/led_control?state='+state,{cache:'no-store'});"
    "if(!r.ok)throw new Error('HTTP '+r.status);"
    "out.textContent=state==='on'?'LED is ON':'LED is OFF';"
    "}catch(e){out.textContent='Failed to control LED: '+e.message;}}"
    "</script></body></html>";

  httpd_resp_set_type(req, "text/html; charset=utf-8");
  return httpd_resp_send(req, html, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t led_control_handler(httpd_req_t *req) {
  char *buf = NULL;
  char state[8];
  if (parse_get(req, &buf) != ESP_OK) return ESP_FAIL;
  if (httpd_query_key_value(buf, "state", state, sizeof(state)) != ESP_OK) {
    free(buf);
    httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing state parameter");
    return ESP_FAIL;
  }
  free(buf);

  if (ledPin >= 0) {
    if (strcmp(state, "on") == 0) {
      digitalWrite(ledPin, HIGH);
    } else if (strcmp(state, "off") == 0) {
      digitalWrite(ledPin, LOW);
    } else {
      httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "state must be on or off");
      return ESP_FAIL;
    }
  }
  httpd_resp_set_type(req, "text/plain; charset=utf-8");
  return httpd_resp_sendstr(req, "OK");
}

static esp_err_t motor_control_handler(httpd_req_t *req) {
  char *buf = NULL;
  char dir[16];
  char speedStr[16];
  if (parse_get(req, &buf) != ESP_OK) return ESP_FAIL;

  if (httpd_query_key_value(buf, "dir", dir, sizeof(dir)) != ESP_OK) {
    free(buf);
    httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing dir parameter");
    return ESP_FAIL;
  }

  int spd = g_motor_speed;
  if (httpd_query_key_value(buf, "speed", speedStr, sizeof(speedStr)) == ESP_OK) {
    spd = atoi(speedStr);
  }
  free(buf);

  if (
    strcmp(dir, "forward") != 0 &&
    strcmp(dir, "backward") != 0 &&
    strcmp(dir, "left") != 0 &&
    strcmp(dir, "right") != 0 &&
    strcmp(dir, "stop") != 0
  ) {
    httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid dir parameter");
    return ESP_FAIL;
  }

  applyMotorCommand(dir, spd);
  httpd_resp_set_type(req, "text/plain; charset=utf-8");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_sendstr(req, "OK");
}

static esp_err_t controller_handler(httpd_req_t *req) {
  static const char html[] =
    "<!DOCTYPE html><html lang=\"ja\"><head>"
    "<meta charset=\"UTF-8\">"
    "<meta name=\"viewport\" content=\"width=device-width,initial-scale=1,user-scalable=no\">"
    "<title>TB6612FNG WASD Controller</title>"
    "<style>"
    ":root{--bg:#090d14;--card:#111827;--pad:#182234;--accent:#38bdf8;--accent2:#22c55e;--danger:#ef4444;--text:#f1f5f9;--muted:#94a3b8}"
    "*{box-sizing:border-box;user-select:none;-webkit-user-select:none}"
    "body{margin:0;min-height:100vh;display:flex;align-items:center;justify-content:center;background:radial-gradient(circle at 50% 0%,#172554,var(--bg) 68%);color:var(--text);font-family:'Segoe UI',Arial,sans-serif;padding:16px}"
    ".deck{width:100%;max-width:600px;background:rgba(17,24,39,.94);border:1px solid #334155;border-radius:22px;padding:24px;box-shadow:0 24px 60px rgba(0,0,0,.65)}"
    ".top{display:flex;justify-content:space-between;align-items:center;margin-bottom:18px;gap:12px;flex-wrap:wrap}"
    ".title{font-size:18px;font-weight:800;letter-spacing:.05em;display:flex;align-items:center;gap:10px}"
    ".dot{width:10px;height:10px;border-radius:50%;background:var(--accent2);box-shadow:0 0 12px var(--accent2)}"
    ".status{font-size:13px;color:var(--accent);background:#0b1220;border:1px solid #1e3a8a;padding:6px 14px;border-radius:999px;font-weight:700;font-variant-numeric:tabular-nums}"
    ".arena{display:grid;grid-template-columns:1fr 1fr;gap:22px;align-items:center;background:var(--pad);border:1px solid #293548;border-radius:18px;padding:22px}"
    ".dpad{display:grid;grid-template-columns:repeat(3,68px);grid-template-rows:repeat(3,68px);gap:9px;justify-content:center}"
    ".key{border:1px solid #475569;border-radius:15px;background:#0f172a;color:var(--text);font-size:21px;font-weight:800;cursor:pointer;display:flex;flex-direction:column;align-items:center;justify-content:center;transition:transform .05s ease,background .1s ease,border-color .1s ease,box-shadow .1s ease}"
    ".key span{font-size:10px;color:var(--muted);margin-top:2px;letter-spacing:.08em}"
    ".key:hover{border-color:var(--accent)}"
    ".key.active{transform:scale(.95);background:linear-gradient(145deg,#0284c7,#38bdf8);color:#041019;border-color:#bae6fd;box-shadow:0 0 20px rgba(56,189,248,.5)}"
    ".key.active span{color:#041019}"
    ".stop-btn{border:1px solid #991b1b;border-radius:13px;background:#2a1014;color:#fca5a5;font-size:12px;font-weight:800;cursor:pointer;letter-spacing:.06em}"
    ".stop-btn.active{background:var(--danger);color:#fff;border-color:#f87171;box-shadow:0 0 16px rgba(239,68,68,.5)}"
    ".side{display:flex;flex-direction:column;gap:14px}"
    ".box{background:#0f172a;border:1px solid #263349;border-radius:14px;padding:13px 15px}"
    ".label{font-size:12px;color:var(--muted);margin-bottom:8px;display:flex;justify-content:space-between;font-weight:600}"
    "input[type=range]{width:100%;accent-color:var(--accent);cursor:pointer}"
    ".hint{font-size:12px;color:var(--muted);line-height:1.55}"
    ".nav{margin-top:16px;display:flex;justify-content:space-between;align-items:center;font-size:12px;color:var(--muted)}"
    ".nav a{color:var(--accent);text-decoration:none;font-weight:700}"
    "@media(max-width:540px){.arena{grid-template-columns:1fr}.dpad{grid-template-columns:repeat(3,60px);grid-template-rows:repeat(3,60px)}}"
    "</style></head><body>"
    "<div class=\"deck\">"
    "<div class=\"top\"><div class=\"title\"><span class=\"dot\"></span>TB6612FNG CONTROLLER</div><div class=\"status\" id=\"st\">DIR: STOP (200)</div></div>"
    "<div class=\"arena\">"
    "<div class=\"dpad\">"
    "<div></div>"
    "<button class=\"key\" data-dir=\"forward\" id=\"btn-w\">W<span>FWD</span></button>"
    "<div></div>"
    "<button class=\"key\" data-dir=\"left\" id=\"btn-a\">A<span>LEFT</span></button>"
    "<button class=\"stop-btn\" data-dir=\"stop\" id=\"btn-stop\">STOP</button>"
    "<button class=\"key\" data-dir=\"right\" id=\"btn-d\">D<span>RIGHT</span></button>"
    "<div></div>"
    "<button class=\"key\" data-dir=\"backward\" id=\"btn-s\">S<span>REV</span></button>"
    "<div></div>"
    "</div>"
    "<div class=\"side\">"
    "<div class=\"box\"><div class=\"label\"><span>PWM DUTY</span><span id=\"spdVal\">200 / 255</span></div>"
    "<input type=\"range\" id=\"spd\" min=\"0\" max=\"255\" value=\"200\"></div>"
    "<div class=\"box hint\"><b>WASD / キー操作</b><br>W / ↑ : 前進<br>S / ↓ : 後退<br>A / ← : 左旋回<br>D / → : 右旋回<br>Space / キー解放 : 停止</div>"
    "</div></div>"
    "<div class=\"nav\"><span>Driver: TB6612FNG (8-bit PWM)</span><a href=\"/\">← Camera / LED</a></div>"
    "</div>"
    "<script>"
    "let currentDir='stop',sending=false,queued=null;"
    "const stEl=document.getElementById('st'),spdEl=document.getElementById('spd'),spdVal=document.getElementById('spdVal');"
    "const keyMap={'w':'forward','arrowup':'forward','s':'backward','arrowdown':'backward','a':'left','arrowleft':'left','d':'right','arrowright':'right'};"
    "const btnMap={'forward':'btn-w','backward':'btn-s','left':'btn-a','right':'btn-d','stop':'btn-stop'};"
    "function setUiActive(dir){"
    "document.querySelectorAll('.key,.stop-btn').forEach(b=>b.classList.remove('active'));"
    "if(btnMap[dir])document.getElementById(btnMap[dir]).classList.add('active');"
    "stEl.textContent='DIR: '+dir.toUpperCase()+' ('+spdEl.value+')';"
    "}"
    "async function pushCmd(dir,spd){"
    "if(sending){queued={dir,spd};return;}"
    "sending=true;"
    "try{await fetch('/motor_control?dir='+encodeURIComponent(dir)+'&speed='+encodeURIComponent(spd),{cache:'no-store'});}"
    "catch(e){stEl.textContent='ERR: '+e.message;}"
    "finally{sending=false;if(queued){const next=queued;queued=null;pushCmd(next.dir,next.spd);}}"
    "}"
    "function drive(dir){"
    "if(currentDir===dir)return;"
    "currentDir=dir;setUiActive(dir);pushCmd(dir,spdEl.value);"
    "}"
    "spdEl.addEventListener('input',()=>{spdVal.textContent=spdEl.value+' / 255';setUiActive(currentDir);if(currentDir!=='stop')pushCmd(currentDir,spdEl.value);});"
    "document.querySelectorAll('[data-dir]').forEach(el=>{"
    "const d=el.dataset.dir;"
    "el.addEventListener('pointerdown',e=>{e.preventDefault();drive(d);});"
    "const release=()=>{if(d!=='stop'&&currentDir===d)drive('stop');};"
    "el.addEventListener('pointerup',release);"
    "el.addEventListener('pointerleave',release);"
    "el.addEventListener('pointercancel',release);"
    "});"
    "window.addEventListener('keydown',e=>{"
    "const k=e.key.toLowerCase();"
    "if(k===' '){e.preventDefault();drive('stop');return;}"
    "if(keyMap[k]){e.preventDefault();if(!e.repeat)drive(keyMap[k]);}"
    "});"
    "window.addEventListener('keyup',e=>{"
    "const k=e.key.toLowerCase();"
    "if(keyMap[k]){e.preventDefault();if(currentDir===keyMap[k])drive('stop');}"
    "});"
    "window.addEventListener('blur',()=>drive('stop'));"
    "</script></body></html>";

  httpd_resp_set_type(req, "text/html; charset=utf-8");
  return httpd_resp_send(req, html, HTTPD_RESP_USE_STRLEN);
}

void startCameraServer() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.stack_size = 8192;
  config.max_uri_handlers = 18;

  httpd_uri_t index_uri = {
    .uri = "/", .method = HTTP_GET, .handler = index_handler, .user_ctx = NULL
#ifdef CONFIG_HTTPD_WS_SUPPORT
    , .is_websocket = true, .handle_ws_control_frames = false, .supported_subprotocol = NULL
#endif
  };
  httpd_uri_t camera_index_uri = {
    .uri = "/camera", .method = HTTP_GET, .handler = camera_index_handler, .user_ctx = NULL
#ifdef CONFIG_HTTPD_WS_SUPPORT
    , .is_websocket = true, .handle_ws_control_frames = false, .supported_subprotocol = NULL
#endif
  };
  httpd_uri_t led_control_uri = {
    .uri = "/led_control", .method = HTTP_GET, .handler = led_control_handler, .user_ctx = NULL
#ifdef CONFIG_HTTPD_WS_SUPPORT
    , .is_websocket = true, .handle_ws_control_frames = false, .supported_subprotocol = NULL
#endif
  };
  httpd_uri_t controller_uri = {
    .uri = "/controller", .method = HTTP_GET, .handler = controller_handler, .user_ctx = NULL
#ifdef CONFIG_HTTPD_WS_SUPPORT
    , .is_websocket = true, .handle_ws_control_frames = false, .supported_subprotocol = NULL
#endif
  };
  httpd_uri_t motor_control_uri = {
    .uri = "/motor_control", .method = HTTP_GET, .handler = motor_control_handler, .user_ctx = NULL
#ifdef CONFIG_HTTPD_WS_SUPPORT
    , .is_websocket = true, .handle_ws_control_frames = false, .supported_subprotocol = NULL
#endif
  };
  httpd_uri_t status_uri = {
    .uri = "/status", .method = HTTP_GET, .handler = status_handler, .user_ctx = NULL
#ifdef CONFIG_HTTPD_WS_SUPPORT
    , .is_websocket = true, .handle_ws_control_frames = false, .supported_subprotocol = NULL
#endif
  };
  httpd_uri_t cmd_uri = {
    .uri = "/control", .method = HTTP_GET, .handler = cmd_handler, .user_ctx = NULL
#ifdef CONFIG_HTTPD_WS_SUPPORT
    , .is_websocket = true, .handle_ws_control_frames = false, .supported_subprotocol = NULL
#endif
  };
  httpd_uri_t capture_uri = {
    .uri = "/capture", .method = HTTP_GET, .handler = capture_handler, .user_ctx = NULL
#ifdef CONFIG_HTTPD_WS_SUPPORT
    , .is_websocket = true, .handle_ws_control_frames = false, .supported_subprotocol = NULL
#endif
  };
  httpd_uri_t stream_uri = {
    .uri = "/stream", .method = HTTP_GET, .handler = stream_handler, .user_ctx = NULL
#ifdef CONFIG_HTTPD_WS_SUPPORT
    , .is_websocket = true, .handle_ws_control_frames = false, .supported_subprotocol = NULL
#endif
  };
  httpd_uri_t bmp_uri = {
    .uri = "/bmp", .method = HTTP_GET, .handler = bmp_handler, .user_ctx = NULL
#ifdef CONFIG_HTTPD_WS_SUPPORT
    , .is_websocket = true, .handle_ws_control_frames = false, .supported_subprotocol = NULL
#endif
  };
  httpd_uri_t xclk_uri = {
    .uri = "/xclk", .method = HTTP_GET, .handler = xclk_handler, .user_ctx = NULL
#ifdef CONFIG_HTTPD_WS_SUPPORT
    , .is_websocket = true, .handle_ws_control_frames = false, .supported_subprotocol = NULL
#endif
  };
  httpd_uri_t reg_uri = {
    .uri = "/reg", .method = HTTP_GET, .handler = reg_handler, .user_ctx = NULL
#ifdef CONFIG_HTTPD_WS_SUPPORT
    , .is_websocket = true, .handle_ws_control_frames = false, .supported_subprotocol = NULL
#endif
  };
  httpd_uri_t greg_uri = {
    .uri = "/greg", .method = HTTP_GET, .handler = greg_handler, .user_ctx = NULL
#ifdef CONFIG_HTTPD_WS_SUPPORT
    , .is_websocket = true, .handle_ws_control_frames = false, .supported_subprotocol = NULL
#endif
  };
  httpd_uri_t pll_uri = {
    .uri = "/pll", .method = HTTP_GET, .handler = pll_handler, .user_ctx = NULL
#ifdef CONFIG_HTTPD_WS_SUPPORT
    , .is_websocket = true, .handle_ws_control_frames = false, .supported_subprotocol = NULL
#endif
  };
  httpd_uri_t win_uri = {
    .uri = "/resolution", .method = HTTP_GET, .handler = win_handler, .user_ctx = NULL
#ifdef CONFIG_HTTPD_WS_SUPPORT
    , .is_websocket = true, .handle_ws_control_frames = false, .supported_subprotocol = NULL
#endif
  };

  ra_filter_init(&ra_filter, 20);

  log_i("Starting web server on port: '%u'", config.server_port);
  if (httpd_start(&camera_httpd, &config) == ESP_OK) {
    httpd_register_uri_handler(camera_httpd, &index_uri);
    httpd_register_uri_handler(camera_httpd, &camera_index_uri);
    httpd_register_uri_handler(camera_httpd, &led_control_uri);
    httpd_register_uri_handler(camera_httpd, &controller_uri);
    httpd_register_uri_handler(camera_httpd, &motor_control_uri);
    httpd_register_uri_handler(camera_httpd, &cmd_uri);
    httpd_register_uri_handler(camera_httpd, &status_uri);
    httpd_register_uri_handler(camera_httpd, &capture_uri);
    httpd_register_uri_handler(camera_httpd, &bmp_uri);
    httpd_register_uri_handler(camera_httpd, &xclk_uri);
    httpd_register_uri_handler(camera_httpd, &reg_uri);
    httpd_register_uri_handler(camera_httpd, &greg_uri);
    httpd_register_uri_handler(camera_httpd, &pll_uri);
    httpd_register_uri_handler(camera_httpd, &win_uri);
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
  if (LED_GPIO_NUM >= 0) {
    flash_pwm_ready = ledcAttach(LED_GPIO_NUM, 5000, 8);
  }
#else
  log_i("LED flash is disabled -> LED_GPIO_NUM undefined");
#endif
}