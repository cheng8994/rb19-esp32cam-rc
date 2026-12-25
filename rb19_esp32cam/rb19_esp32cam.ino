#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <ArduinoJson.h>
#include <Update.h>
#include <Preferences.h>
#include <ESPmDNS.h>
#include "esp_camera.h"
#include "esp_http_server.h"
#include "esp_wifi.h"
#include "esp_ota_ops.h"
#include "driver/ledc.h"
#include <lwip/sockets.h>
#include "web_ui.h"

// ==========================================
// 1. 接線腳位定義 (AI-Thinker ESP32-CAM + 黑色 DRV8833)
// ==========================================
// DRV8833 後輪馬達 (OUT3/OUT4 <- IN3/IN4 <- IO15, IO14)
#define PIN_MOTOR_IN1   15
#define PIN_MOTOR_IN2   14
// DRV8833 前輪轉向馬達 (OUT1/OUT2 <- IN1/IN2 <- IO12, IO13)
#define PIN_STEER_IN1   12
#define PIN_STEER_IN2   13
// 車燈腳位
#define PIN_TAIL_LED    2   // 車尾 3mm 紅燈
#define PIN_FLOOR_LED   4   // 5V 地板燈 (透過 1kΩ + 鐵殼 2N2222A)

// AI-Thinker ESP32-CAM 標準 OV2640 腳位
#define PWDN_GPIO_NUM   32
#define RESET_GPIO_NUM  -1
#define XCLK_GPIO_NUM    0
#define SIOD_GPIO_NUM   26
#define SIOC_GPIO_NUM   27
#define Y9_GPIO_NUM     35
#define Y8_GPIO_NUM     34
#define Y7_GPIO_NUM     39
#define Y6_GPIO_NUM     36
#define Y5_GPIO_NUM     21
#define Y4_GPIO_NUM     19
#define Y3_GPIO_NUM     18
#define Y2_GPIO_NUM      5
#define VSYNC_GPIO_NUM  25
#define HREF_GPIO_NUM   23
#define PCLK_GPIO_NUM   22

// Wi-Fi 熱點設定 (手機連上後開瀏覽器輸入 192.168.4.1)
const char* AP_SSID = "RB19_FPV";
const char* AP_PASS = "12345678";

WebServer server(80);
WebSocketsServer webSocket(81);
httpd_handle_t stream_httpd = NULL;
Preferences prefs;
String staSsid = "";
String staPass = "";
bool mdnsStarted = false;
unsigned long staConnectStart = 0;
bool staGaveUp = false;

// ==========================================
// 2. 控制狀態變數
// ==========================================
int targetThrottle = 0;   // 目標油門 (-100 ~ 100)
int currentThrottle = 0;  // 實際輸出油門 (緩啟動)
int targetSteer = 0;      // 轉向 (-60 ~ 60)
int tailMode = 1;         // 0: 關, 1: 恆亮, 2: F1 4Hz 閃爍
int floorBright = 0;      // 地板燈亮度 (0 ~ 100%)
int speedLimit = 55;      // 出力上限 (30 ~ 100%，預設 55% 室內好開又省電)
int driveMode = 0;        // 0: 速度模式 (SPEED), 1: 加速度模式 (ACCEL)
float accelSpeed = 0.0f;  // 加速度模式累計速度
int brakeForce = 0;       // 線性煞車力道 (0 ~ 100%)
bool isBraking = false;
bool cameraReady = false;
volatile bool otaInProgress = false;

unsigned long lastRampTime = 0;
unsigned long lastBlinkTime = 0;
unsigned long lastPacketTime = 0;
unsigned long lastBattTime = 0;
bool blinkState = false;
int lastTailPwm = -1;
int lastFloorPwm = -1;

// 可透過 http://rb19.local/tune 即時調整並永久記憶於 NVS 的進階參數
int cfgMinRearPwm   = 95;   // 後輪起步最低 PWM (60 ~ 180)
int cfgMinSteerPwm  = 185;  // 前輪起步最低 PWM (100 ~ 230)
int cfgMaxSteerPwm  = 245;  // 前輪最大轉向 PWM (140 ~ 256)
int cfgSpdStep      = 8;    // 速度模式爬升斜率 (2 ~ 20 / 15ms)
int cfgAccGainX10   = 45;   // 加速度模式靈敏度 x10 (15 ~ 80 => 1.5 ~ 8.0)
int cfgTailIdlePwm  = 140;  // 車尾雨燈恆亮亮度 (40 ~ 255)
int cfgTxPowerLevel = 1;    // 0: 8.5dBm, 1: 11dBm, 2: 15dBm, 3: 19.5dBm
int cfgCpuLowPower  = 1;    // 1: 無鏡頭時降頻 80MHz 省電, 0: 維持 240MHz

wifi_power_t getWifiTxPowerEnum(int lvl) {
  switch (lvl) {
    case 0: return WIFI_POWER_8_5dBm;
    case 2: return WIFI_POWER_15dBm;
    case 3: return WIFI_POWER_19_5dBm;
    default: return WIFI_POWER_11dBm;
  }
}

void loadTuneConfig() {
  Preferences tp;
  tp.begin("rb19tune", true);
  cfgMinRearPwm   = constrain(tp.getInt("mr", 95),   60, 180);
  cfgMinSteerPwm  = constrain(tp.getInt("ms", 185), 100, 230);
  cfgMaxSteerPwm  = constrain(tp.getInt("xs", 245), 140, 256);
  if (cfgMinSteerPwm > cfgMaxSteerPwm) cfgMinSteerPwm = cfgMaxSteerPwm;
  cfgSpdStep      = constrain(tp.getInt("ss", 8),     2,  20);
  cfgAccGainX10   = constrain(tp.getInt("ag", 45),   15,  80);
  cfgTailIdlePwm  = constrain(tp.getInt("tl", 140),  40, 255);
  cfgTxPowerLevel = constrain(tp.getInt("tx", 1),     0,   3);
  cfgCpuLowPower  = tp.getInt("cp", 1) ? 1 : 0;
  tp.end();
}

// ==========================================
// 3. 馬達與線性漸進電子煞車 (DRV8833 Fast Decay 4kHz 高扭力)
// ==========================================
void applyMotorOutput(int throttle, int brakePct) {
  if (brakePct > 0) {
    int brkPwm = map(constrain(brakePct, 0, 100), 0, 100, 0, 256);
    ledcWrite(PIN_MOTOR_IN1, brkPwm);
    ledcWrite(PIN_MOTOR_IN2, brkPwm);
    return;
  }

  int mag = constrain(abs(throttle), 0, 100);
  if (mag == 0) {
    // 斷電慣性滑行 (Coast)
    ledcWrite(PIN_MOTOR_IN1, 0);
    ledcWrite(PIN_MOTOR_IN2, 0);
    return;
  }

  // 指數平滑曲線 (Exponential Curve)：起點由 /tune 即時調整
  float norm = mag / 100.0f;
  float curved = norm * norm * 0.6f + norm * 0.4f;
  int pwmVal = (mag >= 95) ? 256 : (int)(cfgMinRearPwm + curved * (256.0f - cfgMinRearPwm));
  if (throttle > 0) {
    ledcWrite(PIN_MOTOR_IN1, pwmVal);
    ledcWrite(PIN_MOTOR_IN2, 0);
  } else {
    ledcWrite(PIN_MOTOR_IN1, 0);
    ledcWrite(PIN_MOTOR_IN2, pwmVal);
  }
}

void applySteerOutput(int steer) {
  int safeSteer = constrain(steer, -60, 60);
  int mag = abs(safeSteer);
  if (mag == 0) {
    ledcWrite(PIN_STEER_IN1, 0);
    ledcWrite(PIN_STEER_IN2, 0);
    return;
  }

  // 前輪轉向區間由 /tune 即時調整 (20kHz 靜音 Fast Decay)
  int pwmVal = map(mag, 1, 60, cfgMinSteerPwm, cfgMaxSteerPwm);
  if (safeSteer > 0) {
    ledcWrite(PIN_STEER_IN1, pwmVal);
    ledcWrite(PIN_STEER_IN2, 0);
  } else {
    ledcWrite(PIN_STEER_IN1, 0);
    ledcWrite(PIN_STEER_IN2, pwmVal);
  }
}

// ==========================================
// 4. WebSocket 接收手機 / PS5 搖桿指令
// ==========================================
void onWebSocketEvent(uint8_t num, WStype_t type, uint8_t * payload, size_t length) {
  if (type == WStype_TEXT) {
    int newThrottle = 0, newBrake = 0, newSteer = 0;
    int newTail = 1, newFloor = 0, newLimit = 55, newMode = 0;

    // 優先使用極簡 CSV 封包 (th,brk,st,tail,floor,limit,mode)，零配置解析快 10 倍；同時相容舊 JSON
    if (length > 0 && payload[0] != '{') {
      char buf[64];
      size_t n = min(length, sizeof(buf) - 1);
      memcpy(buf, payload, n);
      buf[n] = '\0';
      if (sscanf(buf, "%d,%d,%d,%d,%d,%d,%d",
                 &newThrottle, &newBrake, &newSteer, &newTail, &newFloor, &newLimit, &newMode) < 3) {
        return;
      }
    } else {
      JsonDocument doc;
      if (deserializeJson(doc, payload, length)) return;
      newThrottle = doc["throttle"] | 0;
      newBrake    = doc["brake"] | 0;
      newSteer    = doc["steer"] | 0;
      newTail     = doc["tailMode"] | 1;
      newFloor    = doc["floorBright"] | 0;
      newLimit    = doc["speedLimit"] | 55;
      newMode     = doc["driveMode"] | 0;
    }

    targetSteer = constrain(newSteer, -60, 60);
    tailMode    = newTail;
    floorBright = newFloor;
    speedLimit  = constrain(newLimit, 30, 100);
    driveMode   = newMode ? 1 : 0;
    lastPacketTime = millis();

    if (newBrake > 2) {
      isBraking = true;
      brakeForce = constrain(newBrake, 0, 100);
      targetThrottle = 0;
    } else {
      isBraking = false;
      brakeForce = 0;
      targetThrottle = constrain(newThrottle, -100, 100);
    }
  }
}

// ==========================================
// 5. OV2640 鏡頭初始化 ＋ Core 0 獨立影像串流執行緒 (Port 82)
// ==========================================
void initCamera() {
  Serial.printf("PSRAM: %s | FreePSRAM: %u | FreeHeap: %u | MaxDMA: %u\n",
    psramFound() ? "YES" : "NO",
    ESP.getFreePsram(),
    ESP.getFreeHeap(),
    heap_caps_get_largest_free_block(MALLOC_CAP_DMA));

  camera_config_t config;
  memset(&config, 0, sizeof(config));
  // 鏡頭獨立使用最後一組 LEDC Timer 3 / Channel 7，完全與馬達/車燈 PWM (Timer 0, Ch 0~5) 隔離！
  config.ledc_channel = LEDC_CHANNEL_7;
  config.ledc_timer = LEDC_TIMER_3;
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
  config.pixel_format = PIXFORMAT_JPEG;

  if (psramFound() && ESP.getFreePsram() > 300000) {
    config.frame_size = FRAMESIZE_VGA; // 初始化先配足 VGA 緩衝區，以便執行中自由切換 CIF/HVGA/VGA
    config.jpeg_quality = 14;
    config.fb_count = 2;               // 雙緩衝（佇列深度=1），比 3 緩衝少 1~2 幀管線延遲
    config.fb_location = CAMERA_FB_IN_PSRAM;
    config.grab_mode = CAMERA_GRAB_LATEST;
  } else {
    config.frame_size = FRAMESIZE_QVGA;
    config.jpeg_quality = 14;
    config.fb_count = 1;
    config.fb_location = CAMERA_FB_IN_DRAM;
    config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
  }

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init 1st try failed (0x%x), retrying QVGA...\n", err);
    config.frame_size = FRAMESIZE_QVGA;
    config.jpeg_quality = 14;
    config.fb_count = 1;
    config.fb_location = CAMERA_FB_IN_DRAM;
    config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
    err = esp_camera_init(&config);
  }

  cameraReady = (err == ESP_OK);
  if (cameraReady) {
    // 優化 OV2640 影像品質（色彩、對比、鏡頭暗角校正、去壞點、維持室內高 FPS）
    sensor_t *s = esp_camera_sensor_get();
    if (s) {
      if (psramFound() && ESP.getFreePsram() > 300000) {
        s->set_framesize(s, FRAMESIZE_HVGA); // 預設 480x320：貼合手機 16:10 小窗、單幀僅 ~10KB、超低延遲
        s->set_quality(s, 14);
      }
      s->set_brightness(s, 0);
      s->set_contrast(s, 1);
      s->set_saturation(s, 1);
      s->set_whitebal(s, 1);
      s->set_awb_gain(s, 1);
      s->set_wb_mode(s, 0);
      s->set_exposure_ctrl(s, 1);
      s->set_aec2(s, 0);                       // 關閉夜間降幀補光，避免室內 FPS 腰斬
      s->set_ae_level(s, 1);                   // 微微提亮曝光而不泛白
      s->set_gain_ctrl(s, 1);
      s->set_agc_gain(s, 0);
      s->set_gainceiling(s, GAINCEILING_16X);  // 室內光線下允許適度拉高感光，維持流暢 FPS
      s->set_bpc(s, 1);
      s->set_wpc(s, 1);
      s->set_raw_gma(s, 1);
      s->set_lenc(s, 1);
      s->set_dcw(s, 1);
    }
  }
  Serial.printf("Camera init: %s (0x%x)\n", cameraReady ? "OK" : "FAILED", err);
}

// 超低延遲單幀拉取端點 (/jpg)：搭配瀏覽器 HTTP Keep-Alive 逐幀拉取，徹底根除 TCP 舊幀堆積延遲
static int lastJpgSock = -1;
static uint32_t jpgFrames = 0;
static uint32_t jpgBytes = 0;
static unsigned long jpgTimer = 0;

static esp_err_t jpg_handler(httpd_req_t *req) {
  if (otaInProgress) {
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "OTA Updating");
    return ESP_FAIL;
  }
  int sockfd = httpd_req_to_sockfd(req);
  if (sockfd >= 0 && sockfd != lastJpgSock) {
    int nodelay = 1;
    setsockopt(sockfd, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));
    lastJpgSock = sockfd;
  }

  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }

  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store, no-cache, must-revalidate");
  httpd_resp_set_hdr(req, "Connection", "keep-alive");
  httpd_resp_set_type(req, "image/jpeg");

  esp_err_t res = httpd_resp_send(req, (const char *)fb->buf, fb->len);
  size_t flen = fb->len;
  esp_camera_fb_return(fb);

  if (res == ESP_OK) {
    unsigned long now = millis();
    if (jpgTimer == 0) jpgTimer = now;
    jpgFrames++;
    jpgBytes += flen;
    if (now - jpgTimer >= 5000) {
      float fps = jpgFrames * 1000.0f / (now - jpgTimer);
      Serial.printf("Pull-JPG: %.1f FPS | Avg %u KB/frame\n", fps, (jpgBytes / jpgFrames) / 1024);
      jpgFrames = 0;
      jpgBytes = 0;
      jpgTimer = now;
    }
  }
  return res;
}

// 即時切換鏡頭畫質/解析度/180度翻轉 (/cam?mode=fast|bal|hd&flip=0|1)，跟 /jpg 同在 Core 0 排隊零衝突
static esp_err_t cam_ctrl_handler(httpd_req_t *req) {
  char query[96] = {0};
  char val[16] = {0};
  sensor_t *s = esp_camera_sensor_get();

  if (s && httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
    if (httpd_query_key_value(query, "mode", val, sizeof(val)) == ESP_OK) {
      if (strcmp(val, "fast") == 0) {
        s->set_framesize(s, FRAMESIZE_CIF);  // 400x296：OV2640 高速感測模式，最低延遲最高 FPS
        s->set_quality(s, 12);
      } else if (strcmp(val, "hd") == 0) {
        s->set_framesize(s, FRAMESIZE_VGA);  // 640x480：最高清晰度
        s->set_quality(s, 12);
      } else {
        s->set_framesize(s, FRAMESIZE_HVGA); // 480x320：平衡畫質與低延遲
        s->set_quality(s, 14);
      }
    }
    if (httpd_query_key_value(query, "flip", val, sizeof(val)) == ESP_OK) {
      int fl = (val[0] == '1') ? 1 : 0;
      s->set_vflip(s, fl);
      s->set_hmirror(s, fl);
    }
  }

  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, "{\"ok\":1}", 8);
}

// 保留傳統 MJPEG 串流端點 (/stream) 供電腦瀏覽器直開相容使用
static esp_err_t stream_handler(httpd_req_t *req) {
  camera_fb_t *fb = NULL;
  esp_err_t res = ESP_OK;
  char part_buf[128];

  // 關閉 Nagle 演算法，消除每幀 TCP 緩衝延遲
  int sockfd = httpd_req_to_sockfd(req);
  if (sockfd >= 0) {
    int nodelay = 1;
    setsockopt(sockfd, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));
  }

  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  res = httpd_resp_set_type(req, "multipart/x-mixed-replace;boundary=frame");
  if (res != ESP_OK) return res;

  uint32_t frameCount = 0;
  uint32_t bytesSum = 0;
  unsigned long fpsTimer = millis();

  while (true) {
    if (otaInProgress) break;
    fb = esp_camera_fb_get();
    if (!fb) {
      vTaskDelay(1);
      continue;
    }

    int hlen = snprintf(part_buf, sizeof(part_buf),
      "\r\n--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",
      (unsigned int)fb->len);

    res = httpd_resp_send_chunk(req, part_buf, hlen);
    if (res == ESP_OK) {
      res = httpd_resp_send_chunk(req, (const char *)fb->buf, fb->len);
    }
    bytesSum += fb->len;
    frameCount++;
    esp_camera_fb_return(fb);
    if (res != ESP_OK) break;

    unsigned long now = millis();
    if (now - fpsTimer >= 5000) {
      float fps = frameCount * 1000.0f / (now - fpsTimer);
      Serial.printf("Stream: %.1f FPS | Avg %u KB/frame\n", fps, (bytesSum / frameCount) / 1024);
      frameCount = 0;
      bytesSum = 0;
      fpsTimer = now;
    }
  }
  return res;
}

void startStreamServer() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.server_port = 82;
  config.ctrl_port = 32769;
  config.core_id = 0;           // 綁在 Core 0 跑影像，不干擾 Core 1 馬達控制
  config.task_priority = 5;
  config.stack_size = 8192;
  config.lru_purge_enable = true; // 手機重連時自動清理舊斷線連線
  config.keep_alive_enable = true;
  config.send_wait_timeout = 3;
  config.recv_wait_timeout = 3;

  httpd_uri_t jpg_uri = {
    .uri       = "/jpg",
    .method    = HTTP_GET,
    .handler   = jpg_handler,
    .user_ctx  = NULL
  };

  httpd_uri_t cam_uri = {
    .uri       = "/cam",
    .method    = HTTP_GET,
    .handler   = cam_ctrl_handler,
    .user_ctx  = NULL
  };

  httpd_uri_t stream_uri = {
    .uri       = "/stream",
    .method    = HTTP_GET,
    .handler   = stream_handler,
    .user_ctx  = NULL
  };

  if (httpd_start(&stream_httpd, &config) == ESP_OK) {
    httpd_register_uri_handler(stream_httpd, &jpg_uri);
    httpd_register_uri_handler(stream_httpd, &cam_uri);
    httpd_register_uri_handler(stream_httpd, &stream_uri);
    Serial.println("Low-latency camera server started on port 82 (/jpg, /cam, /stream)");
  }
}

// ==========================================
// 5.5 Wi-Fi 網頁無線更新 (OTA: http://192.168.4.1/update)
// ==========================================
void stopAllMotorsForOta() {
  targetThrottle = 0;
  currentThrottle = 0;
  targetSteer = 0;
  isBraking = false;
  brakeForce = 0;
  applyMotorOutput(0, 0);
  applySteerOutput(0);
}

const char OTA_PAGE_TMPL[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="zh-TW"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>RB19 無線韌體更新 (OTA)</title>
<style>
  body{margin:0;min-height:100vh;display:flex;align-items:center;justify-content:center;background:#0a0b0e;color:#fafafa;font-family:-apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif;padding:20px;box-sizing:border-box}
  .card{width:100%;max-width:420px;background:#12141a;border:1px solid rgba(255,255,255,.12);border-radius:18px;padding:24px;box-shadow:0 20px 50px rgba(0,0,0,.6)}
  h1{margin:0 0 6px;font-size:18px;letter-spacing:.08em;display:flex;align-items:center;gap:8px}
  h1::before{content:"";width:4px;height:18px;border-radius:2px;background:#e11d48}
  .meta{font-family:ui-monospace,Consolas,monospace;font-size:12px;color:#8e95a5;margin-bottom:18px}
  .box{border:1.5px dashed rgba(255,255,255,.22);border-radius:12px;padding:18px;text-align:center;margin-bottom:14px;background:#0d0f14}
  input[type=file]{width:100%;color:#cbd5e1;font-size:13px}
  button{width:100%;height:46px;border:none;border-radius:12px;background:#e11d48;color:#fff;font-size:15px;font-weight:700;cursor:pointer}
  button:disabled{opacity:.45;cursor:not-allowed}
  .bar-bg{height:10px;border-radius:999px;background:#1e222e;overflow:hidden;margin:14px 0 8px}
  .bar{height:100%;width:0%;background:linear-gradient(90deg,#e11d48,#f59e0b);transition:width .1s}
  #st{font-size:13px;color:#cbd5e1;min-height:20px;text-align:center}
  .back{display:block;margin-top:16px;text-align:center;color:#8e95a5;text-decoration:none;font-size:13px}
</style></head><body><div class="card">
  <h1>RB19 無線韌體更新</h1>
  <div class="meta">目前槽位: %SLOT% ｜ 編譯: %BUILD%<br>熱點: RB19_FPV (192.168.4.1)<br>家用 Wi-Fi: %STA_INFO%</div>
  <div class="box"><input type="file" id="f" accept=".bin"></div>
  <button id="btn" onclick="go()">開始無線燒錄 (.bin)</button>
  <div class="bar-bg"><div class="bar" id="bar"></div></div>
  <div id="st">請選擇編譯好的 .bin 韌體檔（更新過程請勿斷電）</div>
  <hr style="border:none;border-top:1px solid rgba(255,255,255,.1);margin:18px 0">
  <form method="POST" action="/wifi" style="display:flex;flex-direction:column;gap:8px">
    <div style="font-size:13px;font-weight:700;color:#e2e8f0">連到家用 Wi-Fi（2.4GHz，雙模式不影響熱點）</div>
    <input name="ssid" placeholder="Wi-Fi 名稱 (SSID)" value="%STA_SSID%" style="height:38px;border-radius:10px;border:1px solid rgba(255,255,255,.18);background:#0d0f14;color:#fafafa;padding:0 10px;font-size:13px">
    <input name="pass" type="password" placeholder="Wi-Fi 密碼" style="height:38px;border-radius:10px;border:1px solid rgba(255,255,255,.18);background:#0d0f14;color:#fafafa;padding:0 10px;font-size:13px">
    <div style="display:flex;gap:8px">
      <button type="submit" style="background:#2563eb;height:40px;font-size:13px;flex:1">儲存並連線</button>
      <a href="/wifi?clear=1" style="display:flex;align-items:center;justify-content:center;padding:0 12px;height:40px;border-radius:12px;border:1px solid rgba(255,255,255,.18);color:#94a3b8;text-decoration:none;font-size:12px">清除</a>
    </div>
  </form>
  <a class="back" href="/tune" style="color:#60a5fa">⚙ 進階調校參數 (/tune)</a>
  <a class="back" href="/">← 返回 RB19 遙控器</a>
</div><script>
function go(){
  var fi=document.getElementById('f'),st=document.getElementById('st'),btn=document.getElementById('btn'),bar=document.getElementById('bar');
  if(!fi.files.length){st.textContent='請先選擇 .bin 檔案';return;}
  var file=fi.files[0];
  if(!file.name.toLowerCase().endsWith('.bin')){st.textContent='檔案副檔名必須是 .bin！';return;}
  btn.disabled=true;bar.style.width='0%';st.textContent='上傳燒錄中 0%（馬達已自動鎖停，請勿斷電）...';
  var fd=new FormData();fd.append('update',file,file.name);
  var xhr=new XMLHttpRequest();
  xhr.open('POST','/update',true);
  xhr.upload.onprogress=function(e){if(e.lengthComputable){var p=Math.round(e.loaded/e.total*100);bar.style.width=p+'%';st.textContent='上傳燒錄中 '+p+'%（請勿斷電）...';}};
  xhr.onload=function(){
    if(xhr.status===200){bar.style.width='100%';st.textContent='更新成功！車子自動重開機中，5 秒後跳回遙控器...';setTimeout(function(){location.href='/';},5000);}
    else{btn.disabled=false;st.textContent='更新失敗：'+xhr.responseText;}
  };
  xhr.onerror=function(){btn.disabled=false;st.textContent='連線中斷，請確認 Wi-Fi 仍連在 RB19_FPV';};
  xhr.send(fd);
}
</script></body></html>)rawliteral";

// ==========================================
// 6. 初始化與主迴圈 (Core 1 專職遙控與馬達，永不卡頓)
// ==========================================
void setup() {
  // 0. 開機第 1 時間立刻把所有馬達與燈腳拉低，搶在鏡頭初始化前鎖死 DRV8833（防 IO14/IO15 上拉偷轉發燙）
  pinMode(PIN_MOTOR_IN1, OUTPUT); digitalWrite(PIN_MOTOR_IN1, LOW);
  pinMode(PIN_MOTOR_IN2, OUTPUT); digitalWrite(PIN_MOTOR_IN2, LOW);
  pinMode(PIN_STEER_IN1, OUTPUT); digitalWrite(PIN_STEER_IN1, LOW);
  pinMode(PIN_STEER_IN2, OUTPUT); digitalWrite(PIN_STEER_IN2, LOW);
  pinMode(PIN_TAIL_LED,  OUTPUT); digitalWrite(PIN_TAIL_LED,  LOW);
  pinMode(PIN_FLOOR_LED, OUTPUT); digitalWrite(PIN_FLOOR_LED, LOW); // 確保內建閃光燈開機全滅

  Serial.begin(115200);
  Serial.println("\n=== RB19 ESP32-CAM Booting ===");
  loadTuneConfig();
  const esp_partition_t *running = esp_ota_get_running_partition();
  if (running) {
    Serial.printf("OTA Ready -> Slot: %s (Max %lu B) | Build: %s %s\n",
      running->label, (unsigned long)running->size, __DATE__, __TIME__);
  }

  // 1. 初始化鏡頭（獨立使用 LEDC Timer 3 / Channel 7，20MHz XCLK）
  btStop(); // 徹底關閉藍牙射頻省電
  initCamera();
  if (!cameraReady) {
    // 沒插鏡頭時：暫停 20MHz XCLK 時脈消除雜訊；若開啟省電模式則降頻至 80MHz
    ledc_timer_pause(LEDC_LOW_SPEED_MODE, LEDC_TIMER_3);
    pinMode(XCLK_GPIO_NUM, INPUT);
    if (cfgCpuLowPower) {
      setCpuFrequencyMhz(80);
    }
    Serial.printf("No-Cam mode -> CPU: %luMHz | XCLK: OFF | BT: OFF\n", (unsigned long)getCpuFrequencyMhz());
  }

  // 2. 明確綁定獨立 LEDC Timer，完全與鏡頭 XCLK (LS Timer 3 / Ch 7, 20MHz) 隔離！
  //    前後輪 Ch 0~3 -> 共用 Timer 0 (20kHz 超音波靜音，徹底消除馬達尖叫嗡嗡聲)
  //    車燈 Ch 4~5 -> Timer 1 (1kHz)
  ledcAttachChannel(PIN_MOTOR_IN1, 20000, 8, 0);
  ledcAttachChannel(PIN_MOTOR_IN2, 20000, 8, 1);
  ledcAttachChannel(PIN_STEER_IN1, 20000, 8, 2);
  ledcAttachChannel(PIN_STEER_IN2, 20000, 8, 3);
  ledcAttachChannel(PIN_TAIL_LED,   1000, 8, 4);
  ledcAttachChannel(PIN_FLOOR_LED,  1000, 8, 5);
  ledcWrite(PIN_FLOOR_LED, 0);
  ledcWrite(PIN_TAIL_LED, 0);
  applyMotorOutput(0, 0);
  applySteerOutput(0);

  // 3. 開機即時驗證鏡頭 20MHz XCLK 與硬體實際取幀 FPS
  Serial.printf("LEDC check -> Cam HS_T3: %lu Hz | Cam LS_T3: %lu Hz | PWM HS_T0: %lu Hz\n",
    (unsigned long)ledc_get_freq(LEDC_HIGH_SPEED_MODE, LEDC_TIMER_3),
    (unsigned long)ledc_get_freq(LEDC_LOW_SPEED_MODE, LEDC_TIMER_3),
    (unsigned long)ledc_get_freq(LEDC_HIGH_SPEED_MODE, LEDC_TIMER_0));
  if (cameraReady) {
    // 先丟棄 1 幀暖機，再連抓 6 幀量測真實硬體 FPS
    camera_fb_t *warm = esp_camera_fb_get();
    if (warm) esp_camera_fb_return(warm);
    unsigned long t0 = millis();
    int okCnt = 0;
    size_t sumB = 0;
    for (int i = 0; i < 6; i++) {
      camera_fb_t *f = esp_camera_fb_get();
      if (f) { sumB += f->len; okCnt++; esp_camera_fb_return(f); }
    }
    unsigned long dt = millis() - t0;
    if (okCnt > 0 && dt > 0) {
      Serial.printf("Cam Bench: %d frames in %lu ms (%.1f FPS) | Avg %u KB\n",
        okCnt, dt, okCnt * 1000.0f / dt, (unsigned int)(sumB / okCnt / 1024));
    }
  }

  // 開啟 AP+STA 雙模式（保留 RB19_FPV 熱點絕不失聯；若已設定家用 2.4GHz Wi-Fi 會自動背景連線）
  prefs.begin("rb19wifi", true);
  staSsid = prefs.getString("ssid", "");
  staPass = prefs.getString("pass", "");
  prefs.end();

  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID, AP_PASS, 6, 0, 2);
  esp_wifi_set_bandwidth(WIFI_IF_AP, WIFI_BW20);
  esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW20);
  WiFi.setSleep(false);
  esp_wifi_set_ps(WIFI_PS_NONE);
  WiFi.setTxPower(getWifiTxPowerEnum(cfgTxPowerLevel));
  Serial.print("Wi-Fi AP: ");
  Serial.print(AP_SSID);
  Serial.print(" | IP: ");
  Serial.println(WiFi.softAPIP());

  if (staSsid.length() > 0) {
    staConnectStart = millis();
    WiFi.setAutoReconnect(false); // 避免在戶外找不到家用 Wi-Fi 時無限掃描拖垮 RB19_FPV 熱點
    WiFi.begin(staSsid.c_str(), staPass.c_str());
    Serial.printf("Connecting to Home Wi-Fi: %s (10s timeout)...\n", staSsid.c_str());
  }

  // 啟動網頁伺服器 (直接回傳 gzip 壓縮版完整遙控器 UI ＋ /update Wi-Fi OTA)
  server.on("/", HTTP_GET, []() {
    server.sendHeader("Content-Encoding", "gzip");
    server.send_P(200, "text/html; charset=utf-8", (const char*)INDEX_HTML_GZ, INDEX_HTML_GZ_LEN);
  });

  server.on("/tune", HTTP_GET, []() {
    String h = F("<!DOCTYPE html><html lang='zh-TW'><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>"
      "<title>RB19 進階調校</title><style>"
      "body{margin:0;background:#0a0b0e;color:#fafafa;font-family:-apple-system,BlinkMacSystemFont,sans-serif;padding:18px;box-sizing:border-box}"
      ".card{max-width:440px;margin:0 auto;background:#12141a;border:1px solid rgba(255,255,255,.12);border-radius:18px;padding:20px}"
      "h1{margin:0 0 4px;font-size:18px;display:flex;align-items:center;gap:8px}h1::before{content:'';width:4px;height:18px;border-radius:2px;background:#e11d48}"
      ".sub{font-size:12px;color:#8e95a5;margin-bottom:16px}"
      ".row{margin-bottom:14px}.lbl{display:flex;justify-content:space-between;font-size:13px;margin-bottom:6px;color:#e2e8f0}"
      ".lbl b{font-family:ui-monospace,monospace;color:#f59e0b}input[type=range]{width:100%;height:28px;accent-color:#e11d48}"
      "select{width:100%;height:38px;border-radius:10px;border:1px solid rgba(255,255,255,.18);background:#0d0f14;color:#fafafa;padding:0 10px;font-size:13px}"
      ".btns{display:flex;gap:8px;margin-top:16px}button{flex:1;height:44px;border:none;border-radius:12px;background:#e11d48;color:#fff;font-size:14px;font-weight:700;cursor:pointer}"
      "a.btn{display:flex;align-items:center;justify-content:center;padding:0 14px;height:44px;border-radius:12px;border:1px solid rgba(255,255,255,.18);color:#94a3b8;text-decoration:none;font-size:13px}"
      ".links{display:flex;justify-content:space-between;margin-top:14px;font-size:13px}.links a{color:#8e95a5;text-decoration:none}"
      "</style></head><body><div class='card'><h1>RB19 進階參數調校</h1>"
      "<div class='sub'>儲存於 ESP32 永久記憶（免重編譯，斷電與 OTA 不遺失）｜ 目前 CPU: ");
    h += String(getCpuFrequencyMhz());
    h += F(" MHz</div><form method='POST' action='/tune'>");
    auto addSlider = [&](const char* name, const char* label, int val, int mn, int mx) {
      h += "<div class='row'><div class='lbl'><span>"; h += label; h += "</span><b id='v_"; h += name; h += "'>";
      h += String(val); h += "</b></div><input type='range' name='"; h += name; h += "' min='"; h += String(mn);
      h += "' max='"; h += String(mx); h += "' value='"; h += String(val);
      h += "' oninput=\"document.getElementById('v_"; h += name; h += "').textContent=this.value\"></div>";
    };
    addSlider("mr", "後輪起步最低 PWM（越大越易啟動）", cfgMinRearPwm, 60, 180);
    addSlider("ms", "前輪起步最低 PWM", cfgMinSteerPwm, 100, 230);
    addSlider("xs", "前輪最大轉向 PWM（256=滿血）", cfgMaxSteerPwm, 140, 256);
    addSlider("ss", "速度模式爬升斜率（越大越跟手）", cfgSpdStep, 2, 20);
    addSlider("ag", "加速模式靈敏度 ×10（45 = 4.5）", cfgAccGainX10, 15, 80);
    addSlider("tl", "車尾雨燈恆亮亮度（煞車固定 255）", cfgTailIdlePwm, 40, 255);
    h += F("<div class='row'><div class='lbl'><span>Wi-Fi 發射功率（越低越省電）</span></div><select name='tx'>");
    const char* txNames[4] = {"8.5 dBm（極省電，外接天線近距）", "11 dBm（推薦，省電穩定）", "15 dBm（中強）", "19.5 dBm（滿血最遠）"};
    for (int i = 0; i < 4; i++) {
      h += "<option value='"; h += String(i); h += "'"; if (i == cfgTxPowerLevel) h += " selected";
      h += ">"; h += txNames[i]; h += "</option>";
    }
    h += F("</select></div><div class='row'><div class='lbl'><span>無鏡頭 CPU 省電頻率（重啟生效）</span></div><select name='cp'>");
    h += String("<option value='1'") + (cfgCpuLowPower ? " selected" : "") + ">80 MHz（最省電推薦）</option>";
    h += String("<option value='0'") + (!cfgCpuLowPower ? " selected" : "") + ">240 MHz（全速）</option></select></div>";
    h += F("<div class='btns'><button type='submit'>儲存並即時套用</button><a class='btn' href='/tune?reset=1'>恢復預設</a></div>"
      "</form><div class='links'><a href='/'>← 遙控器</a><a href='/update'>韌體更新 / Wi-Fi →</a></div></div></body></html>");
    if (server.hasArg("reset")) {
      Preferences tp; tp.begin("rb19tune", false); tp.clear(); tp.end();
      loadTuneConfig();
      WiFi.setTxPower(getWifiTxPowerEnum(cfgTxPowerLevel));
      server.sendHeader("Location", "/tune"); server.send(302, "text/plain", "");
      return;
    }
    server.send(200, "text/html; charset=utf-8", h);
  });

  server.on("/tune", HTTP_POST, []() {
    int oldCpu = cfgCpuLowPower;
    if (server.hasArg("mr")) cfgMinRearPwm   = constrain(server.arg("mr").toInt(),  60, 180);
    if (server.hasArg("ms")) cfgMinSteerPwm  = constrain(server.arg("ms").toInt(), 100, 230);
    if (server.hasArg("xs")) cfgMaxSteerPwm  = constrain(server.arg("xs").toInt(), 140, 256);
    if (cfgMinSteerPwm > cfgMaxSteerPwm) cfgMinSteerPwm = cfgMaxSteerPwm;
    if (server.hasArg("ss")) cfgSpdStep      = constrain(server.arg("ss").toInt(),   2,  20);
    if (server.hasArg("ag")) cfgAccGainX10   = constrain(server.arg("ag").toInt(),  15,  80);
    if (server.hasArg("tl")) cfgTailIdlePwm  = constrain(server.arg("tl").toInt(),  40, 255);
    if (server.hasArg("tx")) cfgTxPowerLevel = constrain(server.arg("tx").toInt(),   0,   3);
    if (server.hasArg("cp")) cfgCpuLowPower  = server.arg("cp").toInt() ? 1 : 0;

    Preferences tp;
    tp.begin("rb19tune", false);
    tp.putInt("mr", cfgMinRearPwm);
    tp.putInt("ms", cfgMinSteerPwm);
    tp.putInt("xs", cfgMaxSteerPwm);
    tp.putInt("ss", cfgSpdStep);
    tp.putInt("ag", cfgAccGainX10);
    tp.putInt("tl", cfgTailIdlePwm);
    tp.putInt("tx", cfgTxPowerLevel);
    tp.putInt("cp", cfgCpuLowPower);
    tp.end();

    WiFi.setTxPower(getWifiTxPowerEnum(cfgTxPowerLevel));
    if (!cameraReady && oldCpu != cfgCpuLowPower) {
      setCpuFrequencyMhz(cfgCpuLowPower ? 80 : 240);
    }
    server.sendHeader("Location", "/tune");
    server.send(302, "text/plain", "");
  });

  server.on("/update", HTTP_GET, []() {
    String html = FPSTR(OTA_PAGE_TMPL);
    const esp_partition_t *running = esp_ota_get_running_partition();
    html.replace("%SLOT%", running ? running->label : "unknown");
    html.replace("%BUILD%", String(__DATE__) + " " + String(__TIME__));
    html.replace("%STA_SSID%", staSsid);
    String staInfo;
    if (WiFi.status() == WL_CONNECTED) {
      staInfo = "已連線 " + WiFi.localIP().toString() + " (http://rb19.local/update)";
    } else if (staSsid.length() > 0) {
      staInfo = "連線中... (" + staSsid + ")";
    } else {
      staInfo = "未設定（可在下方輸入）";
    }
    html.replace("%STA_INFO%", staInfo);
    server.send(200, "text/html; charset=utf-8", html);
  });

  server.on("/wifi", HTTP_GET, []() {
    if (server.hasArg("clear")) {
      prefs.begin("rb19wifi", false);
      prefs.clear();
      prefs.end();
      staSsid = "";
      staPass = "";
      WiFi.disconnect(false, false);
      server.sendHeader("Location", "/update");
      server.send(302, "text/plain", "");
      return;
    }
    server.sendHeader("Location", "/update");
    server.send(302, "text/plain", "");
  });

  server.on("/wifi", HTTP_POST, []() {
    String ns = server.arg("ssid");
    String np = server.arg("pass");
    ns.trim();
    if (ns.length() > 0) {
      prefs.begin("rb19wifi", false);
      prefs.putString("ssid", ns);
      prefs.putString("pass", np);
      prefs.end();
      staSsid = ns;
      staPass = np;
      server.send(200, "text/html; charset=utf-8",
        "<!DOCTYPE html><meta charset='utf-8'><body style='background:#0a0b0e;color:#fafafa;font-family:sans-serif;padding:30px;text-align:center'>"
        "<h2>已儲存家用 Wi-Fi，3 秒後自動重啟連線！</h2>"
        "<p style='color:#94a3b8'>重啟後可連上家中 Wi-Fi 開啟 <b>http://rb19.local/update</b>（或熱點 192.168.4.1/update 查看分配的 IP）</p></body>");
      delay(400);
      ESP.restart();
    } else {
      server.sendHeader("Location", "/update");
      server.send(302, "text/plain", "");
    }
  });

  server.on("/update", HTTP_POST,
    []() {
      bool ok = !Update.hasError();
      server.sendHeader("Connection", "close");
      if (ok) {
        server.send(200, "text/plain; charset=utf-8", "OK");
        Serial.println("OTA Success! Rebooting...");
        delay(500);
        ESP.restart();
      } else {
        otaInProgress = false;
        String err = Update.errorString();
        Serial.printf("OTA Error: %s\n", err.c_str());
        server.send(500, "text/plain; charset=utf-8", err);
      }
    },
    []() {
      HTTPUpload &upload = server.upload();
      if (upload.status == UPLOAD_FILE_START) {
        stopAllMotorsForOta();
        otaInProgress = true;
        ledcWrite(PIN_TAIL_LED, 255); // 更新期間尾燈恆亮提示
        Serial.printf("OTA Start: %s\n", upload.filename.c_str());
        if (!Update.begin(UPDATE_SIZE_UNKNOWN, U_FLASH)) {
          Update.printError(Serial);
        }
      } else if (upload.status == UPLOAD_FILE_WRITE) {
        if (Update.write(upload.buf, upload.currentSize) != upload.currentSize) {
          Update.printError(Serial);
        }
      } else if (upload.status == UPLOAD_FILE_END) {
        if (Update.end(true)) {
          Serial.printf("OTA Written: %u bytes\n", (unsigned int)upload.totalSize);
        } else {
          Update.printError(Serial);
        }
      } else if (upload.status == UPLOAD_FILE_ABORTED) {
        Update.abort();
        otaInProgress = false;
        Serial.println("OTA Aborted");
      }
    }
  );

  server.onNotFound([]() {
    server.sendHeader("Location", "/");
    server.send(302, "text/plain", "");
  });
  server.begin();

  // 啟動 WebSocket (Port 81)
  webSocket.begin();
  webSocket.onEvent(onWebSocketEvent);

  if (cameraReady) {
    startStreamServer();
  } else {
    Serial.println("Camera not present -> skipping port 82 server to save power & Wi-Fi airtime");
  }
}

void loop() {
  server.handleClient();
  if (otaInProgress) {
    delay(1);
    return;
  }
  webSocket.loop();

  unsigned long now = millis();

  // 0. 兩段式 Wi-Fi 斷線保護：500ms 先慣性滑行（避免偶爾掉包頓車），1000ms 才自動煞停
  if (lastPacketTime > 0) {
    unsigned long silence = now - lastPacketTime;
    if (silence > 1000) {
      targetThrottle = 0;
      targetSteer = 0;
      isBraking = true;
      brakeForce = 70;
    } else if (silence > 500) {
      targetThrottle = 0;
      targetSteer = 0;
      isBraking = false;
      brakeForce = 0;
    }
  }

  // 0.5 連上家用 Wi-Fi 後啟動 mDNS；若在戶外 12 秒找不到家用 Wi-Fi，自動切回純 AP 模式保 RB19_FPV 超穩！
  if (!mdnsStarted && WiFi.status() == WL_CONNECTED) {
    mdnsStarted = true;
    staGaveUp = false;
    if (MDNS.begin("rb19")) {
      MDNS.addService("http", "tcp", 80);
    }
    Serial.printf("Home Wi-Fi OK! IP: %s | http://rb19.local/update\n",
      WiFi.localIP().toString().c_str());
  } else if (staSsid.length() > 0 && !mdnsStarted && !staGaveUp && (now - staConnectStart > 12000)) {
    staGaveUp = true;
    WiFi.disconnect(false, false);
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS, 6, 0, 2);
    esp_wifi_set_bandwidth(WIFI_IF_AP, WIFI_BW20);
    WiFi.setSleep(false);
    esp_wifi_set_ps(WIFI_PS_NONE);
    WiFi.setTxPower(getWifiTxPowerEnum(cfgTxPowerLevel));
    Serial.printf("Home Wi-Fi not found -> pure AP mode (RB19_FPV @ HT20)\n");
  }
  if (now - lastBattTime >= 2000) {
    lastBattTime = now;
    const char *msg = cameraReady ? "{\"volt\":7.8,\"pct\":82,\"cam\":1}" : "{\"volt\":7.8,\"pct\":82,\"cam\":0}";
    webSocket.broadcastTXT(msg);
  }

  // 1. 雙模式油門控制（速度模式 vs 加速度模式，每 15ms 更新低延遲反應）
  if (now - lastRampTime >= 15) {
    lastRampTime = now;
    if (isBraking) {
      currentThrottle = 0;
      accelSpeed = 0.0f;
    } else if (driveMode == 1) {
      // 加速度模式：靈敏度由 /tune 即時調整
      if (abs(targetThrottle) >= 4) {
        float baseGain = cfgAccGainX10 / 10.0f;
        float gain = ((targetThrottle > 0 && accelSpeed < 0) || (targetThrottle < 0 && accelSpeed > 0)) ? (baseGain * 1.45f) : baseGain;
        accelSpeed += (targetThrottle / 100.0f) * gain;
      } else {
        accelSpeed *= 0.93f;
        if (fabs(accelSpeed) < 1.5f) accelSpeed = 0.0f;
      }
      accelSpeed = constrain(accelSpeed, (float)(-speedLimit), (float)speedLimit);
      currentThrottle = (int)accelSpeed;
    } else {
      // 速度模式：斜率由 /tune 即時調整
      int clamped = constrain(targetThrottle, -speedLimit, speedLimit);
      if (currentThrottle < clamped) {
        currentThrottle = min(currentThrottle + cfgSpdStep, clamped);
      } else if (currentThrottle > clamped) {
        currentThrottle = max(currentThrottle - (cfgSpdStep + 4), clamped);
      }
      accelSpeed = (float)currentThrottle;
    }
    applyMotorOutput(currentThrottle, isBraking ? brakeForce : 0);
    applySteerOutput(targetSteer);
  }

  // 2. 車尾雨燈控制 (煞車強制高亮 / 恆亮 / F1 4Hz 閃爍)
  int tailPwm = 0;
  if (isBraking) {
    tailPwm = 255;
  } else if (tailMode == 0) {
    tailPwm = 0;
  } else if (tailMode == 1) {
    tailPwm = cfgTailIdlePwm;
  } else if (tailMode == 2) {
    if (now - lastBlinkTime >= 125) {
      lastBlinkTime = now;
      blinkState = !blinkState;
    }
    tailPwm = blinkState ? 255 : 0;
  }
  if (tailPwm != lastTailPwm) {
    lastTailPwm = tailPwm;
    ledcWrite(PIN_TAIL_LED, tailPwm);
  }

  // 3. 地板燈亮度控制 (0 ~ 100%，數值有變動才寫入 LEDC)
  int floorPwm = map(constrain(floorBright, 0, 100), 0, 100, 0, 255);
  if (floorPwm != lastFloorPwm) {
    lastFloorPwm = floorPwm;
    ledcWrite(PIN_FLOOR_LED, floorPwm);
  }
}
