#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <ArduinoJson.h>
#include "esp_camera.h"

// ==========================================
// 1. TODO: 接線腳位定義 (貨到接線時再依實際腳位修改)
// ==========================================
// DRV8833 後輪馬達 (PWM 控制)
#define PIN_MOTOR_IN1   12
#define PIN_MOTOR_IN2   13
// DRV8833 前輪轉向馬達 (PWM 控制)
#define PIN_STEER_IN1   14
#define PIN_STEER_IN2   15
// 車燈與電量偵測腳位
#define PIN_TAIL_LED    2   // 車尾雨燈 (可接電晶體或限流電阻)
#define PIN_FLOOR_LED   4   // 5V 地板燈 (注意: GPIO 4 在 ESP32-CAM 上也是閃光燈，可依需求更換)
#define PIN_BATT_ADC    33  // 電池分壓讀取腳位 (20k + 10k 分壓)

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

// Wi-Fi 熱點設定
const char* AP_SSID = "RB19_FPV";
const char* AP_PASS = "12345678";

WebServer server(80);
WebSocketsServer webSocket(81);

// ==========================================
// 2. 控制狀態變數
// ==========================================
int targetThrottle = 0;   // 目標油門 (-100 ~ 100)
int currentThrottle = 0;  // 實際輸出油門 (用於緩啟動)
int targetSteer = 0;      // 轉向 (-100 ~ 100)
int tailMode = 1;         // 0: 關, 1: 恆亮, 2: F1 閃爍
int floorBright = 0;      // 地板燈亮度 (0 ~ 100%)
int brakeForce = 0;       // 線性煞車力道 (0 ~ 100%)
bool isBraking = false;   // 是否處於電子煞車狀態

unsigned long lastRampTime = 0;
unsigned long lastBlinkTime = 0;
unsigned long lastPacketTime = 0;
unsigned long lastBattTime = 0;
bool blinkState = false;

// ==========================================
// 3. 馬達與線性漸進電子煞車邏輯 (DRV8833)
// ==========================================
void applyMotorOutput(int throttle, int brakePct) {
  if (brakePct > 0) {
    // DRV8833 線性漸進煞車: 兩腳給予相同 PWM (交替於 1/1 短路煞車與 0/0 滑行之間)
    int brkPwm = map(constrain(brakePct, 0, 100), 0, 100, 0, 255);
    analogWrite(PIN_MOTOR_IN1, brkPwm);
    analogWrite(PIN_MOTOR_IN2, brkPwm);
    return;
  }

  int pwmVal = map(abs(throttle), 0, 100, 0, 255);
  if (throttle > 0) {
    analogWrite(PIN_MOTOR_IN1, pwmVal);
    analogWrite(PIN_MOTOR_IN2, 0);
  } else if (throttle < 0) {
    analogWrite(PIN_MOTOR_IN1, 0);
    analogWrite(PIN_MOTOR_IN2, pwmVal);
  } else {
    // 滑行 (Coast)
    analogWrite(PIN_MOTOR_IN1, 0);
    analogWrite(PIN_MOTOR_IN2, 0);
  }
}

void applySteerOutput(int steer) {
  int pwmVal = map(abs(steer), 0, 100, 0, 255);
  if (steer > 0) {
    analogWrite(PIN_STEER_IN1, pwmVal);
    analogWrite(PIN_STEER_IN2, 0);
  } else if (steer < 0) {
    analogWrite(PIN_STEER_IN1, 0);
    analogWrite(PIN_STEER_IN2, pwmVal);
  } else {
    analogWrite(PIN_STEER_IN1, 0);
    analogWrite(PIN_STEER_IN2, 0);
  }
}

// ==========================================
// 4. WebSocket 接收手機 / PS5 搖桿指令
// ==========================================
void onWebSocketEvent(uint8_t num, WStype_t type, uint8_t * payload, size_t length) {
  if (type == WStype_TEXT) {
    StaticJsonDocument<256> doc;
    DeserializationError err = deserializeJson(doc, payload, length);
    if (err) return;

    int newThrottle = doc["throttle"] | 0;
    int newBrake = doc["brake"] | 0;
    targetSteer = doc["steer"] | 0;
    tailMode = doc["tailMode"] | 1;
    floorBright = doc["floorBright"] | 0;
    lastPacketTime = millis();

    // 線性漸進煞車判斷
    if (newBrake > 2) {
      isBraking = true;
      brakeForce = constrain(newBrake, 0, 100);
      targetThrottle = 0;
    } else if (currentThrottle > 15 && newThrottle < -10) {
      isBraking = true;
      brakeForce = 70;
      targetThrottle = 0;
    } else {
      isBraking = false;
      brakeForce = 0;
      targetThrottle = newThrottle;
    }
  }
}

// ==========================================
// 4.5 OV2640 鏡頭初始化與 MJPEG 串流
// ==========================================
void initCamera() {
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
  config.pin_sscb_sda = SIOD_GPIO_NUM;
  config.pin_sscb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;
  config.frame_size = FRAMESIZE_VGA; // 640x480 流暢度最佳
  config.jpeg_quality = 12;
  config.fb_count = 2;

  esp_camera_init(&config);
}

void handleStream() {
  WiFiClient client = server.client();
  String response = "HTTP/1.1 200 OK\r\nContent-Type: multipart/x-mixed-replace; boundary=frame\r\n\r\n";
  client.print(response);
  while (client.connected()) {
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) break;
    client.print("--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " + String(fb->len) + "\r\n\r\n");
    client.write(fb->buf, fb->len);
    client.print("\r\n");
    esp_camera_fb_return(fb);
    webSocket.loop(); // 保持遙控不卡頓
  }
}

// ==========================================
// 5. 初始化與主迴圈
// ==========================================
void setup() {
  Serial.begin(115200);

  pinMode(PIN_MOTOR_IN1, OUTPUT);
  pinMode(PIN_MOTOR_IN2, OUTPUT);
  pinMode(PIN_STEER_IN1, OUTPUT);
  pinMode(PIN_STEER_IN2, OUTPUT);
  pinMode(PIN_TAIL_LED, OUTPUT);
  pinMode(PIN_FLOOR_LED, OUTPUT);

  // 初始化鏡頭
  initCamera();

  // 開啟 Wi-Fi 熱點
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.print("AP IP: ");
  Serial.println(WiFi.softAPIP());

  // 啟動 WebSocket
  webSocket.begin();
  webSocket.onEvent(onWebSocketEvent);

  // 啟動網頁伺服器與影像串流
  server.on("/", []() {
    server.send(200, "text/plain", "RB19 ESP32-CAM Ready!");
  });
  server.on("/stream", handleStream);
  server.begin();
}

void loop() {
  webSocket.loop();
  server.handleClient();

  unsigned long now = millis();

  // 0. 斷線失控保護 (超過 500ms 沒收到訊號 -> 自動煞車歸零)
  if (now - lastPacketTime > 500) {
    targetThrottle = 0;
    targetSteer = 0;
    isBraking = true;
    brakeForce = 70;
  }

  // 0.5 每 2 秒回傳電池電量給手機
  if (now - lastBattTime >= 2000) {
    lastBattTime = now;
    int raw = analogRead(PIN_BATT_ADC);
    float volt = (raw / 4095.0) * 3.3 * 3.0; // 20k+10k 分壓比 3:1
    int pct = constrain(map((int)(volt * 100), 640, 840, 0, 100), 0, 100);
    String msg = "{\"volt\":" + String(volt, 1) + ",\"pct\":" + String(pct) + "}";
    webSocket.broadcastTXT(msg);
  }

  // 1. 油門緩啟動 (每 15ms 平滑逼近目標值，保護塑膠齒輪)
  if (now - lastRampTime >= 15) {
    lastRampTime = now;
    if (isBraking) {
      currentThrottle = 0;
    } else if (currentThrottle < targetThrottle) {
      currentThrottle = min(currentThrottle + 5, targetThrottle);
    } else if (currentThrottle > targetThrottle) {
      currentThrottle = max(currentThrottle - 8, targetThrottle);
    }
    applyMotorOutput(currentThrottle, isBraking ? brakeForce : 0);
    applySteerOutput(targetSteer);
  }

  // 2. 車尾雨燈控制 (煞車時強制高亮，否則依模式)
  if (isBraking) {
    analogWrite(PIN_TAIL_LED, 255);
  } else if (tailMode == 0) {
    analogWrite(PIN_TAIL_LED, 0);
  } else if (tailMode == 1) {
    analogWrite(PIN_TAIL_LED, 140); // 恆亮
  } else if (tailMode == 2) {
    if (now - lastBlinkTime >= 125) { // F1 4Hz 閃爍
      lastBlinkTime = now;
      blinkState = !blinkState;
      analogWrite(PIN_TAIL_LED, blinkState ? 255 : 0);
    }
  }

  // 3. 地板燈亮度控制 (0 ~ 100%)
  analogWrite(PIN_FLOOR_LED, map(floorBright, 0, 100, 0, 255));
}
