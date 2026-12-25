# Rastar 1:16 Red Bull RB19 — ESP32-CAM FPV RC 改裝專案

將 **Rastar 1:16 Red Bull RB19** 遙控車改裝為 **7.4V 強磁動力 ＋ 超低延遲 Wi-Fi FPV 圖傳 ＋ 手機 / PS5 DualSense 遙控 ＋ Wi-Fi 無線韌體更新（OTA）＋ F1 車尾雨燈與地板燈** 的完整開源專案，並附帶本機雙螢幕 3D 物理模擬器。

---

## 核心功能一覽

- **動力與煞車控制（雙顆黑色 DRV8833）**：
  - 後輪採用 **第 1 顆 DRV8833 雙路並聯（`IN1+IN3`、`IN2+IN4`、`OUT1+OUT3`、`OUT2+OUT4`，耐流 `3A~4A`）** 驅動海寶 130 強磁馬達；前輪由 **第 2 顆 DRV8833 單路**驅動。
  - 前後輪皆採 **`20 kHz` 超音波靜音 PWM**（徹底消除馬達高頻尖叫）、**指數平滑油門曲線**（低速細膩不爆衝、更省電），以及 **兩段式 Wi-Fi 斷線保護**（`500 ms` 斷電慣性滑行、`1000 ms` 自動煞停）。
  - 支援 **「速度模式 / 加速模式」即時切換**（加速度模式推桿控制加減速力道，放手平順滑行）。
- **低延遲操控通訊與雙模式 Wi-Fi（AP + STA）**：
  - 支援 **家用／手機 `2.4GHz` Wi-Fi 自動連線（NVS 永久記憶）＋ `http://rb19.local/update`**；帶出門 **12 秒** 找不到路由器時自動切換純 AP 模式（`RB19_FPV` 鎖穩 Channel 6、`19.5 dBm`），絕不失聯或背景掃描卡頓。
  - 手機端採 **`30 ms` 節流 ＋ 極簡 CSV 封包**（比 JSON 小 5 倍、零配置解析），放手／煞車／歸零即時送出，大幅降低操作延遲。
- **超低延遲 FPV 圖傳（OV2640 ＋ 4MB PSRAM）**：
  - 未插鏡頭時自動跳過 Port 82 串流並通知手機停止拉圖，節省電力與 Wi-Fi 頻寬；插回鏡頭即自動啟用 Keep-Alive `/jpg` 低延遲圖傳。
- **Wi-Fi 網頁無線重燒（OTA）**：
  - 採用雙槽分割區 **`min_spiffs`**（`app0` / `app1` 各 `1.9 MB`），封殼拆排針後仍可透過瀏覽器開 `http://192.168.4.1/update` 上傳 `.bin` 無線更新。
  - 上傳開始時自動**鎖停所有馬達**、暫停鏡頭串流防止干擾 Flash 寫入、車尾紅燈恆亮提示，完成後自動重開機切換槽位。
- **現代極簡 RC 遙控器 UI（內嵌於韌體）**：
  - **左邊置中雙向油門**（中間 `0%`、上推前進、下拉倒車、右拉進鎖頭卡榫釘死定速，移除 `D/R` 排檔）、**右邊左右轉向**（含單手測試 `◄ 鎖左 / 回中 / 鎖右 ►`）、44px iOS 風格觸控滑桿、陀螺儀自動橫屏、iPhone Home Bar 安全距、PS5 DualSense 支援（`□` 切換速度/加速模式）。
- **本機雙螢幕 3D 物理模擬器**：
  - 免接硬體即可在電腦與手機上先體驗完整操作介面與物理手感。

---

## 專案檔案結構

- `index.html`：手機 / 電腦 Web 遙控器原始碼（含 3D 模擬 POV 與實車低延遲 `/jpg` 拉取引擎）
- `rb19_esp32cam/web_ui.h`：由 `index.html` 經 gzip 壓縮轉換而成的 `PROGMEM` C 陣列（直接燒進 ESP32-CAM）
- `rb19_esp32cam/rb19_esp32cam.ino`：ESP32-CAM 完整韌體（Wi-Fi AP、低延遲圖傳 `/jpg` & `/cam` & `/stream`、WebSocket 遙控、16kHz Slow Decay 馬達控制、車燈控制、Wi-Fi OTA `/update`）
- `track.html`：電腦大螢幕第三人稱外部大賽道模擬器（`2400×1400` 賽道、單圈計時、全景/跟車鏡頭）
- `sim_server.py`：純 Python 標準庫本機模擬伺服器
- `docs/`：改裝與接線示意圖

---

## 實戰硬體清單（BOM）

| 元件 | 規格 / 說明 | 備註 |
| :--- | :--- | :--- |
| **主控＋鏡頭** | AI-Thinker ESP32-CAM（4MB PSRAM ＋ OV2640）＋ ESP32-CAM-MB USB 底板 | 首次燒錄與除錯用底板，開通 OTA 後可拆排針裝車 |
| **馬達驅動** | 黑色 PCB 版 `DRV8833` 雙路驅動模組（建議備 2 顆） | **模組上方 `J1` 焊點必須焊錫短接（`en ●──●`）**才會退出休眠 |
| **後輪馬達** | `海寶 130 2652 38` 強磁馬達（替換原廠弱力 `銳達 130 13195`） | 務必將原廠馬達端子上的 **`104` 陶瓷電容**並聯移植過去（無正負極） |
| **前輪馬達** | 沿用原廠前輪 2 線轉向馬達 | 由韌體鎖定最高 `±60%` PWM 保護 |
| **電池與總開關** | `2× 14500 7.4V` 鋰電池包 ＋ 3 腳撥動開關 | 開關串在 `+7.4V` 正極總線（接中間腳＋任一側腳，另一側空腳不接） |
| **5V 降壓供電** | `Mini360` 降壓模組 ＋ `470~1000µF`（10V 或 16V）電解電容 | **先調好 `5.0V` 再接 ESP32**；電解電容並聯在 `OUT+ / OUT-`（長腳正、白條紋負）防重開機 |
| **車尾雨燈** | `3mm` 紅色 LED ＋ `150Ω` 電阻 | 接 `GPIO 2` |
| **5V 地板燈驅動** | 5V LED 燈條/燈珠 ＋ `1kΩ` 電阻 ＋ 鐵殼 `TO-18 2N2222A` NPN 電晶體 | `E`（凸耳旁）接地、`B`（中間）經 `1kΩ` 接 `GPIO 4`、`C`（遠側）接燈負極；**鐵殼與 C 腳相通須絕緣** |

---

## 精確接線對照表（對應黑色 PCB 版 DRV8833）

### 1. 電源與共地
- **7.4V 電池 `+`** ➔ 3 腳開關（中腳進、側腳出）➔ 分成兩路：
  1. `DRV8833 VCC`（馬達主電源）
  2. `Mini360 IN+`
- **`Mini360 OUT+`（務必先調準 5.0V）** ➔ 並聯 `470~1000µF` 電解電容正極 ➔ 接 **`ESP32-CAM 5V`** 與 **`5V 地板燈 (+)`**。
- **全車共地（GND）**：電池 `-`、`Mini360 IN- / OUT-`（板內已互通）、電解電容負極、`DRV8833 GND`、`ESP32-CAM GND`、車尾紅燈負極、`2N2222A E 腳` 全部共地。

### 2. 黑色 DRV8833 ↔ ESP32-CAM 與馬達腳位
> ⚠️ **提醒 1**：黑色 DRV8833 頂部中央 **`J1`** 兩點必須用焊錫連起來（`en ●──●`），否則預設在 `sleep` 休眠狀態完全不會轉。  
> ⚠️ **提醒 2**：韌體前輪轉向腳位對應為 **`IO15 → IN3`、`IO14 → IN4`**（配合實體排腳直線對齊不交叉；若方向左右相反可直接對調這兩行定義）。  
> ⚠️ **提醒 3（強烈建議）**：在 DRV8833 的 **`IN3 → GND`** 與 **`IN4 → GND`** 各並聯一顆 **`4.7kΩ ~ 10kΩ`**（或 `1kΩ`）下拉電阻，避免 ESP32 重開機／當機時 `IO14/IO15` 內部上拉導致前輪偷轉發燙。

| 黑色 DRV8833 位置 | 腳位名稱 | 連接目標 | 功能 |
| :--- | :--- | :--- | :--- |
| 左排第 6 格（最下） | **`IN1`** | ESP32-CAM **`IO12`** | 前輪轉向 PWM (`OUT1/OUT2`) |
| 左排第 5 格 | **`IN2`** | ESP32-CAM **`IO13`** | 前輪轉向 PWM (`OUT1/OUT2`) |
| 左排第 4 格 | **`VCC`** | **+7.4V**（開關後） | 馬達驅動電源 |
| 左排第 3 格 | **`GND`** | **GND**（共地） | 訊號與電源共地 |
| 左排第 2 格 | **`IN3`** | ESP32-CAM **`IO15`** | 後輪馬達 PWM (`OUT3/OUT4`) |
| 左排第 1 格（最上） | **`IN4`** | ESP32-CAM **`IO14`** | 後輪馬達 PWM (`OUT3/OUT4`) |
| 右排第 2、3 格 | **`OUT1` / `OUT2`** | **前輪轉向馬達** | 左右轉向 |
| 右排第 4、5 格 | **`OUT3` / `OUT4`** | **後輪海寶 130 馬達**（並聯 `104` 陶瓷電容） | 驅動動力 |
| 右排第 1、6 格 | `EEP` / `ULT` | 空接 | `J1` 焊通後免接 |

### 3. 車燈控制腳位
| 項目 | ESP32-CAM 腳位 | 接法 |
| :--- | :--- | :--- |
| **車尾 3mm 紅燈** | **`IO2`**（GPIO 2） | `IO2` ➔ `150Ω` ➔ 紅燈長腳 (`+`)；短腳 (`-`) ➔ `GND` |
| **5V 地板燈** | **`IO4`**（GPIO 4） | `IO4` ➔ `1kΩ` ➔ `2N2222A B（中腳）`；`E（凸耳旁）` ➔ `GND`；`C（遠側）` ➔ 地板燈負極；地板燈正極 ➔ `5V` |

> 💡 `GPIO 4` 同時連著 ESP32-CAM 板載超亮白光閃光燈，韌體與 UI 已預設 `floorBright = 0` 確保開機全滅。

---

## 從零重做：環境安裝、編譯與燒錄指南

### 1. 安裝工具與函式庫（Windows PowerShell）
安裝 [Arduino CLI](https://arduino.github.io/arduino-cli/) 後執行：

```powershell
arduino-cli config add board_manager.additional_urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
arduino-cli core update-index
arduino-cli core install esp32:esp32@4.0.0
arduino-cli lib install "WebSockets" "ArduinoJson"
```

### 2. （若修改了 `index.html`）重新打包 `web_ui.h`
改完 `index.html` 後，先將它 gzip 壓縮進 `rb19_esp32cam/web_ui.h`：

```powershell
python -c "import gzip; raw=open(r'index.html','rb').read(); gz=gzip.compress(raw,9); open(r'rb19_esp32cam/web_ui.h','w',encoding='ascii').write('#pragma once\n#include <pgmspace.h>\nconst size_t INDEX_HTML_GZ_LEN = %d;\nconst uint8_t INDEX_HTML_GZ[] PROGMEM = {%s};\n'%(len(gz),','.join(str(b) for b in gz))); print('Packed:', len(raw), '->', len(gz), 'bytes')"
```

### 3. 編譯「雙槽 OTA 版」韌體（輸出 `.bin`）
務必指定 **`PartitionScheme=min_spiffs`**（雙槽 1.9MB App，才能使用 Wi-Fi OTA）：

```powershell
arduino-cli compile --fqbn esp32:esp32:esp32cam:PartitionScheme=min_spiffs --output-dir build rb19_esp32cam
```

編譯完成後會在 `build/rb19_esp32cam.ino.bin` 產出可直接無線上傳的韌體檔。

### 4. 首次有線燒錄（建立雙槽 OTA 分割區）
將 ESP32-CAM 插在 `ESP32-CAM-MB` USB 底板上（假設序列埠為 `COM5`）：

```powershell
arduino-cli upload -p COM5 --fqbn esp32:esp32:esp32cam:PartitionScheme=min_spiffs,UploadSpeed=256000 --input-dir build rb19_esp32cam
```

開機後透過序列埠（`115200`）看到以下訊息代表一切正常：
```text
OTA Ready -> Slot: app0 (Max 1966080 B)
PSRAM: YES | FreePSRAM: 4192124
Camera init: OK (0x0)
LEDC check -> Cam HS_T3: 0 Hz | Cam LS_T3: 20000000 Hz | PWM HS_T0: 16000 Hz
Wi-Fi AP: RB19_FPV | IP: 192.168.4.1
```

---

## Wi-Fi 無線重燒（OTA）操作流程

只要已經做過上述「首次有線燒錄」，裝進車殼、拆掉排針焊死之後，每次修改程式都不必再拆車：

1. 修改 `rb19_esp32cam/rb19_esp32cam.ino`（或改完 `index.html` 重打包 `web_ui.h`），執行上面的 `arduino-cli compile ... --output-dir build` 產生 `build/rb19_esp32cam.ino.bin`。
2. 電腦或手機連上車子的 Wi-Fi 熱點：
   - **SSID**：`RB19_FPV`
   - **密碼**：`12345678`
3. 瀏覽器開啟 **`http://192.168.4.1/update`**。
4. 選擇 **`build/rb19_esp32cam.ino.bin`** ➔ 點「**開始無線燒錄**」（馬達會自動鎖停、尾燈恆亮，請勿切斷電源）。
5. 約 10 秒進度條達 100% 後車子會自動重啟；重進 `/update` 若看到槽位在 `app0` ↔ `app1` 之間切換，即表示無線更新成功！

---

## 裝車拆排針教學與有線救磚腳位

### 拆掉 ESP32-CAM 排針（不傷 PCB 焊盤）
1. **切勿整排 8 根硬拔**（極易拉斷孔內銅箔）。
2. 先用小平口起子把排針底部的**黑色塑膠座往上撬起整條抽掉**，或用斜口鉗把塑膠座一格一格剪開剝除，只留單根裸針。
3. 烙鐵頭沾一點新錫貼在單根焊點加熱 2～3 秒，待錫完全融化後用尖嘴鉗**輕輕垂直抽拔**即可。

### 萬一需要「有線救磚重燒」必接的 5 隻腳
若拆掉排針後極端情況需要接回 USB-TTL / 底板有線燒錄，需要以下 5 條線（外加板上的 Reset 按鈕）：

| ESP32-CAM 腳位 | 接法 |
| :--- | :--- |
| **`5V`** | 接燒錄器 `5V`（或車上 Mini360 5V） |
| **`GND`** | 接燒錄器 `GND` |
| **`U0R`**（RX） | 接 USB-TTL **`TX`**（或原 MB 底板對應孔） |
| **`U0T`**（TX） | 接 USB-TTL **`RX`**（或原 MB 底板對應孔） |
| **`IO0`** | **上電／按 Reset 前先短接 `GND`** 進入下載模式；燒完**斷開**再按 Reset 正常開機 |

---

## 實戰踩坑與除錯筆記（重要！）

1. **ESP32 Core 4.0.0 鏡頭 `< 1 FPS`（LEDC Timer 衝突）**：
   - `esp_camera` 預設用 `LEDC_TIMER_0 / CHANNEL_0` 產生 20MHz `XCLK`，但 Arduino Core 4.0.0 的 `analogWrite()` 不知道它被佔用，會直接搶走 `Timer 0` 並覆寫成 `1 kHz`，導致鏡頭幾乎卡死。
   - **本專案解法**：鏡頭隔離到 **`LEDC_TIMER_3 / CHANNEL_7`**，馬達固定用 `ledcAttachChannel(..., 16000, 8, 0..3)`（Timer 0）、車燈用 `Ch 4..5`（Timer 1），完全不呼叫 `analogWrite()`，實測硬體取幀恢復 `32 FPS`。
2. **海寶 130 後輪馬達只發出嗡嗡聲卻不轉**：
   - 傳統 Fast Decay（`PWM / 0`）+ 1 kHz 在低中油門扭力太弱且易觸發過流保護。
   - **本專案解法**：改用 **DRV8833 Slow Decay（`256` 與 `256 - pwmVal`）＋ 16 kHz PWM ＋ 起步死區補償（`80~256`）**。若落地重負載仍觸發單路 1.5A 過流保護，可將第一顆 DRV8833 雙通道並聯（`IN1+IN3`、`IN2+IN4`、`OUT1+OUT3`、`OUT2+OUT4`）成 3A~4A 通道專推後輪，第二顆推前輪。
3. **圖傳延遲高 / 畫面卡頓**：
   - 本專案改用 HTTP Keep-Alive `/jpg` 拉取、雙緩衝 `fb_count = 2` + `CAMERA_GRAB_LATEST`，並在 `WiFi.softAP()` **之後**呼叫 `WiFi.setSleep(false)` 與 `esp_wifi_set_ps(WIFI_PS_NONE)`。
4. **開機顯示 `Camera init: FAILED (0x106)`**：
   - 幾乎都是 OV2640 黑色 FPC 排線鬆脫或沒插到底，斷電重插並壓緊黑色排線扣即可。
5. **開機瞬間前輪偷轉發燙（`IO14 / IO15` 上拉陷阱）**：
   - ESP32 在重置／卡下載模式時 `IO14` 與 `IO15` 內建微弱上拉，若一高一低會繞過軟體限壓直接把滿血 7.4V 灌入前輪小馬達。
   - **解法**：在 DRV8833 的 `IN3 → GND`、`IN4 → GND` 各並聯 `4.7kΩ ~ 10kΩ`（或 `1kΩ`）下拉電阻，且本專案已在 `setup()` 第 1 行立刻將 `IO12~IO15` 鎖為 `LOW`。
6. **鏡頭畫面偏霧或失焦**：
   - 檢查 OV2640 鏡頭玻璃表面是否有極小的透明保護膜沒撕；若景深模糊，可看著手機即時畫面輕輕旋轉最前端鏡頭環手動調焦。

---

## 本機雙螢幕 3D 模擬器啟動方式

```powershell
python sim_server.py
```

- **電腦外部大賽道視角**：`http://localhost:8080/track.html`
- **手機遙控器（同區網 Wi-Fi）**：`http://<電腦區網IP>:8080/index.html`

### PS5 DualSense 對應按鍵
| 按鍵 | 功能 |
| :--- | :--- |
| `R2` | 線性油門（依 D / R 檔前進或倒車） |
| `L2` | 線性漸進煞車（輕按慢減速、重按急煞） |
| `左蘑菇頭` / `方向鍵 左/右` | 轉向 |
| `△` | 鎖定 / 解除定速巡航 |
| `□` | 切換 `D`（前進） / `R`（倒檔） |
| `○` | 切換車尾雨燈（關閉 / 恆亮 / F1 4Hz 閃爍） |
| `✕` | 手煞車 |
| `方向鍵 上/下` | 調整馬達出力上限（`30% ~ 100%`） |
| `L1` / `R1` | 調整地板燈亮度（`0% ~ 100%`） |

---

## 改裝與接線示意圖

### 完整電子接線示意
![完整電子接線圖](docs/wiring_schematic.jpg)

### 上下殼分離組裝爆炸圖
![上下殼組裝圖](docs/exploded_assembly.jpg)

### 鏡頭與底盤燈條配置
![鏡頭位置圖](docs/camera_mount.jpg)
![車底盤地板燈圖](docs/underside_led.jpg)
