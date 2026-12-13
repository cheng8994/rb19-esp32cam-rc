# Rastar 1:16 Red Bull RB19 — ESP32-CAM FPV RC 改裝專案

將 Rastar 1:16 Red Bull RB19 玩具遙控車改裝為 **7.4V 強磁動力 ＋ Wi-Fi FPV 第一人稱圖傳 ＋ 手機 / PS5 DualSense 遙控 ＋ F1 車尾雨燈與地板燈** 的完整開源專案，內含本機雙螢幕 3D 物理模擬器。

---

## 檔案結構

- `index.html`：手機 / 電腦 Web 遙控器（含 3D 賽道同步第一人稱 POV、D/R 排檔、L 型卡榫定速、漸進煞車、PS5 DualSense 全按鍵支援、陀螺儀自動橫屏）
- `track.html`：電腦大螢幕第三人稱外部大賽道模擬器（`2400×1400` 賽道、單圈計時、全景/跟車鏡頭）
- `sim_server.py`：純 Python 標準庫後端模擬伺服器（共享物理引擎、慣性滑行、PWM 漸進煞車、真實功耗模型、500ms 斷線保護）
- `rb19_esp32cam/rb19_esp32cam.ino`：ESP32-CAM Arduino 韌體（Wi-Fi AP、OV2640 `/stream`、WebSocket 遙控、DRV8833 緩啟動與漸進煞車、車燈控制、電量回傳）
- `docs/`：改裝示意圖與接線圖

---

## 本機雙螢幕模擬器啟動方式

```powershell
python sim_server.py
```

- **電腦外部大賽道視角**：打開 `http://localhost:8080/track.html`
- **手機遙控器（同 Wi-Fi）**：打開 `http://<電腦區網IP>:8080/index.html`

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

## 硬體接線對照表（ESP32-CAM ＋ DRV8833 ＋ Mini360）

| 模組 / 元件 | 腳位 | 連接目標 |
| :--- | :--- | :--- |
| **7.4V 14500 電池** | `+` / `-` | 原廠底盤開關 ➔ `DRV8833 VCC` 與 `Mini360 IN+`（全車共地 GND） |
| **Mini360 降壓** | `OUT+` (**先調成 5.0V**) | `ESP32-CAM 5V` ＋ `5V 地板燈條 (+)` |
| **後輪 130 馬達** | `AOUT1`, `AOUT2` (JST) | `ESP32-CAM GPIO 12, 13` ➔ `DRV8833 AIN1, AIN2` |
| **前輪轉向馬達** | `BOUT1`, `BOUT2` (JST) | `ESP32-CAM GPIO 14, 15` ➔ `DRV8833 BIN1, BIN2` |
| **車尾 3mm 紅燈** | `+` (串 150Ω 電阻) | `ESP32-CAM GPIO 2` |
| **5V 地板燈條** | 控制端 | `ESP32-CAM GPIO 4` |
| **電池電壓分壓** | `20kΩ` + `10kΩ` 中點 | `ESP32-CAM GPIO 33` (ADC) |

> **注意**：`Mini360` 務必先用三用電表調至 **5.0V** 後再接上 `ESP32-CAM`；外接 `2.4G IPEX` 天線需將板載天線座旁 `0Ω` 電阻改焊至外接天線側。

---

## 改裝與接線示意圖

### 完整電子接線圖
![完整電子接線圖](docs/wiring_schematic.jpg)

### 上下殼分離組裝爆炸圖
![上下殼組裝圖](docs/exploded_assembly.jpg)

### 鏡頭與底盤燈條配置
![鏡頭位置圖](docs/camera_mount.jpg)
![車底盤地板燈圖](docs/underside_led.jpg)
