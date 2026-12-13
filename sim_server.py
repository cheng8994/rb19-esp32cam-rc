import http.server
import socketserver
import threading
import socket
import hashlib
import base64
import struct
import json
import math
import time
import os

# ==========================================
# RB19 模擬後端 (大型 2400x1400 賽道 ＋ 真實推力/滑行/電子煞車物理)
# - 手機開 index.html 當遙控器 (含即時 3D 第一人稱 POV)
# - 電腦開 track.html 看第三人稱外部大賽道視角
# ==========================================
WORLD_W = 2400.0
WORLD_H = 1400.0
MAX_SPD = 7.2  # 對應真實 130 強磁 7.4V 極速 ~22 km/h

state = {
    "target_throttle": 0,
    "current_throttle": 0,
    "target_steer": 0,
    "brake_force": 0,      # 線性煞車力道 (0 ~ 100)
    "tail_mode": 1,
    "floor_bright": 40,
    "is_braking": False,
    "last_packet_time": 0.0,
    "volt": 7.80,
    "amps": 0.25,
    "watts": 1.95,
    # 起點位於下方長直道起終點線
    "x": 1200.0,
    "y": 1120.0,
    "angle": 0.0,
    "speed": 0.0,
    "kmh": 0.0,
}

clients = []
clients_lock = threading.Lock()


def ws_encode(msg: str) -> bytes:
    data = msg.encode("utf-8")
    header = bytearray([0x81])
    length = len(data)
    if length < 126:
        header.append(length)
    elif length < 65536:
        header.append(126)
        header.extend(struct.pack("!H", length))
    else:
        header.append(127)
        header.extend(struct.pack("!Q", length))
    return bytes(header) + data


def ws_decode(conn: socket.socket):
    try:
        head = conn.recv(2)
        if len(head) < 2:
            return None
        opcode = head[0] & 0x0F
        if opcode == 8:
            return None
        masked = (head[1] & 0x80) != 0
        length = head[1] & 0x7F
        if length == 126:
            length = struct.unpack("!H", conn.recv(2))[0]
        elif length == 127:
            length = struct.unpack("!Q", conn.recv(8))[0]
        mask = conn.recv(4) if masked else b"\x00\x00\x00\x00"
        payload = bytearray()
        while len(payload) < length:
            chunk = conn.recv(length - len(payload))
            if not chunk:
                return None
            payload.extend(chunk)
        if masked:
            for i in range(length):
                payload[i] ^= mask[i % 4]
        return payload.decode("utf-8", errors="ignore")
    except Exception:
        return None


def handle_ws_client(conn: socket.socket, addr):
    try:
        req = conn.recv(2048).decode("utf-8", errors="ignore")
        key = ""
        for line in req.split("\r\n"):
            if line.lower().startswith("sec-websocket-key:"):
                key = line.split(":", 1)[1].strip()
                break
        if not key:
            conn.close()
            return
        accept = base64.b64encode(
            hashlib.sha1((key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11").encode()).digest()
        ).decode()
        resp = (
            "HTTP/1.1 101 Switching Protocols\r\n"
            "Upgrade: websocket\r\n"
            "Connection: Upgrade\r\n"
            f"Sec-WebSocket-Accept: {accept}\r\n\r\n"
        )
        conn.sendall(resp.encode())
        with clients_lock:
            clients.append(conn)
        print(f"\n[WS] 裝置已連線: {addr} (共 {len(clients)} 台)")

        while True:
            msg = ws_decode(conn)
            if msg is None:
                break
            try:
                doc = json.loads(msg)
                if doc.get("cmd") == "reset":
                    state["x"] = 1200.0
                    state["y"] = 1120.0
                    state["angle"] = 0.0
                    state["speed"] = 0.0
                    state["kmh"] = 0.0
                    state["is_braking"] = False
                    continue

                if "throttle" not in doc:
                    continue

                new_th = int(doc.get("throttle", 0))
                new_brk = int(doc.get("brake", 0))
                state["target_steer"] = int(doc.get("steer", 0))
                state["tail_mode"] = int(doc.get("tailMode", 1))
                state["floor_bright"] = int(doc.get("floorBright", 0))
                state["last_packet_time"] = time.time()

                # 線性漸進煞車 (brake: 0~100；也相容舊版 throttle <= -95)
                if new_brk > 2:
                    state["brake_force"] = min(100, new_brk)
                    state["is_braking"] = True
                    state["target_throttle"] = 0
                elif new_th <= -95:
                    state["brake_force"] = 80
                    state["is_braking"] = True
                    state["target_throttle"] = 0
                else:
                    state["brake_force"] = 0
                    state["is_braking"] = False
                    state["target_throttle"] = new_th
            except Exception:
                pass
    finally:
        with clients_lock:
            if conn in clients:
                clients.remove(conn)
        conn.close()
        print(f"\n[WS] 裝置已斷線: {addr}")


def ws_server_loop():
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("0.0.0.0", 81))
    srv.listen(10)
    print("[WS] WebSocket 伺服器已啟動於 ws://0.0.0.0:81")
    while True:
        conn, addr = srv.accept()
        threading.Thread(target=handle_ws_client, args=(conn, addr), daemon=True).start()


def esp32_physics_loop():
    last_print = 0.0
    last_bcast = 0.0
    dt = 0.016  # 60Hz 真實推力＋慣性滑行物理

    while True:
        now = time.time()

        # 500ms 斷線失控保護
        if state["last_packet_time"] > 0 and (now - state["last_packet_time"] > 0.5):
            state["target_throttle"] = 0
            state["target_steer"] = 0
            state["brake_force"] = 70
            state["is_braking"] = True

        # 1. 馬達 PWM 緩啟動 (保護原廠塑膠齒輪)
        if state["is_braking"]:
            state["current_throttle"] = 0
        elif state["current_throttle"] < state["target_throttle"]:
            state["current_throttle"] = min(state["current_throttle"] + 6, state["target_throttle"])
        elif state["current_throttle"] > state["target_throttle"]:
            state["current_throttle"] = max(state["current_throttle"] - 10, state["target_throttle"])

        # 2. 真實「油門＝推力、鬆油門＝慣性滑行、線性漸進煞車」物理模型
        volt_factor = max(0.75, state["volt"] / 7.8)
        spd = state["speed"]

        if state["is_braking"]:
            # 線性漸進煞車：輕踩柔和減速 (0.04/tick)，重踩全力煞停 (0.14/tick)，不再一按就瞬間定死
            decel = 0.02 + (state["brake_force"] / 100.0) * 0.125
            if abs(spd) <= decel:
                spd = 0.0
            else:
                spd -= math.copysign(decel, spd)
        else:
            # 油門推力 (加速度)
            thrust = (state["current_throttle"] / 100.0) * 0.165 * volt_factor
            spd += thrust

            # 空氣阻力 ＋ 齒輪/輪胎滾動阻力（放開油門時平滑慣性滑行，不會立刻卡死）
            drag = 0.010 * spd + 0.0017 * spd * abs(spd)
            spd -= drag

            # 靜態極微滾阻（讓車最終能乾淨停在 0）
            if state["current_throttle"] == 0:
                if abs(spd) < 0.018:
                    spd = 0.0
                else:
                    spd -= math.copysign(0.010, spd)

        # 限制極速 (倒車上限較慢)
        spd = max(-MAX_SPD * 0.55, min(MAX_SPD * volt_factor, spd))
        state["speed"] = spd

        # 轉向動態 (低速靈活、高速穩定)
        if abs(spd) > 0.05:
            dir_sign = 1.0 if spd >= 0 else -1.0
            turn_rate = (state["target_steer"] / 60.0) * 0.044 * min(1.0, abs(spd) / 1.4)
            state["angle"] += turn_rate * dir_sign

        nx = state["x"] + math.cos(state["angle"]) * spd
        ny = state["y"] + math.sin(state["angle"]) * spd

        # 外牆護欄邊界 (2400 x 1400)
        margin = 60.0
        if nx < margin or nx > WORLD_W - margin:
            nx = max(margin, min(WORLD_W - margin, nx))
            state["speed"] *= -0.25
        if ny < margin or ny > WORLD_H - margin:
            ny = max(margin, min(WORLD_H - margin, ny))
            state["speed"] *= -0.25

        state["x"] = nx
        state["y"] = ny
        state["kmh"] = round((abs(state["speed"]) / MAX_SPD) * 22.0, 1)

        # 3. 真實電流與瓦數模型 (1100mAh 2S 14500)
        amps = 0.22
        if state["tail_mode"] > 0 or state["is_braking"]:
            amps += 0.03
        amps += 0.12 * (state["floor_bright"] / 100.0)
        if abs(state["target_steer"]) > 5:
            amps += 0.15
        amps += 1.55 * (abs(state["current_throttle"]) / 100.0)
        state["amps"] = round(amps, 2)
        state["watts"] = round(amps * state["volt"], 1)

        volt_drop = (amps / 1.1) * (dt / 3600.0) * 2.0
        state["volt"] = max(6.40, state["volt"] - volt_drop)
        pct = max(0, min(100, int((state["volt"] - 6.40) / (8.40 - 6.40) * 100)))

        # 4. 30Hz 同步廣播
        if now - last_bcast >= 0.033:
            last_bcast = now
            frame = ws_encode(json.dumps({
                "t": "sim",
                "x": round(state["x"], 1),
                "y": round(state["y"], 1),
                "a": round(state["angle"], 3),
                "kmh": state["kmh"],
                "th": state["current_throttle"],
                "st": state["target_steer"],
                "brk": state["is_braking"],
                "tail": state["tail_mode"],
                "flr": state["floor_bright"],
                "volt": round(state["volt"], 1),
                "pct": pct,
                "amps": state["amps"],
                "w": state["watts"],
            }))
            with clients_lock:
                for c in list(clients):
                    try:
                        c.sendall(frame)
                    except Exception:
                        pass

        # 5. 終端機即時狀態
        if now - last_print >= 0.4:
            last_print = now
            mode_str = "[煞車]" if state["is_braking"] else ("[滑行]" if state["current_throttle"] == 0 and abs(spd) > 0.1 else "      ")
            print(
                f"\r[RB19] {state['kmh']:4.1f}km/h {mode_str} | {state['watts']:4.1f}W ({state['amps']:.2f}A) | "
                f"油門:{state['current_throttle']:4d}% | 轉向:{state['target_steer']:4d}% | {state['volt']:.2f}V   ",
                end="",
                flush=True,
            )

        time.sleep(dt)


class QuietHandler(http.server.SimpleHTTPRequestHandler):
    def log_message(self, format, *args):
        pass


if __name__ == "__main__":
    os.chdir(os.path.dirname(os.path.abspath(__file__)))
    threading.Thread(target=ws_server_loop, daemon=True).start()
    threading.Thread(target=esp32_physics_loop, daemon=True).start()
    socketserver.TCPServer.allow_reuse_address = True
    with socketserver.TCPServer(("0.0.0.0", 8080), QuietHandler) as httpd:
        print("=======================================================")
        print("[手機遙控器 (含 3D 車載 POV)] http://localhost:8080/index.html")
        print("[電腦外部大賽道視角模擬器]    http://localhost:8080/track.html")
        print("=======================================================")
        httpd.serve_forever()
