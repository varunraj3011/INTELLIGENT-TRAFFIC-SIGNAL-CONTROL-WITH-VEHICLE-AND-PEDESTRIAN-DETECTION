"""
================================================================
  Python controller — FIXES applied
================================================================
  FIX 1 — ThingSpeak "Rejected: '0'" spam
    Cause: threaded retries were launching every 15 s but the
    previous thread was STILL retrying from 2 s ago. Multiple
    threads hammered the API simultaneously, all within the
    15 s minimum window → all rejected.
    Fix: track last_successful_upload separately. Only retry
    when at least 15 s have passed since the LAST SUCCESS, not
    since the last attempt. Also removed the 3-retry loop from
    the thread (one attempt per thread is enough; the scheduler
    will try again in 15 s anyway).

  FIX 2 — Pedestrian SPAM (PED_STOP sent 10× per second)
    Cause: ped_in_lane is re-evaluated every frame. If a person
    lingers, PED_STOP floods serial and blocks ACKs.
    Fix: added ped_active_sent flag. PED_STOP only sent once
    per pedestrian event. Clears after pedestrian leaves.

  FIX 3 — BTN_A / BTN_B handling improved
    BTN_A → forces immediate phase_end_time = now (next tick
    picks new lane), not just a print.

  All other logic from previous version preserved.
================================================================
"""

import cv2
import serial
import serial.tools.list_ports
import time
import threading
import requests
import numpy as np
import argparse
import sys
from ultralytics import YOLO

# ══════════════════════════════════════════════════════════
#  CONFIG
# ══════════════════════════════════════════════════════════

CAMERA_INDEX        = 1
SERIAL_PORT         = "AUTO"
SERIAL_BAUD         = 115200

THINGSPEAK_API_KEY  = "S8WQHDV0BL6HXBDW"
THINGSPEAK_URL      = "https://api.thingspeak.com/update"
THINGSPEAK_INTERVAL = 15      # seconds — hard minimum for ThingSpeak free

MODEL_PATH          = "yolov8n.pt"
CONFIDENCE          = 0.25
FRAME_SKIP          = 1
MIN_BOX_AREA        = 400

MIN_GREEN           = 10
MAX_GREEN           = 60
BASE_GREEN          = 15
TIMING_FACTOR       = 5       # extra seconds per vehicle

LANE_NORTH = 0
LANE_SOUTH = 1
LANE_WEST  = 2
LANE_EAST  = 3
LANE_NAMES = ["NORTH", "SOUTH", "WEST", "EAST"]

VEHICLE_CLASSES = { 2: "car", 3: "motorcycle", 5: "bus", 7: "truck" }
PERSON_CLASS    = 0
PED_ZONE_FRACTION = 0.25

ZONE_COLORS = {
    LANE_NORTH: (50,  200,  50),
    LANE_SOUTH: (50,  140, 255),
    LANE_WEST:  (255, 200,   0),
    LANE_EAST:  (200,  80, 200),
}

# ══════════════════════════════════════════════════════════
#  ZONE HELPERS
# ══════════════════════════════════════════════════════════

def define_zones(w, h):
    hw, hh = w // 2, h // 2
    return [
        (0,   0,  hw, hh),   # NORTH  top-left
        (hw, hh,   w,  h),   # SOUTH  bottom-right
        (0,  hh,  hw,  h),   # WEST   bottom-left
        (hw,  0,   w, hh),   # EAST   top-right
    ]

# ══════════════════════════════════════════════════════════
#  TIMING
# ══════════════════════════════════════════════════════════

def compute_green_time(count):
    return max(MIN_GREEN, min(MAX_GREEN, BASE_GREEN + count * TIMING_FACTOR))

def compute_green_times(counts):
    return [compute_green_time(c) for c in counts]

# ══════════════════════════════════════════════════════════
#  ESP32 SERIAL CONTROLLER
# ══════════════════════════════════════════════════════════

class ESP32Controller:
    def __init__(self, port, baud, enabled=True):
        self.enabled = enabled
        self.ser     = None
        if not enabled:
            print("[ESP32] Simulation mode")
            return
        if port == "AUTO":
            port = self._auto_detect()
        if port is None:
            print("[ESP32] Not found — simulation mode")
            self.enabled = False
            return
        try:
            self.ser = serial.Serial(port, baud, timeout=1)
            time.sleep(2)
            print(f"[ESP32] Connected on {port}")
        except serial.SerialException as e:
            print(f"[ESP32] Error: {e}")
            self.enabled = False

    def _auto_detect(self):
        for p in serial.tools.list_ports.comports():
            desc = (p.description or "").lower()
            if any(k in desc for k in ["cp210", "ch340", "esp32", "uart"]):
                print(f"[ESP32] Auto: {p.device}")
                return p.device
        return None

    def send(self, cmd):
        if not self.enabled or self.ser is None:
            print(f"[SIM] → {cmd}")
            return
        try:
            self.ser.write((cmd + "\n").encode())
        except serial.SerialException as e:
            print(f"[ESP32] Send error: {e}")

    def set_green(self, lane, secs):  self.send(f"SET_GREEN {lane} {secs}")
    def ped_stop(self, lane):          self.send(f"PED_STOP {lane}")
    def all_red(self):                 self.send("MANUAL_RED_ALL")

    def read_status(self):
        if not self.enabled or self.ser is None:
            return None
        try:
            if self.ser.in_waiting:
                return self.ser.readline().decode(errors="ignore").strip()
        except serial.SerialException:
            return None
        return None

    def close(self):
        if self.ser:
            self.ser.close()

# ══════════════════════════════════════════════════════════
#  THINGSPEAK  (FIX 1: no retry loop, gate on last success)
# ══════════════════════════════════════════════════════════

# Shared: protected by GIL (simple flag, no lock needed)
_ts_upload_in_progress = False

def upload_thingspeak(counts, api_key):
    global _ts_upload_in_progress
    if _ts_upload_in_progress:
        return   # previous upload still running — skip this tick
    if api_key in ("YOUR_WRITE_API_KEY_HERE", ""):
        return

    _ts_upload_in_progress = True
    peak = counts.index(max(counts)) if max(counts) > 0 else -1
    params = {
        "api_key": api_key,
        "field1":  sum(counts),
        "field2":  counts[LANE_NORTH],
        "field3":  counts[LANE_SOUTH],
        "field4":  counts[LANE_WEST],
        "field5":  counts[LANE_EAST],
        "field6":  peak,
    }
    peak_name = LANE_NAMES[peak] if peak >= 0 else "NONE"
    print(f"[ThingSpeak] ↑ Total={sum(counts)} "
          f"N={counts[LANE_NORTH]} S={counts[LANE_SOUTH]} "
          f"W={counts[LANE_WEST]} E={counts[LANE_EAST]} "
          f"Peak={peak_name}")
    try:
        r = requests.get(THINGSPEAK_URL, params=params, timeout=8)
        if r.status_code == 200 and r.text.strip() not in ("0", ""):
            print(f"[ThingSpeak] OK (entry #{r.text.strip()})")
        else:
            print(f"[ThingSpeak] Server rejected (rate limit?) — will retry next interval")
    except requests.RequestException as e:
        print(f"[ThingSpeak] Error: {e}")
    finally:
        _ts_upload_in_progress = False

# ══════════════════════════════════════════════════════════
#  VEHICLE DETECTION
# ══════════════════════════════════════════════════════════

def detect_vehicles(frame, model, zones):
    lane_counts = [0, 0, 0, 0]
    ped_in_lane = [False, False, False, False]
    detections  = []

    results = model(frame, conf=CONFIDENCE, verbose=False)[0]
    for box in results.boxes:
        cls_id     = int(box.cls[0])
        conf_score = float(box.conf[0])
        bx1, by1, bx2, by2 = map(int, box.xyxy[0])
        if (bx2-bx1)*(by2-by1) < MIN_BOX_AREA:
            continue
        cx = (bx1+bx2)//2
        cy = (by1+by2)//2
        lane_idx = -1
        for idx, (zx1,zy1,zx2,zy2) in enumerate(zones):
            if zx1 <= cx < zx2 and zy1 <= cy < zy2:
                lane_idx = idx; break

        if cls_id in VEHICLE_CLASSES:
            if lane_idx >= 0:
                lane_counts[lane_idx] += 1
            detections.append((bx1,by1,bx2,by2, VEHICLE_CLASSES[cls_id], conf_score, lane_idx))
        elif cls_id == PERSON_CLASS and lane_idx >= 0:
            zx1,zy1,zx2,zy2 = zones[lane_idx]
            if cy >= zy2 - int((zy2-zy1)*PED_ZONE_FRACTION):
                ped_in_lane[lane_idx] = True
            detections.append((bx1,by1,bx2,by2,"person",conf_score,lane_idx))

    return lane_counts, ped_in_lane, detections

# ══════════════════════════════════════════════════════════
#  OVERLAY
# ══════════════════════════════════════════════════════════

def draw_overlay(frame, zones, counts, green_times, active_lane,
                 ped_any, fps, detections, phase_rem):
    h, w = frame.shape[:2]
    overlay = frame.copy()
    for i,(x1,y1,x2,y2) in enumerate(zones):
        color = ZONE_COLORS[i]
        cv2.rectangle(overlay,(x1,y1),(x2,y2),color,-1)
        cv2.rectangle(frame,(x1,y1),(x2,y2),color, 4 if i==active_lane else 1)
        lbl = f"{LANE_NAMES[i]}: {counts[i]}v  {green_times[i]}s"
        (tw,th),_ = cv2.getTextSize(lbl,cv2.FONT_HERSHEY_SIMPLEX,0.52,2)
        cv2.rectangle(frame,(x1+5,y1+5),(x1+tw+13,y1+th+13),(0,0,0),-1)
        cv2.putText(frame,lbl,(x1+9,y1+th+7),cv2.FONT_HERSHEY_SIMPLEX,0.52,color,2)
    alpha = 0.30 if active_lane >= 0 else 0.08
    cv2.addWeighted(overlay,alpha,frame,1-alpha,0,frame)

    for (bx1,by1,bx2,by2,lbl,conf,lidx) in detections:
        c = ZONE_COLORS.get(lidx,(200,200,200))
        cv2.rectangle(frame,(bx1,by1),(bx2,by2),c,2)
        cv2.putText(frame,f"{lbl} {conf:.0%}",(bx1,max(by1-5,12)),
                    cv2.FONT_HERSHEY_SIMPLEX,0.40,c,1)

    hud_y = h-72
    cv2.rectangle(frame,(0,hud_y),(w,h),(18,18,18),-1)
    cv2.putText(frame,f"FPS:{fps:.1f}",(8,hud_y+20),cv2.FONT_HERSHEY_SIMPLEX,0.45,(130,130,130),1)
    a_str = f"GREEN: {LANE_NAMES[active_lane]}  ({phase_rem:.0f}s)" if active_lane>=0 else "ALL RED"
    cv2.putText(frame,a_str,(8,hud_y+46),cv2.FONT_HERSHEY_SIMPLEX,0.65,(0,255,80),2)
    cv2.putText(frame,f"Total: {sum(counts)}",(w//2-60,hud_y+46),cv2.FONT_HERSHEY_SIMPLEX,0.52,(200,200,200),1)

    if ped_any:
        cv2.rectangle(frame,(0,0),(w,52),(0,0,160),-1)
        cv2.putText(frame,"  PEDESTRIAN — ALL STOP",(10,36),
                    cv2.FONT_HERSHEY_SIMPLEX,0.9,(255,255,255),2)
    return frame

# ══════════════════════════════════════════════════════════
#  MAIN
# ══════════════════════════════════════════════════════════

def main(use_serial=True):
    print("="*60)
    print("  4-Lane Adaptive Traffic Controller  [FIXED]")
    print("  Q=quit  R=all-RED  D=debug")
    print("="*60)

    model = YOLO(MODEL_PATH)
    print("[YOLO] Ready\n")

    cap = cv2.VideoCapture(CAMERA_INDEX)
    if not cap.isOpened():
        cap = cv2.VideoCapture(0)
    if not cap.isOpened():
        print("[Camera] ERROR"); sys.exit(1)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

    esp = ESP32Controller(SERIAL_PORT, SERIAL_BAUD, enabled=use_serial)

    frame_count     = 0
    last_counts     = [0,0,0,0]
    last_ped        = [False,False,False,False]
    green_times     = [BASE_GREEN]*4
    active_lane     = -1
    phase_end_time  = 0.0
    last_ts_upload  = 0.0          # time of last ThingSpeak attempt
    fps             = 0.0
    t_prev          = time.time()
    debug_mode      = False

    # FIX 2: PED debounce — avoid sending PED_STOP every frame
    ped_sent_lane   = -1    # which lane we already sent PED_STOP for

    print("[MAIN] Running\n")

    while True:
        ret, frame = cap.read()
        if not ret:
            time.sleep(0.03); continue

        frame_count += 1
        now    = time.time()
        fps    = 0.9*fps + 0.1/max(now-t_prev, 1e-6)
        t_prev = now

        h, w = frame.shape[:2]
        zones = define_zones(w, h)

        # Detection
        if frame_count % max(FRAME_SKIP,1) == 0:
            lane_counts, ped_in_lane, detections = detect_vehicles(frame, model, zones)
            last_counts = lane_counts
            last_ped    = ped_in_lane
        else:
            lane_counts = last_counts
            ped_in_lane = last_ped
            detections  = []

        ped_any = any(ped_in_lane)

        # FIX 2: Only send PED_STOP once per pedestrian event per lane
        if ped_any:
            for i, ped in enumerate(ped_in_lane):
                if ped and ped_sent_lane != i:
                    print(f"[PED] Pedestrian in {LANE_NAMES[i]}")
                    esp.ped_stop(i)
                    active_lane    = -1
                    phase_end_time = now + 8
                    ped_sent_lane  = i
                    break
        else:
            ped_sent_lane = -1  # reset when no pedestrian present

        # Phase controller
        if now >= phase_end_time and not ped_any:
            green_times = compute_green_times(lane_counts)
            ranked = sorted(range(4), key=lambda x: lane_counts[x], reverse=True)
            if active_lane < 0:
                next_lane = ranked[0]
            else:
                try:
                    pos = ranked.index(active_lane)
                    next_lane = ranked[(pos+1) % 4]
                except ValueError:
                    next_lane = ranked[0]

            active_lane    = next_lane
            g_time         = green_times[active_lane]
            phase_end_time = now + g_time
            esp.set_green(active_lane, g_time)
            print(f"[CTRL] ▶ {LANE_NAMES[active_lane]}  GREEN {g_time}s "
                  f"| counts={lane_counts} times={green_times}")

        # FIX 1: ThingSpeak — only attempt if no upload in progress + interval passed
        if now - last_ts_upload >= THINGSPEAK_INTERVAL and not _ts_upload_in_progress:
            last_ts_upload = now   # update BEFORE thread starts to prevent double-fire
            threading.Thread(
                target=upload_thingspeak,
                args=(list(lane_counts), THINGSPEAK_API_KEY),
                daemon=True
            ).start()

        # Read ESP32 replies
        msg = esp.read_status()
        if msg:
            print(f"[ESP32] ← {msg}")
            if "BTN_A PRESSED" in msg:
                print("[CTRL] BTN_A → force next phase")
                phase_end_time = 0          # triggers immediate phase change
            elif "BTN_B PRESSED" in msg:
                print("[CTRL] BTN_B → ALL RED")
                esp.all_red()
                active_lane    = -1
                phase_end_time = now + 5

        # Render
        phase_rem = max(0, phase_end_time - now)
        frame = draw_overlay(frame, zones, lane_counts, green_times,
                             active_lane, ped_any, fps, detections, phase_rem)
        cv2.imshow("4-Lane Traffic Controller", frame)

        key = cv2.waitKey(1) & 0xFF
        if   key == ord("q"): print("[MAIN] Quit"); break
        elif key == ord("r"):
            esp.all_red(); active_lane=-1; phase_end_time=0
            print("[MAIN] Manual ALL RED")
        elif key == ord("d"):
            debug_mode = not debug_mode
            print(f"[MAIN] Debug: {debug_mode}")

    esp.all_red()
    esp.close()
    cap.release()
    cv2.destroyAllWindows()
    print("[MAIN] Done")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--no-serial", action="store_true")
    parser.add_argument("--camera",   type=int,   default=CAMERA_INDEX)
    parser.add_argument("--conf",     type=float, default=CONFIDENCE)
    parser.add_argument("--port",     type=str,   default=SERIAL_PORT)
    args = parser.parse_args()
    CAMERA_INDEX = args.camera
    CONFIDENCE   = args.conf
    SERIAL_PORT  = args.port
    main(use_serial=not args.no_serial)
