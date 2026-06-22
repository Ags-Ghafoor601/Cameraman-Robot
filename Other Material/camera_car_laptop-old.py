"""
=================================================================
AUTONOMOUS CAMERA CAR — ZERO LATENCY & STRICT LOCK VERSION
=================================================================
PURE WIFI ARCHITECTURE — NO SERIAL, NO USB, NO TX/RX
=================================================================
"""

import os
os.environ['KMP_DUPLICATE_LIB_OK'] = 'True'

import cv2
import socket
import time
import numpy as np
import threading

from collections import deque
from ultralytics import YOLO
from deep_sort_realtime.deepsort_tracker import DeepSort

# ===============================================================
# CONFIGURATION
# ===============================================================

ESP32_CAM_URL  = "http://10.205.197.165:81/stream"
ESP32_UDP_IP   = "10.205.197.12"
ESP32_UDP_PORT = 4210

# ===============================================================
# SETTINGS
# ===============================================================

FRAME_W, FRAME_H = 160, 120
FRAME_CX, FRAME_CY = FRAME_W // 2, FRAME_H // 2

PAN_CENTER, TILT_CENTER = 90, 90
PAN_MIN, PAN_MAX = 20, 160
TILT_MIN, TILT_MAX = 40, 140

SERVO_SMOOTH = 0.25
LOCK_STABLE_SECONDS = 0.4  # Strict confirm lock time

BASE_SPEED = 135   
MIN_SPEED  = 90    
MAX_SPEED  = 190

H_DEADZONE = 25  
V_DEADZONE = 20

TARGET_BBOX_W = 110
DIST_DEADZONE_OUT = 15 
DIST_DEADZONE_IN  = 6    

BBOX_SMOOTH = 0.3
SEND_INTERVAL = 0.05  # Real-time packet frequency (50ms)

# ===============================================================
# SENSOR SAFETY & BUFFER PROTECTION
# ===============================================================

sensor_data = {"F": 999, "L": 999, "R": 999}
OBSTACLE_FRONT = 30  # Increased safety margins
OBSTACLE_SIDE  = 20

# Real-time frame buffer management to avoid network lag
class FreshFrameStream:
    def __init__(self, url):
        self.cap = cv2.VideoCapture(url)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.ret = False
        self.frame = None
        self.running = True
        self.thread = threading.Thread(target=self._update, daemon=True)
        self.thread.start()

    def _update(self):
        while self.running:
            ret, frame = self.cap.read()
            if ret:
                self.ret = True
                self.frame = frame
            else:
                self.ret = False
            time.sleep(0.005) # Keep the pipeline breathing

    def read(self):
        return self.ret, self.frame

    def release(self):
        self.running = False
        self.cap.release()

# ===============================================================
# PID CONTROLLER
# ===============================================================

class PID:
    def __init__(self, Kp, Ki, Kd, limit=255):
        self.Kp, self.Ki, self.Kd = Kp, Ki, Kd
        self.limit = limit
        self._prev_error = 0
        self._integral = 0
        self._last_time = time.time()

    def compute(self, error):
        now = time.time()
        dt = max(now - self._last_time, 0.01)
        self._integral += error * dt
        self._integral = max(-self.limit, min(self.limit, self._integral))
        derivative = (error - self._prev_error) / dt
        output = (self.Kp * error + self.Ki * self._integral + self.Kd * derivative)
        output = max(-self.limit, min(self.limit, output))
        self._prev_error = error
        self._last_time = now
        return output

    def reset(self):
        self._prev_error = 0
        self._integral = 0

pid_turn     = PID(Kp=0.55, Ki=0.0, Kd=0.08, limit=50)
pid_distance = PID(Kp=0.6,  Ki=0.0,  Kd=0.12, limit=(MAX_SPEED - BASE_SPEED))

# ===============================================================
# UDP COMMUNICATION
# ===============================================================

class Comms:
    def __init__(self):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.settimeout(0.001)
        print(f"[UDP] Connected → {ESP32_UDP_IP}:{ESP32_UDP_PORT}")

    def send(self, cmd):
        try:
            self.sock.sendto((cmd + "\n").encode(), (ESP32_UDP_IP, ESP32_UDP_PORT))
        except:
            pass

    def receive_sensor_data(self):
        global sensor_data
        try:
            data, _ = self.sock.recvfrom(128)
            line = data.decode().strip()
            if line.startswith("DIST:"):
                parts = line[5:].split(",")
                for p in parts:
                    k, v = p.split("=")
                    sensor_data[k.strip()] = int(v.strip())
        except:
            pass

    def close(self):
        self.sock.close()

# ===============================================================
# SERVO CONTROL & MOVEMENT MANAGEMENT
# ===============================================================

pan_angle, tilt_angle = PAN_CENTER, TILT_CENTER

def update_servos(person_cx, person_cy):
    global pan_angle, tilt_angle
    error_x = person_cx - FRAME_CX
    error_y = person_cy - FRAME_CY

    if abs(error_x) < H_DEADZONE: target_pan = pan_angle
    else: target_pan = pan_angle + (error_x * 0.12)

    if abs(error_y) < V_DEADZONE: target_tilt = tilt_angle
    else: target_tilt = tilt_angle - (error_y * 0.12)

    target_pan = max(PAN_MIN, min(PAN_MAX, target_pan))
    target_tilt = max(TILT_MIN, min(TILT_MAX, target_tilt))

    pan_angle  = (SERVO_SMOOTH * target_pan)  + ((1.0 - SERVO_SMOOTH) * pan_angle)
    tilt_angle = (SERVO_SMOOTH * target_tilt) + ((1.0 - SERVO_SMOOTH) * tilt_angle)
    return int(pan_angle), int(tilt_angle)


dist_state = "OK"

def compute_command(person_cx, smoothed_bbox_w):
    global dist_state

    dist_f, dist_l, dist_r = sensor_data["F"], sensor_data["L"], sensor_data["R"]
    error_x = person_cx - FRAME_CX            
    error_d = smoothed_bbox_w - TARGET_BBOX_W  

    # CRITICAL WALL PROTECTION OVERRIDE
    if error_x > 0 and dist_r < OBSTACLE_SIDE: return "CMD:STOP,0,0"
    if error_x < 0 and dist_l < OBSTACLE_SIDE: return "CMD:STOP,0,0"

    # ---------- STATE TRANSITIONS ----------
    if dist_state == "OK":
        if error_d > DIST_DEADZONE_OUT: dist_state = "TOO_CLOSE"
        elif error_d < -DIST_DEADZONE_OUT: dist_state = "TOO_FAR"
    elif dist_state == "TOO_CLOSE":
        if error_d <= DIST_DEADZONE_IN: dist_state = "OK"
    elif dist_state == "TOO_FAR":
        if error_d >= -DIST_DEADZONE_IN: dist_state = "OK"

    # ---------- ACTIONS ----------
    if dist_state == "TOO_CLOSE":
        pid_turn.reset()
        out = pid_distance.compute(error_d)
        speed = max(MIN_SPEED, min(MAX_SPEED, int(BASE_SPEED + abs(out))))
        return f"CMD:BACKWARD,{speed},{speed}"

    if dist_state == "TOO_FAR":
        if dist_f < OBSTACLE_FRONT: return "CMD:STOP,0,0"
        out = pid_distance.compute(error_d)
        speed = max(MIN_SPEED, min(MAX_SPEED, int(BASE_SPEED + abs(out))))

        if abs(error_x) <= H_DEADZONE:
            return f"CMD:FORWARD,{speed},{speed}"

        turn_out = pid_turn.compute(error_x)
        left  = max(MIN_SPEED, min(MAX_SPEED, int(speed + turn_out)))
        right = max(MIN_SPEED, min(MAX_SPEED, int(speed - turn_out)))
        return f"CMD:FORWARD,{left},{right}"

    # DISTANCE OK -> CURVATURE TURNING
    if abs(error_x) <= H_DEADZONE:
        return "CMD:STOP,0,0"

    turn_out = pid_turn.compute(error_x)
    left_pwm  = max(MIN_SPEED, min(MAX_SPEED, int(BASE_SPEED + turn_out)))
    right_pwm = max(MIN_SPEED, min(MAX_SPEED, int(BASE_SPEED - turn_out)))
    return f"CMD:FORWARD,{left_pwm},{right_pwm}"

# ===============================================================
# MAIN PIPELINE
# ===============================================================

def main():
    global dist_state, TARGET_BBOX_W

    print("=== ZERO LATENCY HARD LOCK AUTONOMOUS CAR INITIATED ===")
    model = YOLO("yolov8n.pt", verbose=False)
    
    tracker = DeepSort(
        max_age=8,       # Forget lost targets immediately to prevent ghostly tracking
        n_init=3,        # Strict verification before locking 
        max_cosine_distance=0.25,
        nn_budget=80
    )

    comms = Comms()
    stream = FreshFrameStream(ESP32_CAM_URL)
    time.sleep(1.0) # Let the buffer stabilize

    locked_id = None
    lock_candidate = None
    lock_start_time = 0
    last_send_time = 0
    smoothed_bbox_w = float(TARGET_BBOX_W)

    while True:
        now = time.time()
        comms.receive_sensor_data()

        ret, frame = stream.read()
        if not ret or frame is None:
            cv2.waitKey(10)
            continue

        frame = cv2.resize(frame, (FRAME_W, FRAME_H))
        results = model(frame, classes=[0], verbose=False)[0]
        detections = []

        for box in results.boxes:
            conf = float(box.conf[0])
            if conf < 0.65: # STRICT CONFIDENCE FILTER: Prevents car locking onto furniture/walls
                continue
            x1, y1, x2, y2 = box.xyxy[0].tolist()
            detections.append(([x1, y1, x2 - x1, y2 - y1], conf, "person"))

        tracks = tracker.update_tracks(detections, frame=frame)
        confirmed_tracks = [t for t in tracks if t.is_confirmed()]

        if locked_id is not None:
            if not any(t.track_id == locked_id for t in confirmed_tracks):
                locked_id = None

        if locked_id is None:
            best, best_area = None, 0
            for t in confirmed_tracks:
                x1, y1, x2, y2 = t.to_ltrb()
                area = (x2 - x1) * (y2 - y1)
                if area > best_area:
                    best_area, best = area, t

            if best:
                if lock_candidate != best.track_id:
                    lock_candidate, lock_start_time = best.track_id, now
                if now - lock_start_time >= LOCK_STABLE_SECONDS:
                    locked_id = lock_candidate

        command = f"CMD:STOP,0,0,PAN:{PAN_CENTER},TILT:{TILT_CENTER}"

        locked_track = next((t for t in confirmed_tracks if t.track_id == locked_id), None)
        if locked_track:
            x1, y1, x2, y2 = locked_track.to_ltrb()
            person_cx = int((x1 + x2) / 2)
            person_cy = int((y1 + y2) / 2)
            bbox_w = int(x2 - x1)

            smoothed_bbox_w = (BBOX_SMOOTH * bbox_w) + ((1 - BBOX_SMOOTH) * smoothed_bbox_w)
            pan, tilt = update_servos(person_cx, person_cy)
            movement = compute_command(person_cx, smoothed_bbox_w)
            command = f"{movement},PAN:{pan},TILT:{tilt}"

            cv2.rectangle(frame, (int(x1), int(y1)), (int(x2), int(y2)), (0, 255, 0), 2)
            cv2.putText(frame, f"LOCKED:{locked_id}", (int(x1), int(y1) - 5), 1, 0.7, (0, 255, 0), 1)
        else:
            pid_turn.reset()
            pid_distance.reset()

        if now - last_send_time >= SEND_INTERVAL:
            comms.send(command)
            last_send_time = now

        cv2.imshow("AI Realtime Safety Lock", frame)
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'): break
        elif key == ord('c'):
            TARGET_BBOX_W = int(smoothed_bbox_w)
            print(f"Calibrated: {TARGET_BBOX_W}")

    comms.send(f"CMD:STOP,0,0,PAN:{PAN_CENTER},TILT:{TILT_CENTER}")
    stream.release()
    cv2.destroyAllWindows()
    comms.close()

if __name__ == "__main__":
    main()