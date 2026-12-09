"""
Ambulance priority system

  cameras  -> Roboflow ambulance model + red/blue light check   (which road?)
  ESP32 mic -> YAMNet siren / alarm detection                    (extra evidence)
  decision -> sends A / B / N to the ESP32 that runs the traffic lights

Run:  python ambulance_system.py
Quit: press Q in the video window.
"""
import os
import csv
import time
import threading
from collections import deque

import cv2
import numpy as np
from inference_sdk import InferenceHTTPClient

# ============================ SETTINGS ============================
SERIAL_PORT = "COM6"            # ESP32 port. Use None to test only the cameras.
BAUD = 921600

API_KEY = os.environ.get("ROBOFLOW_API_KEY", "PASTE_YOUR_NEW_API_KEY_HERE")
MODEL_ID = "ambulances-model/9"
CONFIDENCE_THRESHOLD = 0.50
INFER_INTERVAL = 2.0            # seconds between Roboflow requests
BOX_CONFIRM = 2                 # consecutive detections needed (1 = instant, 2 = safer)

# Camera numbers. The laptop's built-in camera is usually 0 and an external USB
# webcam is usually 1 (sometimes 2). Run  python list_cameras.py  to see which is which.
# One camera  -> [1]     left half of the picture = road A, right half = road B
# Two cameras -> [1, 2]  first = road A, second = road B
# Only the numbers listed here are ever opened, so the laptop camera (0) stays unused.
CAMERA_INDEXES = [1]

RED_PIXEL_THRESHOLD = 500
BLUE_PIXEL_THRESHOLD = 500
LIGHT_MEMORY = 2.0              # seconds: red and blue must both be seen within this time

SIREN_THRESHOLD = 0.30          # YAMNet score for siren/alarm/police
SIREN_HITS_NEEDED = 2
SIREN_MEMORY = 1.5              # seconds a siren detection stays valid

# Evidence points per road. A road gets priority when it reaches TRIGGER_POINTS.
POINTS_BOX = 2                  # Roboflow sees an ambulance on that road
POINTS_LIGHTS = 1               # red AND blue flashing lights on that road
POINTS_SIREN = 1                # siren heard (only counts if the road has visual evidence)
TRIGGER_POINTS = 2
HOLD_SECONDS = 6.0              # keep priority this long after the last detection
COMMAND_INTERVAL = 0.5          # how often the command is repeated to the ESP32
# ===================================================================

SAMPLES_WINDOW = 15600          # YAMNet: 0.975 s at 16 kHz
SAMPLES_HOP = 8000
PACKET_SAMPLES = 256
PACKET_BYTES = PACKET_SAMPLES * 2

CLIENT = InferenceHTTPClient(
    api_url="https://serverless.roboflow.com",
    api_key=API_KEY,
)

running = True
ser = None
audio = deque(maxlen=16000 * 5)
audio_lock = threading.Lock()
audio_count = {"n": 0}
siren = {"last": 0.0, "score": 0.0, "ready": False}


class Zone:
    """One road (A or B): its latest picture and all evidence collected for it."""

    def __init__(self, name):
        self.name = name
        self.image = None
        self.preds = []
        self.box_hits = 0
        self.red_px = 0
        self.blue_px = 0
        self.history = deque()
        self.box = False
        self.lights = False
        self.score = 0


ZONES = [Zone("1"), Zone("2")]   # road 1 = A on the ESP32, road 2 = B


# ---------------------------------------------------------------- serial
def open_serial():
    global ser
    if not SERIAL_PORT:
        print("SERIAL_PORT is None: cameras only (no siren detection, no traffic lights).")
        return
    try:
        import serial
        ser = serial.Serial(SERIAL_PORT, BAUD, timeout=1)
        ser.reset_input_buffer()
        print("ESP32 connected on", SERIAL_PORT)
    except Exception as e:
        ser = None
        print("Could not open", SERIAL_PORT, "->", e)
        print("Close the Arduino Serial Monitor and check the port. Running cameras only.")


def audio_reader():
    """Read audio packets from the ESP32 (AA 55 seq checksum + 256 samples)."""
    while running:
        if ser.read(1) != b"\xAA":
            continue
        b = ser.read(1)
        while b == b"\xAA":
            b = ser.read(1)
        if b != b"\x55":
            continue
        hdr = ser.read(2)
        data = ser.read(PACKET_BYTES)
        if len(hdr) < 2 or len(data) < PACKET_BYTES:
            continue
        chk = 0
        for x in data:
            chk ^= x
        if chk != hdr[1]:
            continue
        pcm = np.frombuffer(data, dtype="<i2")
        with audio_lock:
            audio.extend(pcm.tolist())
            audio_count["n"] += len(pcm)


def is_siren_name(name):
    n = name.lower()
    if "alarm clock" in n:
        return False
    return ("siren" in n or "emergency vehicle" in n or "alarm" in n
            or "police" in n or "ambulance" in n)


def siren_worker():
    """YAMNet: any siren, alarm or police sound counts as 'siren heard'."""
    try:
        import tensorflow as tf
        import tensorflow_hub as hub
        print("Loading YAMNet siren model (needs internet the first time)...")
        model = hub.load("https://tfhub.dev/google/yamnet/1")
        names = []
        with tf.io.gfile.GFile(model.class_map_path().numpy()) as f:
            for row in csv.DictReader(f):
                names.append(row["display_name"])
        idx = [i for i, n in enumerate(names) if is_siren_name(n)]
        siren["ready"] = True
        print("Siren model ready.")
    except Exception as e:
        print("Siren model failed to load:", e, "- continuing without siren detection.")
        return

    hits = 0
    last_n = 0
    while running:
        time.sleep(0.05)
        with audio_lock:
            if len(audio) < SAMPLES_WINDOW or audio_count["n"] - last_n < SAMPLES_HOP:
                continue
            last_n = audio_count["n"]
            win = np.array(list(audio)[-SAMPLES_WINDOW:], dtype=np.float32) / 32768.0
        scores, _, _ = model(win)
        s = float(scores.numpy().mean(axis=0)[idx].max())
        siren["score"] = s
        hits = hits + 1 if s >= SIREN_THRESHOLD else 0
        if hits >= SIREN_HITS_NEEDED:
            siren["last"] = time.time()


# ---------------------------------------------------------------- vision
def vision_worker():
    """Ask Roboflow about each road's latest picture (runs in the background)."""
    while running:
        for z in ZONES:
            img = z.image
            if img is None:
                continue
            try:
                result = CLIENT.infer(img, model_id=MODEL_ID)
                preds = [p for p in result.get("predictions", [])
                         if p["confidence"] >= CONFIDENCE_THRESHOLD]
            except Exception as e:
                print("Roboflow error:", e)
                preds = []
            z.preds = preds
            z.box_hits = z.box_hits + 1 if preds else 0
        time.sleep(INFER_INTERVAL)


def count_light_pixels(img):
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    red = cv2.bitwise_or(
        cv2.inRange(hsv, np.array([0, 100, 100]), np.array([10, 255, 255])),
        cv2.inRange(hsv, np.array([170, 100, 100]), np.array([180, 255, 255])),
    )
    blue = cv2.inRange(hsv, np.array([100, 100, 100]), np.array([130, 255, 255]))
    return cv2.countNonZero(red), cv2.countNonZero(blue)


def update_lights(z, now):
    z.red_px, z.blue_px = count_light_pixels(z.image)
    z.history.append((now, z.red_px > RED_PIXEL_THRESHOLD, z.blue_px > BLUE_PIXEL_THRESHOLD))
    while z.history and now - z.history[0][0] > LIGHT_MEMORY:
        z.history.popleft()
    z.lights = any(h[1] for h in z.history) and any(h[2] for h in z.history)


# ---------------------------------------------------------------- decision
def score_zones(zones, siren_active):
    for z in zones:
        z.box = z.box_hits >= BOX_CONFIRM
        visual = (POINTS_BOX if z.box else 0) + (POINTS_LIGHTS if z.lights else 0)
        z.score = visual + (POINTS_SIREN if (siren_active and visual > 0) else 0)


def choose_target(zones, current, hold_until, now):
    """Return (index of the road that gets priority or None, hold_until)."""
    ready = [i for i, z in enumerate(zones) if z.score >= TRIGGER_POINTS]
    if ready:
        top = max(zones[i].score for i in ready)
        tied = [i for i in ready if zones[i].score == top]
        chosen = current if current in tied else tied[0]
        return chosen, now + HOLD_SECONDS
    if current is not None and now < hold_until:
        return current, hold_until
    return None, hold_until


def send_command(target):
    if ser is None:
        return
    try:
        ser.write(b"N" if target is None else (b"A" if target == 0 else b"B"))
    except Exception as e:
        print("Serial write error:", e)


# ---------------------------------------------------------------- display
def fit_height(img, h):
    if img.shape[0] == h:
        return img
    w = int(img.shape[1] * h / img.shape[0])
    return cv2.resize(img, (w, h))


def draw_zone(z, target_index, index, offset_label):
    disp = z.image.copy()
    for p in z.preds:
        x1 = int(p["x"] - p["width"] / 2)
        y1 = int(p["y"] - p["height"] / 2)
        x2 = int(p["x"] + p["width"] / 2)
        y2 = int(p["y"] + p["height"] / 2)
        cv2.rectangle(disp, (x1, y1), (x2, y2), (0, 255, 0), 2)
        cv2.putText(disp, "Ambulance %.0f%%" % (p["confidence"] * 100),
                    (x1, max(y1 - 8, 20)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)

    priority = (target_index == index)
    border = (0, 0, 255) if priority else (90, 90, 90)
    cv2.rectangle(disp, (0, 0), (disp.shape[1] - 1, disp.shape[0] - 1), border, 4 if priority else 1)

    lines = [
        "ROAD %s%s" % (z.name, "  << PRIORITY" if priority else ""),
        "Ambulance: %s" % ("YES" if z.box else "no"),
        "Red/Blue lights: %s (%d/%d px)" % ("YES" if z.lights else "no", z.red_px, z.blue_px),
        "Evidence score: %d / %d" % (z.score, TRIGGER_POINTS),
    ]
    for k, text in enumerate(lines):
        cv2.putText(disp, text, (10, 24 + 24 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    (0, 0, 255) if (k == 0 and priority) else (255, 255, 255), 1)
    return disp


# ---------------------------------------------------------------- main
def open_cameras():
    caps = []
    # On Windows the DirectShow backend numbers cameras reliably.
    backend = cv2.CAP_DSHOW if os.name == "nt" else cv2.CAP_ANY
    for i in CAMERA_INDEXES:
        cap = cv2.VideoCapture(i, backend)
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        ok, _ = cap.read() if cap.isOpened() else (False, None)
        if not ok:
            print("Could not open camera number", i)
            print("Run  python list_cameras.py  to find the right number for your external webcam,")
            print("then put it in CAMERA_INDEXES at the top of this file.")
            cap.release()
            for c in caps:
                c.release()
            return None
        print("Opened camera number", i)
        caps.append(cap)
    return caps


def main():
    global running

    open_serial()
    caps = open_cameras()
    if not caps:
        return
    print("Camera mode:", "ONE camera split into road A | road B"
          if len(caps) == 1 else "TWO cameras (road A, road B)")

    if ser is not None:
        threading.Thread(target=audio_reader, daemon=True).start()
        threading.Thread(target=siren_worker, daemon=True).start()
    threading.Thread(target=vision_worker, daemon=True).start()

    current = None
    hold_until = 0.0
    last_cmd = 0.0
    print("\nSystem running. Press Q in the video window to quit.\n")

    try:
        while True:
            frames = []
            for cap in caps:
                ok, frame = cap.read()
                if not ok:
                    print("Camera frame error")
                    return
                frames.append(frame)

            if len(frames) == 1:
                w = frames[0].shape[1]
                images = [frames[0][:, : w // 2], frames[0][:, w // 2:]]
            else:
                images = frames[:2]

            now = time.time()
            for z, img in zip(ZONES, images):
                z.image = np.ascontiguousarray(img)
                update_lights(z, now)

            siren_active = (now - siren["last"]) < SIREN_MEMORY
            score_zones(ZONES, siren_active)
            previous = current
            current, hold_until = choose_target(ZONES, current, hold_until, now)
            if current != previous:
                print("PRIORITY ->", "none (normal timer)" if current is None
                      else "ROAD " + ZONES[current].name)

            if now - last_cmd >= COMMAND_INTERVAL:
                send_command(current)
                last_cmd = now

            h = max(z.image.shape[0] for z in ZONES)
            panels = [fit_height(draw_zone(z, current, i, ""), h) for i, z in enumerate(ZONES)]
            view = np.hstack(panels)

            if ser is None:
                audio_text = "Siren: no ESP32 connected"
            elif not siren["ready"]:
                audio_text = "Siren: model loading..."
            else:
                audio_text = "Siren: %s (score %.2f)" % ("HEARD" if siren_active else "no", siren["score"])
            status = ("AMBULANCE PRIORITY: ROAD %s" % ZONES[current].name) if current is not None \
                else "NORMAL TRAFFIC - lights on timer"
            cv2.putText(view, audio_text, (10, view.shape[0] - 40),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)
            cv2.putText(view, status, (10, view.shape[0] - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                        (0, 0, 255) if current is not None else (0, 255, 0), 2)

            cv2.imshow("AMBULANCE PRIORITY SYSTEM", view)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
    finally:
        running = False
        send_command(None)
        for cap in caps:
            cap.release()
        if ser is not None:
            time.sleep(0.2)
            ser.close()
        cv2.destroyAllWindows()
        print("System stopped. Traffic lights return to the normal timer.")


if __name__ == "__main__":
    main()
