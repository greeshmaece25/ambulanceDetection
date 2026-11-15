import time
import cv2
import serial
from ultralytics import YOLO

# ===================== SETTINGS =====================
STREAM_URL = "http://192.168.0.140:81/stream"
MODEL_PATH = r"D:\python_greeshma\ambulance\yolo26n.pt"
SERIAL_PORT = "COM7"
BAUD_RATE = 115200

# Prototype approximation: the pretrained model has no ambulance class and sees an
# ambulance as 'truck'. A normal truck or bus will ALSO trigger priority.
PRIORITY_CLASSES = {"truck", "bus"}

CONFIDENCE = 0.40         # ignore detections below 40 percent
CONFIRM_FRAMES = 3        # priority must be seen in 3 frames in a row before sending 'A'
RELEASE_SECONDS = 3.0     # no priority vehicle for 3 seconds before sending 'N'
HEARTBEAT_SECONDS = 1.0   # repeat the current command once per second (keeps ESP32 in sync)

SERIAL_TEST_ONLY = False  # True = skip camera/YOLO, just send A then N (for testing the ESP32)
# ====================================================


def open_serial():
    """Open COM7. Opening the port restarts the ESP32, so we wait for it to boot."""
    try:
        ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.1)
    except serial.SerialException as e:
        print(f"[ERROR] Cannot open {SERIAL_PORT}: {e}")
        print("        -> Close the Arduino Serial Monitor, check the COM port in Device Manager,")
        print("           and check the USB cable.")
        return None
    print(f"[SERIAL] Opened {SERIAL_PORT}. Waiting 3 seconds for the ESP32 to restart...")
    time.sleep(3)
    show_esp_messages(ser)
    return ser


def show_esp_messages(ser):
    """Print anything the ESP32 has sent back (this proves it is receiving commands)."""
    try:
        while ser.in_waiting > 0:
            line = ser.readline().decode(errors="ignore").strip()
            if line:
                print(f"   [ESP32] {line}")
    except serial.SerialException:
        pass


def send_command(ser, cmd):
    """Send 'A' or 'N'. Returns False if the serial port failed."""
    try:
        ser.write(cmd.encode() + b"\n")
        ser.flush()
        return True
    except (serial.SerialException, OSError) as e:
        print(f"[ERROR] Serial write failed: {e}")
        return False


def open_camera():
    cap = cv2.VideoCapture(STREAM_URL)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    return cap


def serial_test():
    """Test only the Python -> ESP32 serial link (no camera, no YOLO)."""
    ser = open_serial()
    if ser is None:
        return
    for cmd, label in (("A", "priority"), ("N", "normal")):
        print(f"[SERIAL TEST] Sending '{cmd}' ({label}) for 12 seconds...")
        end = time.time() + 12
        while time.time() < end:
            send_command(ser, cmd)
            time.sleep(1)
            show_esp_messages(ser)
    ser.close()
    print("[SERIAL TEST] Done.")


def main():
    if SERIAL_TEST_ONLY:
        serial_test()
        return

    print("[YOLO] Loading model...")
    model = YOLO(MODEL_PATH)

    ser = open_serial()
    if ser is None:
        print("[WARNING] Running WITHOUT serial. Detection will work but LEDs will not change.")

    cap = open_camera()
    if not cap.isOpened():
        print(f"[ERROR] Cannot open camera stream {STREAM_URL}")
        print("        -> Open it in a browser first. Close other tabs/scripts using the stream.")
        return

    priority_active = False      # True while we are telling the ESP32 'A'
    hit_frames = 0               # consecutive frames with a priority vehicle
    last_seen = 0.0              # last time a priority vehicle was seen
    last_sent = 0.0              # last time anything was sent
    last_serial_try = 0.0
    failed_reads = 0
    last_seen_text = ""
    status_text = "NORMAL TRAFFIC"

    if ser:
        send_command(ser, "N")
        print("[PYTHON] Sent initial command: N (normal traffic)")
        last_sent = time.time()

    print("[PYTHON] Running. Press 'q' in the video window to quit.")

    while True:
        ok, frame = cap.read()
        if not ok:
            failed_reads += 1
            print(f"[CAMERA] Could not read frame ({failed_reads})")
            if failed_reads >= 10:
                print("[CAMERA] Reconnecting to the stream...")
                cap.release()
                time.sleep(1)
                cap = open_camera()
                failed_reads = 0
            time.sleep(0.2)
            continue
        failed_reads = 0

        # ---- YOLO detection ----
        result = model(frame, conf=CONFIDENCE, verbose=False)[0]
        all_seen = []
        priority_found = []
        for box in result.boxes:
            name = model.names[int(box.cls[0])]
            conf = float(box.conf[0])
            all_seen.append(f"{name} {conf:.2f}")
            if name in PRIORITY_CLASSES:
                priority_found.append((name, conf))

        text = ", ".join(all_seen) if all_seen else "nothing"
        if text != last_seen_text:                       # print only when something changes
            print(f"[YOLO] sees: {text}")
            last_seen_text = text

        now = time.time()

        if priority_found:
            hit_frames += 1
            last_seen = now
        else:
            hit_frames = 0

        # ---- decide A or N ----
        if not priority_active and hit_frames >= CONFIRM_FRAMES:
            name, conf = max(priority_found, key=lambda x: x[1])
            priority_active = True
            print(f"[PYTHON] Priority vehicle confirmed: {name} ({conf:.2f}) -> sending A")
            if ser and send_command(ser, "A"):
                last_sent = now
        elif priority_active and (now - last_seen) > RELEASE_SECONDS:
            priority_active = False
            print(f"[PYTHON] No priority vehicle for {RELEASE_SECONDS:.0f} s -> sending N")
            if ser and send_command(ser, "N"):
                last_sent = now

        # ---- heartbeat: repeat current command once per second (quietly) ----
        if ser and now - last_sent >= HEARTBEAT_SECONDS:
            if not send_command(ser, "A" if priority_active else "N"):
                ser.close()
                ser = None
            last_sent = now

        # ---- try to reconnect serial if it was lost ----
        if ser is None and now - last_serial_try > 5:
            last_serial_try = now
            print("[SERIAL] Trying to reconnect...")
            ser = open_serial()

        if ser:
            show_esp_messages(ser)

        # ---- draw on the video window ----
        annotated = result.plot()
        if priority_active:
            status_text = "PRIORITY: SIGNAL A GREEN"
            color = (0, 0, 255)
        else:
            status_text = "NORMAL TRAFFIC"
            color = (0, 160, 0)
        detected = priority_found[0][0] if priority_found else "none"
        cv2.putText(annotated, f"Priority vehicle: {detected}", (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        cv2.putText(annotated, f"Signal: {status_text}", (10, 55),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)
        cv2.imshow("Ambulance Priority System", annotated)

        if cv2.waitKey(1) & 0xFF == ord("q"):
            break

    # ---- clean exit: always return lights to normal ----
    if ser:
        send_command(ser, "N")
        print("[PYTHON] Quit: sent N (normal traffic)")
        time.sleep(0.3)
        show_esp_messages(ser)
        ser.close()
    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()