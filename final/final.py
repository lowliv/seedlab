"""
This is the RaspberryPi component of the Final Demo.
The purpose is to find each ArUco marker, drive up to it, read the arrow beside it,
and turn left or right until the robot reaches the last marker.

To use, ensure the lcd and camera are properly connected to the pi. If no .pkl files are present, run getImages.py followed by calibration.py to generate them.
Place the robot 2 to 5 ft from the first marker and run the program.
Press q in the video window (or ctrl+c) to quit.
"""
import math
import struct
import pickle

import cv2
import numpy as np
from cv2 import aruco
from smbus2 import SMBus
import adafruit_character_lcd.character_lcd_rgb_i2c as character_lcd
import busio
import board
import time
import threading
import queue

# constants for the program
ARDUINO_ADDR = 8
MARKER_FT = 1.935 / 12
FOV_DEG = 53.5
TARGET_ID = 0
STOP_DIST_FT = 1.2
ALIGN_WAIT_S = 1.8
ALIGN_TOL_DEG = 4.0
ALIGN_STABLE_FRAMES = 4
ALIGN_CORRECT_INTERVAL_S = 0.15
TURN_WAIT_S = 2.0
ARROW_TIMEOUT_S = 3.0
ARROW_FRAC = 0.2
SHOW_VIDEO = True

# modes for communicating with the arduino
# angle is in degrees and distance is converted from feet to inches
MODE_GOTO = 0
MODE_TRACK = 1
MODE_SEARCH = 2
MODE_STOP = 3

# lcd instantiation
lcdI2c = busio.I2C(board.SCL, board.SDA)
lcd = character_lcd.Character_LCD_RGB_I2C(lcdI2c, 16, 2)
lcd.color = [255, 255, 255]

# lcd queue on separate thread
lcd_queue = queue.Queue(maxsize=1)
stop_event = threading.Event()

# gets msg from lcd queue
def lcd_worker():
    last = None

    while not stop_event.is_set():
        try:
            text = lcd_queue.get(timeout=0.1)
        except queue.Empty:
            continue

        if last == text:
            continue
        else:
            lcd.clear()
            lcd.message = text
            last = text

            time.sleep(0.5)

# writes to lcd from msg pulled from queue
def send_lcd(out):
    try:
        lcd_queue.put_nowait(out)
    except queue.Full:
        try:
            lcd_queue.get_nowait()
        except queue.Empty:
            pass

        try:
            lcd_queue.put_nowait(out)
        except queue.Full:
            pass

# starts lcd thread
lcd_thread = threading.Thread(target=lcd_worker, daemon=True)
lcd_thread.start()

# load camera calibration
with open("calibration.pkl", "rb") as f:
    cameraMatrix, distCoeffs = pickle.load(f)

cameraMatrix = cameraMatrix.copy()

i2c = SMBus(1)
cam = cv2.VideoCapture(0)
cam.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cam.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
cam.set(cv2.CAP_PROP_BUFFERSIZE, 1)

fps = cam.get(cv2.CAP_PROP_FPS)
print(f"Camera FPS: {fps}")

params = aruco.DetectorParameters()
params.minMarkerPerimeterRate = 0.001
detector = aruco.ArucoDetector(
    aruco.getPredefinedDictionary(aruco.DICT_6X6_50),
    params
)

fx_dist = cameraMatrix[0, 0]
cx = cameraMatrix[0, 2]


# sends one command to the arduino
def send_arduino(m, a, d):
    d = d * 12
    data = list(struct.pack("<ff", a, d))

    # retry if the i2c write fails
    for _ in range(3):
        try:
            i2c.write_i2c_block_data(ARDUINO_ADDR, m, data)
            return True
        except OSError:
            time.sleep(0.005)

    print("i2c write failed")
    return False


# gets a frame and corrects lens distortion
def grab():
    while True:
        ok, frame = cam.read()
        if ok:
            return cv2.undistort(frame, cameraMatrix, distCoeffs)


# shows the frame, q quits
def show(frame, text, c=None):
    if not SHOW_VIDEO:
        return

    h, w = frame.shape[:2]
    if c is not None:
        cv2.polylines(frame, [c.astype(np.int32)], True, (0, 255, 0), 2)

    cv2.line(frame, (w // 2, 0), (w // 2, h), (255, 0, 255), 1)
    cv2.putText(
        frame, text, (4, 14),
        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1
    )
    cv2.imshow("pi only", frame)

    if cv2.waitKey(1) & 0xFF == ord("q"):
        raise KeyboardInterrupt


# waits while continuing to pull camera frames
def wait(sec):
    t0 = time.time()
    while time.time() - t0 < sec:
        frame = grab()
        show(frame, "waiting")


# finds the closest marker with TARGET_ID
# returns angle, distance, and marker corners, or None if no marker is found
def get_marker(frame):
    corners, ids, _ = detector.detectMarkers(
        cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    )
    if ids is None:
        return None

    h, w = frame.shape[:2]
    fx_angle = (w / 2) / math.tan(math.radians(FOV_DEG / 2))

    best = None
    best_side = 0
    for corner, marker_id in zip(corners, ids.flatten()):
        if marker_id != TARGET_ID:
            continue

        c = corner.reshape(4, 2)
        side = np.mean([
            np.linalg.norm(c[k] - c[k - 1])
            for k in range(4)
        ])

        # biggest side is the closest marker
        if side > best_side:
            best = c
            best_side = side

    if best is None:
        return None

    u = best[:, 0].mean()
    angle = math.degrees(math.atan((cx - u) / fx_dist))
    dist = fx_angle * MARKER_FT / best_side

    return angle, dist, best


# checks for dark contrast beside the marker
def contrast_fraction(region):
    if region.size == 0 or min(region.shape[:2]) < 3:
        return 0.0
    gray = cv2.cvtColor(region, cv2.COLOR_BGR2GRAY)
    gray = cv2.GaussianBlur(gray, (3, 3), 0)
    paper = float(np.percentile(gray, 85))
    min_contrast = max(12.0, 0.12 * paper)
    otsu, _ = cv2.threshold(
        gray, 0, 255, cv2.THRESH_BINARY_INV | cv2.THRESH_OTSU
    )
    threshold = min(float(otsu), paper - min_contrast)
    return float(np.count_nonzero(gray <= threshold)) / gray.size


# reads the arrow beside the marker
# returns 90 for left, -90 for right, or None if no arrow is found
def read_arrow(frame, c):
    xA, yA, wA, hA = cv2.boundingRect(c)
    frame_h, frame_w = frame.shape[:2]
    y1 = max(0, yA + hA // 4)
    y2 = min(frame_h, yA + 3 * hA // 4)

    # gets the regions on either side of the marker
    if xA - wA < 0 or xA + 2 * wA > frame_w or y2 <= y1:
        return None
    left_reg = frame[y1:y2, xA - wA:xA]
    right_reg = frame[y1:y2, xA + wA:xA + 2 * wA]
    left_score = contrast_fraction(left_reg)
    right_score = contrast_fraction(right_reg)

    # checks which side has more contrast
    if left_score >= ARROW_FRAC and left_score - right_score >= 0.08:
        return 90
    if right_score >= ARROW_FRAC and right_score - left_score >= 0.08:
        return -90

    # checks arrow color if contrast is unclear
    green_hsv = cv2.cvtColor(left_reg, cv2.COLOR_BGR2HSV)
    red_hsv = cv2.cvtColor(right_reg, cv2.COLOR_BGR2HSV)

    green = cv2.inRange(green_hsv, (40, 65, 35), (90, 255, 255))
    # red wraps around the hue circle, so check both ends
    red = cv2.inRange(red_hsv, (0, 65, 35), (12, 255, 255)) | \
          cv2.inRange(red_hsv, (168, 65, 35), (180, 255, 255))

    if cv2.countNonZero(green) / green.size > ARROW_FRAC:
        return 90
    elif cv2.countNonZero(red) / red.size > ARROW_FRAC:
        return -90

    return None


markers_done = 0
angle = 360
dist = 0
final_msg = "STOPPED"

try:
    # start spinning to find the first marker
    send_arduino(MODE_SEARCH, angle, dist)
    print(f"Mode: {MODE_SEARCH}, angle: {angle}, dist: {dist}")

    # one pass through this loop = one marker
    while True:
        target = markers_done + 1

        # wait until the marker is visible
        if markers_done == 0:
            send_lcd("SEARCHING")
        else:
            send_lcd(f"LOOKING FOR\n#{target}")

        while True:
            frame = grab()
            m = get_marker(frame)
            show(frame, "searching", m[2] if m else None)
            if m is not None:
                break

        # point the robot at the marker
        print("Found marker!")
        angle, dist, c = m
        send_arduino(MODE_GOTO, angle, 0)
        print(f"Mode: {MODE_GOTO}, angle: {angle}, dist: 0")

        aligned_frames = 0
        last_correction = time.time()

        # align the marker before driving forward
        while aligned_frames < ALIGN_STABLE_FRAMES:
            frame = grab()
            m = get_marker(frame)

            if m is not None:
                angle, dist, c = m

                if abs(angle) <= ALIGN_TOL_DEG:
                    aligned_frames += 1
                else:
                    aligned_frames = 0

                    # correct the heading
                    if time.time() - last_correction >= ALIGN_CORRECT_INTERVAL_S:
                        send_arduino(MODE_GOTO, angle, 0)
                        print(f"Aligning: {angle:+.1f} deg")
                        last_correction = time.time()

                text = f"ALIGNING {angle:+.1f} deg"
            else:
                aligned_frames = 0
                text = "ALIGNING - NO MARKER"

            show(frame, text, m[2] if m else None)

        print(f"Aligned! Angle: {angle:+.1f} deg")

        # drive toward the marker
        while True:
            frame = grab()
            m = get_marker(frame)
            text = "NO MARKER"

            if m is not None:
                angle, dist, c = m
                text = f"{angle:+.1f} deg  {dist:.2f} ft"

                send_arduino(MODE_TRACK, angle, dist)
                print(f"Mode: {MODE_TRACK}, angle: {angle}, dist: {dist}")
                send_lcd(f"#{target} {angle:+.1f} deg\n{dist:.2f} ft")

                if dist < STOP_DIST_FT:
                    break
            else:
                send_lcd(f"#{target} NO MARKER")

            show(frame, text, m[2] if m else None)

        # stop at the marker and read the arrow
        markers_done += 1
        print("Close enough")
        send_lcd(f"ARRIVED #{markers_done}")

        turn = None
        pending_turn = None
        confirmed = 0
        t0 = time.time()
        while turn is None and time.time() - t0 < ARROW_TIMEOUT_S:
            send_arduino(MODE_STOP, 0, 0)
            frame = grab()
            m = get_marker(frame)
            candidate = read_arrow(frame, m[2]) if m is not None else None
            if candidate is None:
                pending_turn = None
                confirmed = 0
            elif candidate == pending_turn:
                confirmed += 1
            else:
                pending_turn = candidate
                confirmed = 1
            if confirmed >= 3:
                turn = pending_turn
            show(frame, "reading arrow", m[2] if m else None)

        # no arrow means this is the last marker
        if turn is None:
            print("No arrow, end of path")
            final_msg = f"DONE {markers_done} MARKERS"
            break

        # turn 90 degrees in the direction of the arrow
        print("Green detected" if turn > 0 else "Red detected")
        send_lcd(f"#{markers_done} {'LEFT' if turn > 0 else 'RIGHT'}")
        send_arduino(MODE_GOTO, turn, dist)
        print(f"Mode: {MODE_GOTO}, angle: {turn}, dist: {dist}")
        wait(TURN_WAIT_S)

except KeyboardInterrupt:
    print("Quit")

# close everything on termination
finally:
    send_arduino(MODE_STOP, 0, 0)
    stop_event.set()
    lcd_thread.join(timeout=1)
    lcd.clear()
    lcd.message = final_msg
    cam.release()
    cv2.destroyAllWindows()