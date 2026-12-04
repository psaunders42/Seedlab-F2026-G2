"""Final demo vision (Raspberry Pi side).

Finds every ArUco marker with ID 0 in each camera frame, measures the bearing
and horizontal range from the camera to each one, reads the arrow beside it,
and sends the closest few to the Arduino over I2C. The Arduino decides which
marker is the next one on the path (it knows where the robot has been).

I2C packet: write_i2c_block_data(ARD_ADDR, CMD_FRAME, data) with 20 data bytes
  data[0]       seq      frame counter, wraps at 256
  data[1]       count    markers in this frame, 0..MAX_REPORTED
  data[2..19]   up to MAX_REPORTED markers, closest first, 6 bytes each,
                zero padded when fewer markers are seen:
                  angle_lo, angle_hi   int16  degrees*100, positive = marker is LEFT
                  range_lo, range_hi   uint16 inches*10, camera to marker (horizontal)
                  arrow                0 unknown/none, 1 left, 2 right
                  yaw                  int8 degrees: direction "into" the card relative to
                                       the camera axis, positive = LEFT; -128 = unknown
                                       (only trustworthy up close, ~30 in or less)

Run on the robot:   python3 final_demo.py
Bench, no robot:    python3 final_demo.py --no-i2c --no-lcd
Headless demo run:  python3 final_demo.py --headless
"""
import argparse
import csv
import pickle
import queue
import threading
import time
from collections import namedtuple

import cv2
import cv2.aruco as aruco
import numpy as np

# ---------------- Course and camera ----------------
TARGET_ID = 0
ARUCO_DICT = aruco.DICT_6X6_50
MARKER_SIZE_IN = 2.0        # outer black square width, not the white margin
RANGE_SCALE = 1.0           # multiply ranges by this; set from tools/range_check.py
CALIBRATION_FILE = "calibration_improved.pkl"
FRAME_SIZE = (1280, 720)    # must match the calibration

# ---------------- Link to the Arduino ----------------
ARD_ADDR = 8
CMD_FRAME = 0x04
MAX_REPORTED = 3
BYTES_PER_MARKER = 6
PACKET_DATA_LEN = 2 + BYTES_PER_MARKER * MAX_REPORTED
YAW_UNKNOWN = -128
MAX_RANGE_IN = 240.0        # drop detections reported farther than this (bad corners)
SEND_MIN_PERIOD_S = 0.1     # 10 packets/s, the rate the Demo 2 link ran at reliably
PREVIEW_PERIOD_S = 0.1      # redraw the preview window at most 10 times a second

# ---------------- Arrow reading ----------------
ARROW_NONE, ARROW_LEFT, ARROW_RIGHT = 0, 1, 2
ARROW_NAMES = {ARROW_NONE: "-", ARROW_LEFT: "LEFT", ARROW_RIGHT: "RIGHT"}
# "color": green = left, red = right (the course convention)
# "shape": which end of the colored blob is the arrowhead
# "color_then_shape": color, and shape only when the color is unclear
ARROW_MODE = "color_then_shape"
# Search window on each side of the marker, in marker widths from its center
ARROW_X_NEAR, ARROW_X_FAR = 0.6, 3.0
ARROW_Y_HALF = 0.7
ARROW_MIN_PIXELS = 15
ARROW_MIN_FRACTION = 0.03   # of the search-window area
ARROW_COLOR_RATIO = 1.5     # winning color needs this many times the other color
# HSV thresholds (OpenCV hue runs 0..180). Re-tune with tools/hsv_tuner.py
# under the demo-room lights.
GREEN_LO, GREEN_HI = (40, 80, 50), (85, 255, 255)
RED1_LO, RED1_HI = (0, 100, 70), (10, 255, 255)
RED2_LO, RED2_HI = (170, 100, 70), (180, 255, 255)
INK_SAT_MIN, INK_VAL_MIN = 80, 50   # any saturated color counts as ink for shape reading
SHAPE_MIN_ASPECT = 1.0              # blob must be at least as wide as tall
SHAPE_HEAD_RATIO = 1.3              # arrowhead end must be this much taller than the tail end

Detection = namedtuple("Detection", "angle_deg range_in arrow yaw_deg center side_px corners")


# ---------------- Geometry ----------------
def target_only_dictionary():
    """The 6x6 dictionary cut down to the one marker we use (ID 0).

    Matching each candidate square against 1 pattern instead of 50 makes detection
    noticeably faster. The error-correction limit is copied from the full dictionary,
    so an ID 0 marker must match just as closely as before. Falls back to the full
    dictionary on OpenCV versions that can't build a custom one.
    """
    full = aruco.getPredefinedDictionary(ARUCO_DICT)
    try:
        return aruco.Dictionary(full.bytesList[TARGET_ID:TARGET_ID + 1], full.markerSize,
                                full.maxCorrectionBits), 0
    except Exception:
        pass
    try:
        full.bytesList = full.bytesList[TARGET_ID:TARGET_ID + 1]  # older OpenCV
        return full, 0
    except Exception:
        print("Note: this OpenCV can't make a single-marker dictionary; using all 50 IDs")
        return aruco.getPredefinedDictionary(ARUCO_DICT), TARGET_ID


def make_detector():
    """ArUco detector for ID 0 only, on both old (<4.7) and new OpenCV.

    The returned function gives (corners, ids, rejected) with ids already in the
    original numbering, so the rest of the code still checks for TARGET_ID.
    """
    dictionary, id_offset = target_only_dictionary()
    if hasattr(aruco, "DetectorParameters"):
        params = aruco.DetectorParameters()
    else:
        params = aruco.DetectorParameters_create()
    params.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX
    # Two adaptive-threshold passes (window 7 and 23 px) instead of the default three:
    # ~35% less detection time, still finds a 2 in marker past 7 ft at 1280x720.
    params.adaptiveThreshWinSizeMin = 7
    params.adaptiveThreshWinSizeMax = 23
    params.adaptiveThreshWinSizeStep = 16
    if hasattr(aruco, "ArucoDetector"):
        detector = aruco.ArucoDetector(dictionary, params)
        raw = detector.detectMarkers
    else:
        raw = lambda gray: aruco.detectMarkers(gray, dictionary, parameters=params)  # noqa: E731
    if id_offset == TARGET_ID:
        return raw  # full dictionary: ids are already right

    def detect(gray):
        corners, ids, rejected = raw(gray)
        if ids is not None:
            ids = ids + TARGET_ID  # single-marker dictionary reports index 0
        return corners, ids, rejected
    return detect


def measure_marker(corners, camera_matrix, dist_coeffs):
    """Bearing, range and card yaw for one marker, or None if the corners are bad.

    angle_deg  bearing from the camera axis, positive = left
    range_in   horizontal distance camera -> marker center
    yaw_deg    direction pointing "into" the card, relative to the camera axis,
               positive = left (0 when the camera looks at the card square on)

    Range uses the two most vertical edges: with a level camera and an upright
    card, a vertical edge keeps its length when the card is seen at an angle,
    while the horizontal edges shrink. The two vertical edges also give the
    depth of each side of the card, which is where the yaw comes from.
    """
    raw = np.asarray(corners, dtype=np.float32).reshape(4, 2)
    pts = raw.reshape(-1, 1, 2)
    rays = cv2.undistortPoints(pts, camera_matrix, dist_coeffs).reshape(-1, 2)
    ray_x = float(rays[:, 0].mean())
    angle_deg = float(np.degrees(np.arctan2(-ray_x, 1.0)))

    undist = cv2.undistortPoints(pts, camera_matrix, dist_coeffs,
                                 P=camera_matrix).reshape(-1, 2)
    edges = [(undist[i], undist[(i + 1) % 4]) for i in range(4)]
    vert = [abs(b[1] - a[1]) / (np.linalg.norm(b - a) + 1e-9) for a, b in edges]
    pair = (0, 2) if vert[0] + vert[2] >= vert[1] + vert[3] else (1, 3)
    fx, fy = float(camera_matrix[0, 0]), float(camera_matrix[1, 1])
    cx = float(camera_matrix[0, 2])
    sides = []
    for i in pair:
        a, b = edges[i]
        length = float(np.linalg.norm(b - a))
        if not np.isfinite(length) or length <= 1.0:
            return None
        z = fy * MARKER_SIZE_IN / length
        x = (float(a[0] + b[0]) / 2.0 - cx) / fx * z
        sides.append((x, z, length))
    side_px = (sides[0][2] + sides[1][2]) / 2.0
    depth_in = fy * MARKER_SIZE_IN / side_px
    range_in = RANGE_SCALE * depth_in * float(np.hypot(1.0, ray_x))

    (xl, zl, _), (xr, zr, _) = sorted(sides)  # left edge first
    width = float(np.hypot(xr - xl, zr - zl))
    yaw_deg = None
    if abs(width - MARKER_SIZE_IN) < 0.3 * MARKER_SIZE_IN:
        yaw_deg = float(np.degrees(np.arctan2(zr - zl, xr - xl)))

    raw_side_px = float(np.mean([np.linalg.norm(raw[(i + 1) % 4] - raw[i])
                                 for i in range(4)]))
    return angle_deg, range_in, yaw_deg, raw_side_px


# ---------------- Arrow ----------------
def arrow_windows(center, side_px, frame_shape):
    """Search rectangles (x0, y0, x1, y1) left and right of the marker."""
    h, w = frame_shape[:2]
    cx, cy = center
    y0 = int(max(0, min(h, cy - ARROW_Y_HALF * side_px)))
    y1 = int(max(0, min(h, cy + ARROW_Y_HALF * side_px)))
    windows = []
    for direction in (-1, 1):
        xa = cx + direction * ARROW_X_NEAR * side_px
        xb = cx + direction * ARROW_X_FAR * side_px
        x0 = int(max(0, min(w, min(xa, xb))))
        x1 = int(max(0, min(w, max(xa, xb))))
        if x1 - x0 >= 4 and y1 - y0 >= 4:
            windows.append((x0, y0, x1, y1))
    return windows


def largest_blob(mask):
    """Filled mask of the largest connected blob, cropped to its bounding box."""
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    biggest = max(contours, key=cv2.contourArea)
    if cv2.contourArea(biggest) < ARROW_MIN_PIXELS:
        return None
    x, y, w, h = cv2.boundingRect(biggest)
    blob = np.zeros((h, w), np.uint8)
    shifted = (biggest - np.array([x, y], dtype=biggest.dtype)).astype(np.int32)
    cv2.drawContours(blob, [shifted], -1, 255, thickness=-1)
    return blob


def shape_direction(blob):
    """Which way a horizontal arrow points: the head end has the tallest columns."""
    if blob is None:
        return ARROW_NONE
    h, w = blob.shape
    if w < 6 or w < SHAPE_MIN_ASPECT * h:
        return ARROW_NONE
    cols = (blob > 0).sum(axis=0).astype(float)
    half = w // 2
    left = np.percentile(cols[:half], 90)
    right = np.percentile(cols[w - half:], 90)
    if right >= SHAPE_HEAD_RATIO * max(left, 1.0):
        return ARROW_RIGHT
    if left >= SHAPE_HEAD_RATIO * max(right, 1.0):
        return ARROW_LEFT
    return ARROW_NONE


def classify_arrow(frame, corners, mode=None):
    """ARROW_LEFT, ARROW_RIGHT or ARROW_NONE for the card around one marker."""
    mode = mode or ARROW_MODE
    raw = np.asarray(corners, dtype=np.float32).reshape(4, 2)
    center = raw.mean(axis=0)
    side = float(np.mean([np.linalg.norm(raw[(i + 1) % 4] - raw[i]) for i in range(4)]))
    green = red = total = 0
    best_blob, best_area = None, 0
    for x0, y0, x1, y1 in arrow_windows(center, side, frame.shape):
        hsv = cv2.cvtColor(frame[y0:y1, x0:x1], cv2.COLOR_BGR2HSV)
        g = cv2.inRange(hsv, GREEN_LO, GREEN_HI)
        r = cv2.bitwise_or(cv2.inRange(hsv, RED1_LO, RED1_HI),
                           cv2.inRange(hsv, RED2_LO, RED2_HI))
        green += cv2.countNonZero(g)
        red += cv2.countNonZero(r)
        total += (x1 - x0) * (y1 - y0)
        if mode != "color":
            ink = cv2.inRange(hsv, (0, INK_SAT_MIN, INK_VAL_MIN), (180, 255, 255))
            blob = largest_blob(ink)
            if blob is not None and cv2.countNonZero(blob) > best_area:
                best_blob, best_area = blob, cv2.countNonZero(blob)

    color = ARROW_NONE
    minimum = max(ARROW_MIN_PIXELS, ARROW_MIN_FRACTION * total)
    if green >= minimum and green > ARROW_COLOR_RATIO * red:
        color = ARROW_LEFT
    elif red >= minimum and red > ARROW_COLOR_RATIO * green:
        color = ARROW_RIGHT
    if mode == "color":
        return color
    shape = shape_direction(best_blob)
    if mode == "shape":
        return shape
    return color if color != ARROW_NONE else shape


# ---------------- One frame ----------------
def find_markers(frame, detect, camera_matrix, dist_coeffs):
    """All target markers in the frame, closest first."""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = detect(gray)
    found = []
    if ids is None:
        return found
    for outline, marker_id in zip(corners, np.asarray(ids).flatten()):
        if int(marker_id) != TARGET_ID:
            continue
        measured = measure_marker(outline, camera_matrix, dist_coeffs)
        if measured is None:
            continue
        angle_deg, range_in, yaw_deg, side_px = measured
        if not (np.isfinite(angle_deg) and np.isfinite(range_in)):
            continue
        if not 0.0 < range_in <= MAX_RANGE_IN:
            continue
        arrow = classify_arrow(frame, outline)
        center = outline.reshape(4, 2).mean(axis=0)
        found.append(Detection(angle_deg, range_in, arrow, yaw_deg, center, side_px, outline))
    found.sort(key=lambda d: d.range_in)
    return found


def build_packet(seq, detections):
    """PACKET_DATA_LEN bytes for write_i2c_block_data (see the module docstring)."""
    shown = detections[:MAX_REPORTED]
    data = [seq & 0xFF, len(shown)]
    for det in shown:
        a = max(-32768, min(32767, int(round(det.angle_deg * 100))))
        r = max(1, min(65535, int(round(det.range_in * 10))))
        y = YAW_UNKNOWN
        if det.yaw_deg is not None and np.isfinite(det.yaw_deg):
            y = max(-127, min(127, int(round(det.yaw_deg))))
        data += [a & 0xFF, (a >> 8) & 0xFF, r & 0xFF, (r >> 8) & 0xFF,
                 int(det.arrow), y & 0xFF]
    data += [0] * (PACKET_DATA_LEN - len(data))
    return data


# ---------------- Hardware ----------------
class LatestFrameCamera:
    """Reads the camera on its own thread and keeps only the newest frame, so the
    main loop never processes a frame that sat in the driver's buffer. That
    keeps the delay the Arduino has to wait out after each move short."""

    def __init__(self, device, size=FRAME_SIZE, fps=30):
        if isinstance(device, str) and device.isdigit():
            device = int(device)
        if isinstance(device, str):
            self.cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
        else:
            self.cap = cv2.VideoCapture(device)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, size[0])
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, size[1])
        self.cap.set(cv2.CAP_PROP_FPS, fps)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not self.cap.isOpened():
            raise RuntimeError(f"Could not open camera {device}")
        self.size = (int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH)),
                     int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
        self._cond = threading.Condition()
        self._frame, self._stamp, self._seq = None, 0.0, 0
        self.failed = False
        self._running = True
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self):
        while self._running:
            ok, frame = self.cap.read()
            stamp = time.monotonic()
            with self._cond:
                if not ok:
                    self.failed = True
                    self._cond.notify_all()
                    return
                self._frame, self._stamp = frame, stamp
                self._seq += 1
                self._cond.notify_all()

    def read(self, last_seq, timeout=1.0):
        """Wait for a frame newer than last_seq. Returns (seq, stamp, frame)."""
        with self._cond:
            self._cond.wait_for(lambda: self._seq != last_seq or self.failed, timeout)
            if self.failed:
                raise RuntimeError("Camera stopped delivering frames")
            return self._seq, self._stamp, self._frame

    def close(self):
        self._running = False
        self._thread.join(timeout=1.0)
        self.cap.release()


class ArduinoLink:
    """I2C writes to the Arduino on a background thread.

    send() only hands over the newest packet and returns at once, so the camera
    loop never waits on the I2C bus (the LCD shares that bus and is slow to write).
    If a newer packet arrives before the last one went out, the old one is dropped.
    With enabled=False nothing is sent.
    """

    def __init__(self, enabled=True, bus_lock=None):
        self.bus = None
        self.lock = bus_lock or threading.Lock()
        self.errors = 0
        self.fails_in_row = 0
        self._pending = None
        self._cond = threading.Condition()
        self._running = True
        if enabled:
            from smbus import SMBus  # imported here so tests run off the Pi
            self.bus = SMBus(1)
            self._thread = threading.Thread(target=self._run, daemon=True)
            self._thread.start()

    def send(self, data):
        if self.bus is None:
            return
        with self._cond:
            self._pending = list(data)
            self._cond.notify()

    def _write(self, data):
        for attempt in range(2):  # one quick retry: most failures are a single glitch
            try:
                with self.lock:
                    self.bus.write_i2c_block_data(ARD_ADDR, CMD_FRAME, data)
                self.fails_in_row = 0
                return
            except OSError as exc:
                last = exc
                time.sleep(0.005)
        self.errors += 1
        self.fails_in_row += 1
        if self.errors % 20 == 1:
            print(f"I2C write failed ({self.errors} so far):", last)
        if self.fails_in_row >= 10:  # bus looks stuck: reopen it
            self.fails_in_row = 0
            print("I2C: 10 failures in a row, reopening the bus")
            try:
                from smbus import SMBus
                with self.lock:
                    self.bus.close()
                    time.sleep(0.05)
                    self.bus = SMBus(1)
            except OSError as exc:
                print("I2C reopen failed:", exc)

    def _run(self):
        while self._running:
            with self._cond:
                self._cond.wait_for(lambda: self._pending is not None or not self._running, 0.5)
                data, self._pending = self._pending, None
            if data is not None:
                self._write(data)

    def close(self, final=None):
        if self.bus is None:
            return
        self._running = False
        with self._cond:
            self._cond.notify()
        self._thread.join(timeout=1.0)
        if final is not None:
            self._write(final)
        self.bus.close()


def lcd_thread(lcd_queue, bus_lock):
    try:
        import board
        import adafruit_character_lcd.character_lcd_rgb_i2c as character_lcd
        time.sleep(1)
        with bus_lock:
            lcd = character_lcd.Character_LCD_RGB_I2C(board.I2C(), 16, 2)
            lcd.clear()
            lcd.color = [0, 0, 100]
        shown = None
        while True:
            line1, line2 = lcd_queue.get()
            text = line1.ljust(16)[:16] + "\n" + line2.ljust(16)[:16]
            if text == shown:
                continue  # each LCD write is dozens of slow I2C transfers; skip repeats
            with bus_lock:
                lcd.message = text
            shown = text
    except Exception as exc:  # the robot can run without the LCD
        print("LCD thread error:", exc)


def arduino_serial_thread(port, log_path, serial_module=None):
    """Show the Arduino's Serial Monitor output in this terminal and save it to a file.

    The Uno's USB cable goes to the Pi, so its Serial output arrives here. Opening the
    port resets the Arduino; that is fine because it then waits for the first packet.
    """
    try:
        serial = serial_module
        if serial is None:
            import serial  # pyserial: sudo apt install python3-serial
        ser = serial.Serial(port, 115200, timeout=1)
    except ImportError:
        print("Arduino log off: pyserial missing (sudo apt install python3-serial)")
        return
    except Exception as exc:
        print(f"Arduino log off: could not open {port}: {exc}")
        return
    print(f"Arduino log: reading {port}, saving to {log_path}")
    with open(log_path, "a") as log:
        log.write(f"--- run started {time.strftime('%Y-%m-%d %H:%M:%S')} ---\n")
        while True:
            try:
                line = ser.readline()
            except Exception as exc:
                print("Arduino log stopped:", exc)
                return
            if not line:
                continue
            text = line.decode(errors="replace").rstrip()
            print("ARDUINO:", text)
            log.write(text + "\n")
            log.flush()


def lcd_push(lcd_queue, item):
    try:
        lcd_queue.put_nowait(item)
    except queue.Full:
        try:
            lcd_queue.get_nowait()
        except queue.Empty:
            pass
        try:
            lcd_queue.put_nowait(item)
        except queue.Full:
            pass


def draw_overlay(frame, detections, camera_matrix, fps):
    overlay = frame.copy()
    h, w = frame.shape[:2]
    cx, cy = int(camera_matrix[0, 2]), int(camera_matrix[1, 2])
    cv2.line(overlay, (cx, 0), (cx, h), (255, 255, 255), 1)
    cv2.line(overlay, (0, cy), (w, cy), (255, 255, 255), 1)
    for i, det in enumerate(detections):
        color = (0, 255, 0) if i == 0 else (0, 165, 255)
        pts = det.corners.reshape(4, 2).astype(int)
        cv2.polylines(overlay, [pts], True, color, 2)
        for x0, y0, x1, y1 in arrow_windows(det.center, det.side_px, frame.shape):
            cv2.rectangle(overlay, (x0, y0), (x1, y1), (255, 255, 0), 1)
        yaw = "?" if det.yaw_deg is None else f"{det.yaw_deg:+.0f}"
        label = f"{det.angle_deg:+.1f}deg {det.range_in:.1f}in {ARROW_NAMES[det.arrow]} yaw{yaw}"
        cv2.putText(overlay, label, (int(det.center[0]) - 60, int(det.center[1]) - 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)
    text = f"markers:{len(detections)}  {fps:.1f} fps"
    cv2.putText(overlay, text, (15, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 255), 2)
    return overlay


def parse_args():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--camera", default="/dev/video0")
    p.add_argument("--calibration", default=CALIBRATION_FILE)
    p.add_argument("--headless", action="store_true", help="no preview window (fastest)")
    p.add_argument("--preview-scale", type=float, default=0.5,
                   help="preview window size (1.0 = full 1280x720, slow over VNC)")
    p.add_argument("--no-i2c", action="store_true", help="do not talk to the Arduino")
    p.add_argument("--no-lcd", action="store_true")
    p.add_argument("--log", help="CSV file: one row per processed frame")
    p.add_argument("--arduino-port", default="/dev/ttyACM0",
                   help="Arduino USB port to read its Serial output from ('none' to skip)")
    p.add_argument("--arduino-log", default="arduino_log.txt",
                   help="file that keeps the Arduino's Serial output")
    return p.parse_args()


def main():
    args = parse_args()
    if args.arduino_port.lower() != "none":
        # start first: opening the port resets the Arduino, which then waits for the Pi
        threading.Thread(target=arduino_serial_thread,
                         args=(args.arduino_port, args.arduino_log), daemon=True).start()
    with open(args.calibration, "rb") as f:
        camera_matrix, dist_coeffs = pickle.load(f)
    detect = make_detector()

    bus_lock = threading.Lock()
    camera = LatestFrameCamera(args.camera)
    link = None
    log_file = None
    try:
        print("Camera:", camera.size)
        if camera.size != FRAME_SIZE:
            raise RuntimeError("Capture resolution differs from calibration!")
        time.sleep(2)
        link = ArduinoLink(enabled=not args.no_i2c, bus_lock=bus_lock)
        lcd_queue = queue.Queue(maxsize=1)
        if not args.no_lcd:
            threading.Thread(target=lcd_thread, args=(lcd_queue, bus_lock),
                             daemon=True).start()
        writer = None
        if args.log:
            log_file = open(args.log, "w", newline="")
            writer = csv.writer(log_file)
            writer.writerow(["t", "seq", "count", "angle0", "range0", "arrow0", "yaw0",
                             "angle1", "range1", "arrow1", "yaw1", "proc_ms"])

        frame_seq = 0
        packet_seq = 0
        last_send = last_print = last_lcd = last_preview = 0.0
        detect_ms = 0.0
        fps, fps_count, fps_t0 = 0.0, 0, time.monotonic()
        while True:
            frame_seq, stamp, frame = camera.read(frame_seq)
            t0 = time.monotonic()
            detections = find_markers(frame, detect, camera_matrix, dist_coeffs)
            now = time.monotonic()
            detect_ms = 0.9 * detect_ms + 0.1 * (now - t0) * 1000

            if now - last_send >= SEND_MIN_PERIOD_S:
                last_send = now
                link.send(build_packet(packet_seq, detections))
                packet_seq = (packet_seq + 1) & 0xFF

            fps_count += 1
            if now - fps_t0 >= 1.0:
                fps, fps_count, fps_t0 = fps_count / (now - fps_t0), 0, now

            if writer is not None:
                row = [f"{stamp:.3f}", frame_seq, len(detections)]
                for i in range(2):
                    if i < len(detections):
                        d = detections[i]
                        yaw = "" if d.yaw_deg is None else f"{d.yaw_deg:.1f}"
                        row += [f"{d.angle_deg:.2f}", f"{d.range_in:.2f}", d.arrow, yaw]
                    else:
                        row += ["", "", "", ""]
                row.append(f"{(now - t0) * 1000:.1f}")
                writer.writerow(row)

            if now - last_print >= 0.5:
                last_print = now
                if detections:
                    d = detections[0]
                    print(f"{fps:4.1f} fps ({detect_ms:.0f} ms detect)  n={len(detections)}  closest: "
                          f"{d.angle_deg:+6.2f} deg  {d.range_in:6.2f} in  "
                          f"arrow={ARROW_NAMES[d.arrow]}")
                else:
                    print(f"{fps:4.1f} fps ({detect_ms:.0f} ms detect)  no marker")

            if not args.no_lcd and now - last_lcd >= 0.5:
                last_lcd = now
                if detections:
                    d = detections[0]
                    lcd_push(lcd_queue, (f"N:{len(detections)} A:{d.angle_deg:+.1f}",
                                         f"D:{d.range_in:.1f} {ARROW_NAMES[d.arrow]}"))
                else:
                    lcd_push(lcd_queue, ("No marker", "Searching..."))

            if not args.headless and now - last_preview >= PREVIEW_PERIOD_S:
                last_preview = now
                view = draw_overlay(frame, detections, camera_matrix, fps)
                if args.preview_scale != 1.0:
                    view = cv2.resize(view, None, fx=args.preview_scale, fy=args.preview_scale,
                                      interpolation=cv2.INTER_AREA)
                cv2.imshow("Final demo", view)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
    except KeyboardInterrupt:
        pass
    finally:
        camera.close()
        if link is not None:
            link.close(final=build_packet(0, []))  # leave the Arduino with "nothing seen"
        if log_file is not None:
            log_file.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
