"""Autonomous repair system for a Raspberry Pi (up to Pi 4, because pigpio does not run on a Pi 5).

Finds a crack, measures it, aims the 3-servo arm along it and pumps repair material.

    sudo pigpiod
    python3 "robotic arm code.py"               full repair
    python3 "robotic arm code.py" --no-pump     arm moves, pump stays off (use this first)
    python3 "robotic arm code.py" --dry-run     camera only, no other hardware needed

Keys in the video window: r = repair again, q = quit
"""
import argparse
import collections
import math
import os
import signal
import threading
import time

import cv2
import numpy as np

# === GPIO pins (BCM) ===
SERVO_PINS = (18, 19, 20)          # yaw, pitch, roll
PUMP_RPWM, PUMP_LPWM = 5, 6
PUMP_REN, PUMP_LEN = 13, 26        # L_EN was on 19, which is the pitch servo: move this wire to 26
ULTRASONIC_TRIG_PIN, ULTRASONIC_ECHO_PIN = 23, 24
IMU_ADDRESS = 0x68

# === Measure these on your robot ===
ARM_LENGTH = 15.0                  # cm, shoulder to nozzle tip
FOCAL_LENGTH = 500                 # px at 640 px image width = crack px * distance / real size
SHOULDER_FROM_CAMERA = (0.0, 0.0, 0.0)   # cm: right, down, forward. Camera is fixed to the base, not to the arm
SONAR_FROM_CAMERA = 0.0            # cm, positive if the ultrasonic sensor sits in front of the camera
SERVO_CENTER = (90, 90, 90)        # servo angle at which the arm points straight at the wall
SERVO_SIGN = (1, 1, 1)             # use -1 for a servo that turns the wrong way
SERVO_LIMITS = (10, 170)           # degrees, keeps the servos away from their end stops

# === Repair settings ===
PUMP_SPEED = 100                   # %
SECONDS_PER_CM = 0.5               # pump time per cm of crack, depends on pump and material
MAX_PUMP_TIME = 30.0               # s, a longer repair is refused
MIN_GAP, MAX_GAP = 0.5, 8.0        # cm between nozzle and wall
SERVO_SPEED = 60.0                 # degrees per second
MOTION_LIMIT = 5.0                 # degrees per second, above this the robot counts as moving
STABLE_FRAMES = 5                  # the crack must look the same in this many frames

# === Detection settings ===
MODEL_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'model.yml.gz')
DETECT_SCALE = 0.5                 # smaller is faster; the width is always measured at full size
DARKNESS = 0.62                    # a crack pixel is darker than this share of the wall brightness
MIN_CRACK_CM = 2.0


# === Crack detection ===

def enhance(frame):
    """CLAHE contrast and gamma correction, from 'structure forest updated(2).py'."""
    l, a, b = cv2.split(cv2.cvtColor(frame, cv2.COLOR_BGR2LAB))
    l = cv2.createCLAHE(clipLimit=3.0, tileGridSize=(8, 8)).apply(l)
    out = cv2.cvtColor(cv2.merge((l, a, b)), cv2.COLOR_LAB2BGR)
    if out.mean() < 80:
        out = cv2.LUT(out, (((np.arange(256) / 255) ** (1 / 1.5)) * 255).astype(np.uint8))
    return out


def find_edges(detector, frame):
    small = cv2.resize(frame, None, fx=DETECT_SCALE, fy=DETECT_SCALE, interpolation=cv2.INTER_AREA)
    small = cv2.GaussianBlur(enhance(small), (3, 3), 0)
    edges = detector.detectEdges(cv2.cvtColor(small, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0)
    binary = (edges > np.clip(edges.mean() * 1.2, 0.1, 0.3)).astype(np.uint8) * 255
    return cv2.morphologyEx(binary, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))


def trace_crack(gray, bins=15):
    """Centre line, length and width in pixels of the largest dark, thin shape, or None."""
    dark = (gray < DARKNESS * np.median(gray)).astype(np.uint8)
    n, labels, stats, _ = cv2.connectedComponentsWithStats(dark, connectivity=8)
    if n < 2:
        return None
    ys, xs = np.nonzero(labels == 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA])))
    if len(xs) < 20:
        return None
    points = np.stack([xs, ys], 1).astype(float)
    middle = points.mean(0)
    axis = np.linalg.svd(points - middle, full_matrices=False)[2][0]      # main direction of the crack
    if axis[0] < 0:
        axis = -axis
    along = (points - middle) @ axis
    part = np.minimum(((along - along.min()) / (np.ptp(along) + 1e-6) * bins).astype(int), bins - 1)
    path = np.array([points[part == i].mean(0) for i in range(bins) if (part == i).any()])
    if len(path) < 3:
        return None
    length = np.linalg.norm(np.diff(path, axis=0), axis=1).sum() * len(path) / (len(path) - 1)
    width = len(xs) / length                                              # area / length
    return (path, length, width) if length > 4 * width else None          # a crack is long and thin


def detect_crack(detector, frame):
    """Returns (crack or None, edge image). The crack is in pixels of the full-size frame."""
    edges = find_edges(detector, frame)
    gray = cv2.GaussianBlur(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), (3, 3), 0)
    best = None
    for contour in cv2.findContours(edges, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
        x, y, w, h = (int(v / DETECT_SCALE) for v in cv2.boundingRect(contour))
        if max(w, h) < 15:
            continue
        x0, y0 = max(0, x - 6), max(0, y - 6)
        found = trace_crack(gray[y0:y + h + 6, x0:x + w + 6])
        if found and (best is None or found[1] > best['length']):
            best = {'path': found[0] + [x0, y0], 'length': found[1], 'width': found[2]}
    return best, edges


# === Geometry ===

def pixels_to_shoulder(path, distance, frame_shape):
    """Image points to cm in the arm frame: x forward, y left, z up."""
    height, width = frame_shape[:2]
    scale = distance / (FOCAL_LENGTH * width / 640.0)                     # cm per pixel at the wall
    right = (path[:, 0] - width / 2) * scale - SHOULDER_FROM_CAMERA[0]
    down = (path[:, 1] - height / 2) * scale - SHOULDER_FROM_CAMERA[1]
    forward = np.full(len(path), distance - SHOULDER_FROM_CAMERA[2])
    return np.stack([forward, -right, -down], 1), scale


def inverse_kinematics(x, y, z):
    """Yaw, pitch and roll in degrees; 0, 0, 0 points straight at the wall."""
    return math.degrees(math.atan2(y, x)), math.degrees(math.atan2(z, math.hypot(x, y))), 0.0


def servo_angles(joints):
    return [c + s * j for c, s, j in zip(SERVO_CENTER, SERVO_SIGN, joints)]


def check_repair(points, length_cm):
    """Returns the reason why this crack cannot be repaired, or None."""
    wall_gap = points[0, 0] - ARM_LENGTH
    farthest = np.linalg.norm(points, axis=1).max() - ARM_LENGTH
    if length_cm < MIN_CRACK_CM:
        return f'crack is only {length_cm:.1f} cm long'
    if wall_gap < MIN_GAP:
        return f'too close: move back at least {MIN_GAP - wall_gap:.1f} cm'
    if farthest > MAX_GAP:
        return f'too far: the nozzle would be {farthest:.1f} cm from the crack'
    if any(not SERVO_LIMITS[0] <= a <= SERVO_LIMITS[1] for p in points for a in servo_angles(inverse_kinematics(*p))):
        return 'a servo would leave its allowed range'
    if length_cm * SECONDS_PER_CM > MAX_PUMP_TIME:
        return 'the repair would take longer than MAX_PUMP_TIME'
    return None


# === Hardware ===

class Hardware:
    """Servos, pump, ultrasonic sensor and IMU."""

    def __init__(self, stop, use_pump=True):
        import pigpio
        from mpu6050 import mpu6050
        self.stop, self.use_pump = stop, use_pump
        self.tick_diff = pigpio.tickDiff
        self.pi = pigpio.pi()
        if not self.pi.connected:
            raise RuntimeError('No connection to pigpio. Start it with: sudo pigpiod')
        for pin in (PUMP_RPWM, PUMP_LPWM, PUMP_REN, PUMP_LEN, ULTRASONIC_TRIG_PIN):
            self.pi.set_mode(pin, pigpio.OUTPUT)
            self.pi.write(pin, 0)
        self.pi.set_mode(ULTRASONIC_ECHO_PIN, pigpio.INPUT)
        self.pi.set_PWM_frequency(PUMP_RPWM, 1000)
        self.pi.set_PWM_range(PUMP_RPWM, 100)

        self.angles = None
        self.echo_start, self.echo_time, self.echo_done = None, None, threading.Event()
        self.echo = self.pi.callback(ULTRASONIC_ECHO_PIN, pigpio.EITHER_EDGE, self._on_echo)

        try:
            self.imu = mpu6050(IMU_ADDRESS)
            print('Calibrating the IMU, do not move the robot')
            samples = [self._gyro() for _ in range(100) if not self.stop.wait(0.01)]
        except OSError as error:
            self.close()
            raise RuntimeError('The IMU does not answer. Check SDA, SCL and that I2C is enabled') from error
        self.gyro_offset = np.mean(samples, axis=0) if samples else np.zeros(3)
        self.roll = self.pitch = 0.0
        self.last_motion = time.monotonic() - 10.0                        # it was still during calibration
        self.imu_thread = threading.Thread(target=self._imu_loop, daemon=True)
        self.imu_thread.start()

    # --- IMU ---
    def _gyro(self):
        g = self.imu.get_gyro_data()
        return np.array([g['x'], g['y'], g['z']])

    def _imu_loop(self):
        """Complementary filter for roll and pitch, and a check whether the robot moves."""
        last, rate, first = time.monotonic(), np.zeros(3), True
        while not self.stop.wait(0.02):
            try:
                a, gyro = self.imu.get_accel_data(), self._gyro() - self.gyro_offset
            except OSError:
                self.last_motion = time.monotonic()                       # no data counts as moving
                continue
            now = time.monotonic()
            dt, last = now - last, now
            roll = math.degrees(math.atan2(a['y'], a['z']))
            pitch = math.degrees(math.atan2(-a['x'], math.hypot(a['y'], a['z'])))
            share = 0.0 if first else 0.98                                # gyro 98 %, accelerometer 2 %
            self.roll = share * (self.roll + gyro[0] * dt) + (1 - share) * roll
            self.pitch = share * (self.pitch + gyro[1] * dt) + (1 - share) * pitch
            first = False
            rate += 0.2 * (gyro - rate)
            if np.linalg.norm(rate) > MOTION_LIMIT:
                self.last_motion = now

    def steady(self, seconds=1.0):
        return self.imu_thread.is_alive() and time.monotonic() - self.last_motion > seconds

    # --- Ultrasonic sensor ---
    def _on_echo(self, pin, level, tick):
        if level == 1:
            self.echo_start = tick
        elif level == 0 and self.echo_start is not None:
            self.echo_time, self.echo_start = self.tick_diff(self.echo_start, tick), None
            self.echo_done.set()

    def distance(self):
        """Median of five readings in cm, or None. A missing echo no longer blocks the program."""
        readings = []
        for _ in range(5):
            self.echo_start = None
            self.echo_done.clear()
            self.pi.gpio_trigger(ULTRASONIC_TRIG_PIN, 10, 1)
            if self.echo_done.wait(0.05):
                cm = self.echo_time * 0.01715                             # 343 m/s in air, there and back
                if 2.0 <= cm <= 400.0:
                    readings.append(cm)
            if self.stop.wait(0.03):
                return None
        return float(np.median(readings)) if len(readings) >= 3 else None

    # --- Arm ---
    def move_arm(self, joints):
        """Moves all servos together at SERVO_SPEED."""
        goal = np.clip(servo_angles(joints), *SERVO_LIMITS)
        start = goal if self.angles is None else self.angles              # the first position is unknown
        steps = max(1, math.ceil(np.abs(goal - start).max() / (SERVO_SPEED * 0.02)))
        for i in range(1, steps + 1):
            self.angles = start + (goal - start) * i / steps
            for pin, angle in zip(SERVO_PINS, self.angles):
                self.pi.set_servo_pulsewidth(pin, int(500 + angle / 180.0 * 2000))
            if self.stop.wait(0.02):
                return

    # --- Pump ---
    def pump(self, on):
        on = on and self.use_pump
        self.pi.set_PWM_dutycycle(PUMP_RPWM, PUMP_SPEED if on else 0)
        for pin in (PUMP_REN, PUMP_LEN):
            self.pi.write(pin, int(on))                                   # driver is only enabled while pumping

    def close(self):
        self.pump(False)
        for pin in SERVO_PINS:
            self.pi.set_servo_pulsewidth(pin, 0)
        self.echo.cancel()
        self.pi.stop()


# === Program ===

class RepairSystem:
    def __init__(self, args):
        self.args = args
        self.stop, self.repair_done = threading.Event(), threading.Event()
        self.lock = threading.Lock()
        self.frame, self.frame_id, self.view, self.message = None, 0, None, ''
        if not os.path.exists(MODEL_PATH):
            raise RuntimeError(f'Model not found: {MODEL_PATH}')
        self.detector = cv2.ximgproc.createStructuredEdgeDetection(MODEL_PATH)
        self.cap = cv2.VideoCapture(args.camera)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        if not self.cap.isOpened():
            raise RuntimeError('Camera not accessible')
        self.hw = None if args.dry_run else Hardware(self.stop, not args.no_pump)

    def say(self, text):
        if text != self.message:
            self.message = text
            print(text)

    def capture_thread(self):
        """Keeps only the newest frame, so the crack is never measured in an old image."""
        failed = 0
        while not self.stop.is_set():
            ok, frame = self.cap.read()
            failed = 0 if ok else failed + 1
            if failed > 50:
                self.say('Camera stopped sending images')
                self.stop.set()
            if not ok:
                self.stop.wait(0.05)
                continue
            with self.lock:
                self.frame, self.frame_id = frame, self.frame_id + 1

    def processing_thread(self):
        try:
            self.process()
        except Exception as error:
            print(f'Stopped because of an error: {error!r}')
        finally:
            if self.hw:
                self.hw.pump(False)
            self.stop.set()

    def process(self):
        history, last_id = collections.deque(maxlen=STABLE_FRAMES), 0
        while not self.stop.is_set():
            with self.lock:
                frame, frame_id = self.frame, self.frame_id
            if frame_id == last_id:
                self.stop.wait(0.01)
                continue
            last_id = frame_id
            crack, edges = detect_crack(self.detector, frame)
            self.view = (frame, edges, crack)
            if self.repair_done.is_set():
                history.clear()
                continue
            if crack is None:
                history.clear()
                self.say('Searching for a crack')
                continue
            history.append((*crack['path'].mean(0), crack['length'], crack['width']))
            if len(history) < STABLE_FRAMES or not self.is_stable(np.array(history)):
                self.say('Crack seen, waiting for a stable image')
                continue
            if self.hw and not self.hw.steady():
                self.say('Robot is moving, waiting')
                continue
            distance = self.args.distance if self.hw is None else self.hw.distance()
            if distance is None:
                self.say('No valid distance reading')
                continue
            if self.hw:
                distance += SONAR_FROM_CAMERA
            points, scale = pixels_to_shoulder(crack['path'], distance, frame.shape)
            length = crack['length'] * scale
            size = f"Crack {length:.1f} cm long, {crack['width'] * scale * 10:.1f} mm wide, {distance:.1f} cm away"
            problem = check_repair(points, length)
            if problem:
                self.say(f'{size}. No repair: {problem}')
                continue
            self.say(size)
            finished = self.repair(points, length)
            self.say('Repair finished' if finished else 'Repair stopped early')
            history.clear()
            self.repair_done.set()
            if self.args.no_display:
                return

    @staticmethod
    def is_stable(h):
        """Centre within 10 px, length and width within 25 % over the last frames."""
        spread = np.ptp(h, axis=0)
        return (spread[:2] < 10).all() and (spread[2:] < 0.25 * h[:, 2:].mean(0)).all()

    def repair(self, points, length):
        """Follows the crack from one end to the other with the pump running."""
        angles = [inverse_kinematics(*p) for p in points]
        if self.hw is None:
            for yaw, pitch, _ in angles:
                print(f'  yaw {yaw:6.1f}  pitch {pitch:6.1f}')
            return True
        self.hw.move_arm(angles[0])
        if self.stop.wait(1.0) or not self.hw.steady(0.5):
            return False
        try:
            self.hw.pump(True)
            for joints in angles:
                start = time.monotonic()
                self.hw.move_arm(joints)
                left = length * SECONDS_PER_CM / len(angles) - (time.monotonic() - start)
                if self.stop.wait(max(0.0, left)) or not self.hw.steady(0.1):
                    return False
            return True
        finally:
            self.hw.pump(False)

    def show(self):
        """Runs in the main thread, because OpenCV windows need that."""
        view = self.view
        if view is not None:
            frame, edges, crack = view[0].copy(), view[1], view[2]
            if crack is not None:
                cv2.polylines(frame, [crack['path'].astype(np.int32)], False, (0, 0, 255), 2)
            cv2.putText(frame, self.message[:75], (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 1)
            cv2.imshow('Crack', frame)
            cv2.imshow('Edges', edges)
        key = cv2.waitKey(30) & 0xFF
        if key == ord('q'):
            self.stop.set()
        elif key == ord('r'):
            self.repair_done.clear()

    def run(self):
        threads = [threading.Thread(target=self.capture_thread), threading.Thread(target=self.processing_thread)]
        for t in threads:
            t.start()
        try:
            while not self.stop.is_set():
                if self.args.no_display:
                    self.stop.wait(0.1)
                else:
                    self.show()
        finally:
            self.stop.set()
            for t in threads:
                t.join()
            self.cap.release()
            if not self.args.no_display:
                cv2.destroyAllWindows()


def main():
    parser = argparse.ArgumentParser(description='Autonomous repair system')
    parser.add_argument('--dry-run', action='store_true', help='camera only, print the angles')
    parser.add_argument('--no-pump', action='store_true', help='move the arm, keep the pump off')
    parser.add_argument('--no-display', action='store_true', help='no windows, stop after one repair')
    parser.add_argument('--distance', type=float, default=18.0, help='distance in cm for --dry-run')
    parser.add_argument('--camera', default='0', help='camera number or video file')
    args = parser.parse_args()
    args.camera = int(args.camera) if args.camera.isdigit() else args.camera

    system = None
    try:
        system = RepairSystem(args)
        # Ctrl+C, kill and a lost SSH connection all switch the pump off
        for name in ('SIGINT', 'SIGTERM', 'SIGHUP'):
            if hasattr(signal, name):
                signal.signal(getattr(signal, name), lambda *_: system.stop.set())
        system.run()
    except RuntimeError as error:
        print(error)
        return 1
    finally:
        if system and system.hw:
            system.hw.close()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())