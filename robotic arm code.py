import cv2
import numpy as np
import threading
import queue
import time
import math
import os
import RPi.GPIO as GPIO
import pigpio
from mpu6050 import mpu6050

# === Constants ===
ARM_LENGTH = 15.0
FOCAL_LENGTH = 500
EDGE_THRESHOLD = 0.15
ALPHA = 0.4
PWM_FREQ = 50

# === GPIO Pins ===
SERVO_YAW_PIN = 18
SERVO_PITCH_PIN = 19
SERVO_ROLL_PIN = 20

# BTS7960 Pump Driver Pins (one direction only)
PUMP_RPWM = 5
PUMP_LPWM = 6
PUMP_REN  = 13
PUMP_LEN  = 19

# Ultrasonic Sensor
ULTRASONIC_TRIG_PIN = 23
ULTRASONIC_ECHO_PIN = 24

# === pigpio Setup ===
pi = pigpio.pi()
if not pi.connected:
    print("Failed to connect to pigpio daemon.")
    exit()

# === GPIO Setup ===
GPIO.setmode(GPIO.BCM)

# Pump Setup
GPIO.setup(PUMP_RPWM, GPIO.OUT)
GPIO.setup(PUMP_LPWM, GPIO.OUT)
GPIO.setup(PUMP_REN, GPIO.OUT)
GPIO.setup(PUMP_LEN, GPIO.OUT)

GPIO.output(PUMP_LPWM, GPIO.LOW)
GPIO.output(PUMP_REN, GPIO.HIGH)
GPIO.output(PUMP_LEN, GPIO.HIGH)

pump_pwm_r = GPIO.PWM(PUMP_RPWM, 1000)
pump_pwm_r.start(0)

# Ultrasonic Setup
GPIO.setup(ULTRASONIC_TRIG_PIN, GPIO.OUT)
GPIO.setup(ULTRASONIC_ECHO_PIN, GPIO.IN)

# IMU Setup
sensor = mpu6050(0x68)
prev_roll, prev_pitch = 0, 0

# Model Check
model_path = 'model.yml.gz'
if not os.path.exists(model_path):
    print(f"Model not found: {model_path}")
    exit()

edge_detector = cv2.ximgproc.createStructuredEdgeDetection(model_path)

# Queues and Control
frame_queue = queue.Queue(maxsize=5)
processed_queue = queue.Queue(maxsize=5)
running = True

# === Sensor & Control Functions ===

def read_imu_filtered():
    global prev_roll, prev_pitch
    accel = sensor.get_accel_data()
    gyro = sensor.get_gyro_data()
    dt = 0.05

    ax, ay, az = accel['x'], accel['y'], accel['z']
    gx, gy = gyro['x'], gyro['y']

    accel_roll = math.degrees(math.atan2(ay, az))
    accel_pitch = math.degrees(math.atan2(-ax, math.sqrt(ay**2 + az**2)))

    roll = ALPHA * (prev_roll + gx * dt) + (1 - ALPHA) * accel_roll
    pitch = ALPHA * (prev_pitch + gy * dt) + (1 - ALPHA) * accel_pitch

    prev_roll, prev_pitch = roll, pitch
    return roll, pitch, 0.0

def get_distance():
    GPIO.output(ULTRASONIC_TRIG_PIN, False)
    time.sleep(0.01)
    GPIO.output(ULTRASONIC_TRIG_PIN, True)
    time.sleep(0.00001)
    GPIO.output(ULTRASONIC_TRIG_PIN, False)

    pulse_start = time.time()
    while GPIO.input(ULTRASONIC_ECHO_PIN) == 0:
        pulse_start = time.time()

    while GPIO.input(ULTRASONIC_ECHO_PIN) == 1:
        pulse_end = time.time()

    pulse_duration = pulse_end - pulse_start
    distance = pulse_duration * 17150
    return round(distance, 2)

def estimate_crack_width(pixel_width, distance):
    return (pixel_width * distance) / FOCAL_LENGTH

def map_2d_to_3d(x, y, distance, roll, pitch, yaw):
    x_3d = x * math.cos(math.radians(yaw)) - y * math.sin(math.radians(yaw))
    y_3d = x * math.sin(math.radians(yaw)) + y * math.cos(math.radians(yaw))
    return x_3d, y_3d, distance

def inverse_kinematics(x, y, z, arm_length):
    yaw = math.atan2(y, x)
    pitch = math.atan2(z, math.sqrt(x**2 + y**2))
    return math.degrees(yaw), math.degrees(pitch), 0.0

def set_servo_angle(pin, angle):
    angle = max(0, min(180, angle))
    pulse_width = int(500 + (angle / 180.0) * 2000)
    pi.set_servo_pulsewidth(pin, pulse_width)
    time.sleep(0.2)

def move_arm(yaw, pitch, roll):
    set_servo_angle(SERVO_YAW_PIN, yaw)
    set_servo_angle(SERVO_PITCH_PIN, pitch)
    set_servo_angle(SERVO_ROLL_PIN, roll)

def control_pump(state=True, speed=100):
    if state:
        pump_pwm_r.ChangeDutyCycle(speed)
        print("Pump ON")
    else:
        pump_pwm_r.ChangeDutyCycle(0)
        print("Pump OFF")

# === Threads ===

def capture_thread():
    cap = cv2.VideoCapture(0)
    if not cap.isOpened():
        print("Camera not accessible")
        return

    while running:
        ret, frame = cap.read()
        if not ret:
            continue
        if not frame_queue.full():
            frame_queue.put(frame)
        time.sleep(0.01)
    cap.release()

def processing_thread():
    previous_edges = None
    alpha = 0.2

    while running:
        if frame_queue.empty():
            time.sleep(0.01)
            continue

        frame = frame_queue.get()

        scale_percent = 30
        width = int(frame.shape[1] * scale_percent / 100)
        height = int(frame.shape[0] * scale_percent / 100)
        frame_resized = cv2.resize(frame, (width, height))

        blurred = cv2.GaussianBlur(frame_resized, (7, 7), 0)
        normalized = np.float32(blurred) / 255.0

        edges = edge_detector.detectEdges(normalized)
        _, binary = cv2.threshold(edges, EDGE_THRESHOLD, 255, cv2.THRESH_BINARY)
        binary = np.uint8(binary)

        kernel = np.ones((5, 5), np.uint8)
        cleaned = cv2.morphologyEx(binary, cv2.MORPH_CLOSE, kernel)
        cleaned = cv2.morphologyEx(cleaned, cv2.MORPH_OPEN, kernel)

        if previous_edges is not None:
            smoothed = cv2.addWeighted(cleaned, alpha, previous_edges, 1 - alpha, 0)
        else:
            smoothed = cleaned
        previous_edges = smoothed

        roll, pitch, yaw = read_imu_filtered()
        distance = get_distance()
        print(f"Distance: {distance:.2f} cm")

        edge_points = np.column_stack(np.where(smoothed > 0))

        if len(edge_points) > 0:
            pixel_width = max(edge_points[:, 1]) - min(edge_points[:, 1])
            crack_width = estimate_crack_width(pixel_width, distance)
            print(f"Crack Width: {crack_width:.2f} cm")

            center_idx = len(edge_points) // 2
            y, x = edge_points[center_idx]
            x_3d, y_3d, z_3d = map_2d_to_3d(x, y, distance, roll, pitch, yaw)
            yaw_a, pitch_a, roll_a = inverse_kinematics(x_3d, y_3d, z_3d, ARM_LENGTH)

            move_arm(yaw_a, pitch_a, roll_a)
            control_pump(True)
            time.sleep(0.5)
            control_pump(False)

        if not processed_queue.full():
            processed_queue.put((frame_resized, smoothed))

def display_thread():
    while running:
        if processed_queue.empty():
            time.sleep(0.01)
            continue
        frame, edges = processed_queue.get()
        cv2.imshow("Original", frame)
        cv2.imshow("Edges", edges)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

# === Main Execution ===
threads = [
    threading.Thread(target=capture_thread),
    threading.Thread(target=processing_thread),
    threading.Thread(target=display_thread)
]

for t in threads:
    t.start()

try:
    while all(t.is_alive() for t in threads):
        time.sleep(0.1)
except KeyboardInterrupt:
    print("Shutting down...")

running = False
for t in threads:
    t.join()

# Cleanup
pi.set_servo_pulsewidth(SERVO_YAW_PIN, 0)
pi.set_servo_pulsewidth(SERVO_PITCH_PIN, 0)
pi.set_servo_pulsewidth(SERVO_ROLL_PIN, 0)
pi.stop()

pump_pwm_r.stop()
cv2.destroyAllWindows()
GPIO.cleanup()
