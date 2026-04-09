import RPi.GPIO as GPIO
import time
import smbus
import math
import cv2

# === GPIO Setup ===
GPIO.setmode(GPIO.BCM)
GPIO.setwarnings(False)

# === Ultrasonic Sensor Pins (HC-SR04) ===
TRIG_BACK = 17
ECHO_BACK = 27
TRIG_LEFT = 22
ECHO_LEFT = 23
TRIG_RIGHT = 24
ECHO_RIGHT = 25

for trig in [TRIG_BACK, TRIG_LEFT, TRIG_RIGHT]:
    GPIO.setup(trig, GPIO.OUT)
    GPIO.output(trig, False)

for echo in [ECHO_BACK, ECHO_LEFT, ECHO_RIGHT]:
    GPIO.setup(echo, GPIO.IN)

# === Button Pin ===
BUTTON_PIN = 5
GPIO.setup(BUTTON_PIN, GPIO.IN, pull_up_down=GPIO.PUD_UP)

# === LED Pins ===
LED_LEFT = 6
LED_RIGHT = 13
for led in [LED_LEFT, LED_RIGHT]:
    GPIO.setup(led, GPIO.OUT)
    GPIO.output(led, False)

# === Motor Pins (L298N) ===
MOTOR_ENA = 18
MOTOR_IN1 = 19
MOTOR_IN2 = 20
GPIO.setup(MOTOR_ENA, GPIO.OUT)
GPIO.setup(MOTOR_IN1, GPIO.OUT)
GPIO.setup(MOTOR_IN2, GPIO.OUT)
motor_pwm = GPIO.PWM(MOTOR_ENA, 1000)
motor_pwm.start(0)

# === Servo Pin (PWM) ===
SERVO_PIN = 12
GPIO.setup(SERVO_PIN, GPIO.OUT)
servo_pwm = GPIO.PWM(SERVO_PIN, 50)
servo_pwm.start(7.5)

# === IMU (I2C - MPU6050) ===
try:
    import smbus

    bus = smbus.SMBus(1)
    MPU6050_ADDR = 0x68
    bus.write_byte_data(MPU6050_ADDR, 0x6B, 0)
    imu_available = True
except:
    imu_available = False

# === Camera (Logitech C920) ===
camera = None


# ==================== Ultrasonic ====================
def _measure_distance(trig, echo, timeout=0.1):
    GPIO.output(trig, True)
    time.sleep(0.00001)
    GPIO.output(trig, False)

    pulse_start = time.time()
    pulse_end = time.time()
    timeout_start = time.time()

    while GPIO.input(echo) == 0:
        pulse_start = time.time()
        if time.time() - timeout_start > timeout:
            return -1

    while GPIO.input(echo) == 1:
        pulse_end = time.time()
        if time.time() - pulse_start > timeout:
            return -1

    pulse_duration = pulse_end - pulse_start
    distance = pulse_duration * 17150
    return round(distance, 2)


def get_distance_back():
    return _measure_distance(TRIG_BACK, ECHO_BACK)


def get_distance_left():
    return _measure_distance(TRIG_LEFT, ECHO_LEFT)


def get_distance_right():
    return _measure_distance(TRIG_RIGHT, ECHO_RIGHT)


def get_all_distances():
    return {
        "back": get_distance_back(),
        "left": get_distance_left(),
        "right": get_distance_right(),
    }


# ==================== Button ====================
def is_button_pressed():
    return GPIO.input(BUTTON_PIN) == GPIO.LOW


def wait_for_button():
    while GPIO.input(BUTTON_PIN) == GPIO.HIGH:
        time.sleep(0.05)


# ==================== LEDs ====================
def led_left_on():
    GPIO.output(LED_LEFT, True)


def led_left_off():
    GPIO.output(LED_LEFT, False)


def led_right_on():
    GPIO.output(LED_RIGHT, True)


def led_right_off():
    GPIO.output(LED_RIGHT, False)


def led_both_on():
    GPIO.output(LED_LEFT, True)
    GPIO.output(LED_RIGHT, True)


def led_both_off():
    GPIO.output(LED_LEFT, False)
    GPIO.output(LED_RIGHT, False)


# ==================== Motor (L298N) ====================
def motor_forward(speed=50):
    GPIO.output(MOTOR_IN1, True)
    GPIO.output(MOTOR_IN2, False)
    motor_pwm.ChangeDutyCycle(speed)


def motor_backward(speed=50):
    GPIO.output(MOTOR_IN1, False)
    GPIO.output(MOTOR_IN2, True)
    motor_pwm.ChangeDutyCycle(speed)


def motor_stop():
    GPIO.output(MOTOR_IN1, False)
    GPIO.output(MOTOR_IN2, False)
    motor_pwm.ChangeDutyCycle(0)


# ==================== Servo ====================
def servo_set_angle(angle):
    duty = 2.5 + (angle / 180.0) * 10.0
    servo_pwm.ChangeDutyCycle(duty)


def servo_center():
    servo_set_angle(90)


# ==================== IMU (MPU6050) ====================
def _read_word(reg):
    if not imu_available:
        return 0
    high = bus.read_byte_data(MPU6050_ADDR, reg)
    low = bus.read_byte_data(MPU6050_ADDR, reg + 1)
    val = (high << 8) + low
    if val >= 0x8000:
        val = -((65535 - val) + 1)
    return val


def get_gyro():
    if not imu_available:
        return {"x": 0.0, "y": 0.0, "z": 0.0}
    return {
        "x": _read_word(0x43) / 131.0,
        "y": _read_word(0x45) / 131.0,
        "z": _read_word(0x47) / 131.0,
    }


def get_accel():
    if not imu_available:
        return {"x": 0.0, "y": 0.0, "z": 0.0}
    return {
        "x": _read_word(0x3B) / 16384.0,
        "y": _read_word(0x3D) / 16384.0,
        "z": _read_word(0x3F) / 16384.0,
    }


_heading = 0.0
_last_gyro_time = None


def reset_heading():
    global _heading, _last_gyro_time
    _heading = 0.0
    _last_gyro_time = time.time()


def get_heading():
    global _heading, _last_gyro_time
    if not imu_available:
        return _heading
    now = time.time()
    if _last_gyro_time is None:
        _last_gyro_time = now
        return _heading
    dt = now - _last_gyro_time
    _last_gyro_time = now
    gyro = get_gyro()
    _heading += gyro["z"] * dt
    return _heading


def get_vertical_distance(measured_distance, heading_deg):
    heading_rad = math.radians(heading_deg)
    return measured_distance * math.cos(heading_rad)


def get_angle_z():
    acc = get_accel()
    return math.degrees(math.atan2(acc["y"], acc["z"]))


# ==================== Camera ====================
def camera_open(index=0):
    global camera
    camera = cv2.VideoCapture(index)
    return camera.isOpened()


def camera_read():
    if camera is None:
        return None
    ret, frame = camera.read()
    if ret:
        return frame
    return None


def camera_close():
    global camera
    if camera is not None:
        camera.release()
        camera = None


# ==================== Cleanup ====================
def cleanup():
    motor_stop()
    servo_pwm.stop()
    motor_pwm.stop()
    led_both_off()
    if camera is not None:
        camera.release()
    GPIO.cleanup()
