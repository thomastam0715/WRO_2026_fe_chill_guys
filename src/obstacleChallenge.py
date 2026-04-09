import time
import cv2
import numpy as np
import function as bot

# === Outer PID (distance error -> target heading) ===
KP_pos = 2.0
KI_pos = 0.05
KD_pos = 0.3

# === Inner PID (heading error -> servo angle) ===
KP_head = 1.5
KI_head = 0.08
KD_head = 0.2

# === Motion Parameters ===
MOTOR_SPEED = 40
HEADING_LIMIT = 15.0
TARGET_ITERATIONS = 12

# === Color Ranges (HSV) ===
RED_LOWER1 = np.array([0, 100, 100])
RED_UPPER1 = np.array([10, 255, 255])
RED_LOWER2 = np.array([160, 100, 100])
RED_UPPER2 = np.array([179, 255, 255])

GREEN_LOWER = np.array([40, 80, 80])
GREEN_UPPER = np.array([85, 255, 255])

# === State ===
pos_integral = 0
pos_prev_error = 0
head_integral = 0
head_prev_error = 0
iteration_count = 0
known_gap_side = None
blocks_passed = set()


def compute_pid_outer(error, dt):
    global pos_integral, pos_prev_error
    if dt <= 0:
        dt = 0.05
    pos_integral += error * dt
    derivative = (error - pos_prev_error) / dt
    pos_prev_error = error
    return KP_pos * error + KI_pos * pos_integral + KD_pos * derivative


def compute_pid_inner(error, dt):
    global head_integral, head_prev_error
    if dt <= 0:
        dt = 0.05
    head_integral += error * dt
    derivative = (error - head_prev_error) / dt
    head_prev_error = error
    return KP_head * error + KI_head * head_integral + KD_head * derivative


def turn_by_heading(target_heading, direction):
    bot.servo_set_angle(175 if direction == -1 else 5)
    bot.motor_forward(30)
    while True:
        current = bot.get_heading()
        if direction == -1:
            if current >= target_heading:
                break
        else:
            if current <= target_heading:
                break
        time.sleep(0.01)
    bot.motor_stop()
    bot.servo_center()
    time.sleep(0.1)


def find_color_blocks(frame):
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    blocks = []

    mask_red = cv2.inRange(hsv, RED_LOWER1, RED_UPPER1) | cv2.inRange(
        hsv, RED_LOWER2, RED_UPPER2
    )
    mask_green = cv2.inRange(hsv, GREEN_LOWER, GREEN_UPPER)

    for color_name, mask in [("red", mask_red), ("green", mask_green)]:
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area < 800:
                continue
            x, y, w, h = cv2.boundingRect(cnt)
            cx = x + w // 2
            cy = y + h // 2
            blocks.append(
                {"color": color_name, "cx": cx, "cy": cy, "w": w, "h": h, "area": area}
            )

    blocks.sort(key=lambda b: b["cy"], reverse=True)
    return blocks


def should_pass_left(color):
    return color == "red"


def drive_around_block(block):
    color = block["color"]
    pass_left = should_pass_left(color)
    steer_angle = 160 if pass_left else 20

    bot.servo_set_angle(steer_angle)
    time.sleep(0.6)
    bot.servo_center()
    time.sleep(0.3)
    bot.servo_set_angle(20 if pass_left else 160)
    time.sleep(0.4)
    bot.servo_center()


def execute_obstacle_challenge():
    global pos_integral, pos_prev_error, head_integral, head_prev_error
    global iteration_count, known_gap_side, blocks_passed

    print("Waiting for button press to start...")
    bot.wait_for_button()
    print("Starting Obstacle Challenge")
    bot.led_both_on()
    bot.reset_heading()

    bot.camera_open()
    time.sleep(0.5)

    bot.motor_forward(MOTOR_SPEED)
    time.sleep(0.5)

    while iteration_count < TARGET_ITERATIONS:
        d_left_raw = bot.get_distance_left()
        d_right_raw = bot.get_distance_right()
        d_back = bot.get_distance_back()
        current_heading = bot.get_heading()

        d_left = bot.get_vertical_distance(d_left_raw, current_heading)
        d_right = bot.get_vertical_distance(d_right_raw, current_heading)

        if d_left <= 0 or d_right <= 0:
            time.sleep(0.05)
            continue

        actual_gap = d_left + d_right
        setpoint = actual_gap / 2.0

        if known_gap_side is None:
            if d_left < d_right:
                known_gap_side = "left"
            else:
                known_gap_side = "right"

        print(
            f"Iteration {iteration_count + 1}/{TARGET_ITERATIONS} | "
            f"L={d_left:.1f} R={d_right:.1f} B={d_back:.1f} "
            f"H={current_heading:.1f} Side={known_gap_side}"
        )

        # === Detect color blocks via camera ===
        frame = bot.camera_read()
        if frame is not None:
            blocks = find_color_blocks(frame)
            active_blocks = []
            for b in blocks:
                if iteration_count not in blocks_passed:
                    active_blocks.append(b)
            if active_blocks:
                nearest = active_blocks[0]
                print(
                    f"  Detected {nearest['color']} block at cx={nearest['cx']}, area={nearest['area']}"
                )
                bot.motor_stop()
                time.sleep(0.2)
                drive_around_block(nearest)
                blocks_passed.add(iteration_count)
                bot.motor_forward(MOTOR_SPEED)
                time.sleep(0.3)
                continue

        # Back distance > 60cm -> turn 90 degrees toward gap side
        if d_back > 60 or d_back < 0:
            bot.motor_stop()
            time.sleep(0.3)

            bot.reset_heading()
            target = 90.0 if known_gap_side == "left" else -90.0
            direction = -1 if known_gap_side == "left" else 1
            turn_by_heading(target, direction)

            iteration_count += 1
            pos_integral = 0
            pos_prev_error = 0
            head_integral = 0
            head_prev_error = 0
            known_gap_side = None
            bot.reset_heading()

            if iteration_count >= TARGET_ITERATIONS:
                break

            bot.motor_forward(MOTOR_SPEED)
            time.sleep(0.3)
            continue

        # Cascade PID wall following
        dt = 0.05

        distance_error = setpoint - d_left
        target_heading = compute_pid_outer(distance_error, dt)
        target_heading = max(-HEADING_LIMIT, min(HEADING_LIMIT, target_heading))

        heading_error = target_heading - current_heading
        head_pid_output = compute_pid_inner(heading_error, dt)

        servo_angle = 90 + head_pid_output
        servo_angle = max(0, min(180, servo_angle))
        bot.servo_set_angle(servo_angle)

        time.sleep(dt)

    # === Finished ===
    bot.camera_close()
    bot.motor_stop()
    bot.servo_center()
    bot.led_both_off()
    print("Obstacle Challenge complete!")


if __name__ == "__main__":
    try:
        execute_obstacle_challenge()
    except KeyboardInterrupt:
        print("Interrupted")
    finally:
        bot.cleanup()
