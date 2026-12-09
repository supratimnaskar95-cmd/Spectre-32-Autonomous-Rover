from controller import Robot
import math
import statistics


# =========================================================
# SPECTRE-32 : WEBOTS PYTHON CONTROLLER
# Based on Spectre-32.ino and MPU6050.ino
# =========================================================

robot = Robot()

TIME_STEP = 16


# =========================================================
# 1. MOTOR CONFIGURATION
# =========================================================

# Robot model mapping:
# Left side  = wheel1, wheel3
# Right side = wheel2, wheel4

left_motor_names = ["wheel1", "wheel3"]
right_motor_names = ["wheel2", "wheel4"]

left_motors = []
right_motors = []

def get_required_device(name):
    device = robot.getDevice(name)
    if device is None:
        raise RuntimeError("Webots device not found: " + name)
    return device


for name in left_motor_names:
    motor = get_required_device(name)
    motor.setPosition(float("inf"))
    motor.setVelocity(0.0)
    left_motors.append(motor)

for name in right_motor_names:
    motor = get_required_device(name)
    motor.setPosition(float("inf"))
    motor.setVelocity(0.0)
    right_motors.append(motor)


# Convert Arduino PWM (0-255) to Webots rad/s.
# Assumes motor speed is approximately proportional to PWM.

left_max_velocity = min(m.getMaxVelocity() for m in left_motors)
right_max_velocity = min(m.getMaxVelocity() for m in right_motors)


def pwm_to_velocity(pwm, max_velocity):
    pwm = max(0, min(255, pwm))
    return (pwm / 255.0) * max_velocity


# =========================================================
# 2. DISTANCE SENSORS
# =========================================================

# =========================================================
# 2. SINGLE SERVO-CONTROLLED DISTANCE SENSOR
# =========================================================

sensor = get_required_device("ds_center")
sensor.enable(TIME_STEP)

scan_servo = get_required_device("scan_servo")
scan_servo.setVelocity(4.0)

SENSOR_MAX_RANGE_M = 4.0


SENSOR_MAX_RANGE_M = 4.0


def step_wait(milliseconds):
    """Advance Webots simulation for approximately the requested time."""
    steps = max(1, int(math.ceil(milliseconds / TIME_STEP)))

    for _ in range(steps):
        if robot.step(TIME_STEP) == -1:
            return False

    return True


def single_distance_cm():
    """One distance measurement. Invalid/no-echo returns -1."""

    value = sensor.getValue()

    if not math.isfinite(value):
        return -1.0

    if value >= SENSOR_MAX_RANGE_M - 0.01:
        return -1.0

    if value < 0.02 or value > SENSOR_MAX_RANGE_M:
        return -1.0

    return value * 100.0


def stable_distance_cm():
    """Five readings; require at least three valid readings."""

    readings = []

    for _ in range(5):
        distance = single_distance_cm()

        if distance > 0:
            readings.append(distance)

        if not step_wait(25):
            return -1.0

    if len(readings) < 3:
        return -1.0

    return float(statistics.median(readings))


# =========================================================
# 3. GYRO AND INERTIAL UNIT
# =========================================================

gyro = None
imu = None
mpu_available = False

try:
    gyro = get_required_device("gyro")
    imu = get_required_device("imu")

    gyro.enable(TIME_STEP)
    imu.enable(TIME_STEP)

    mpu_available = True

except Exception as error:
    print("IMU/Gyro unavailable. Using timed turns.")
    print(error)


gyro_z_offset = 0.0
current_heading = 0.0
last_heading_time = robot.getTime()


def calibrate_gyro():
    """Calibrate gyro Z offset while the simulated robot is stationary."""

    global gyro_z_offset

    if not mpu_available:
        return

    values = []

    for _ in range(80):
        if robot.step(TIME_STEP) == -1:
            return

        gz = gyro.getValues()[2]

        if math.isfinite(gz):
            values.append(gz)

    if values:
        gyro_z_offset = sum(values) / len(values)

    print("Gyro calibration complete. Z offset:", gyro_z_offset)


def get_gyro_z_dps():
    """Webots gyro rad/s -> degrees/s, with 0.6 deg/s deadband."""

    if not mpu_available:
        return 0.0

    gz_rad = gyro.getValues()[2] - gyro_z_offset
    gz_dps = math.degrees(gz_rad)

    if abs(gz_dps) < 0.6:
        return 0.0

    return gz_dps


def update_heading():
    global current_heading, last_heading_time

    if not mpu_available:
        return

    now = robot.getTime()
    dt = now - last_heading_time
    last_heading_time = now

    current_heading += get_gyro_z_dps() * dt


def reset_heading():
    global current_heading, last_heading_time

    current_heading = 0.0
    last_heading_time = robot.getTime()


def read_tilt_angles():
    """Return roll and pitch in degrees."""

    if not mpu_available:
        return None

    rpy = imu.getRollPitchYaw()

    if not all(math.isfinite(v) for v in rpy):
        return None

    roll = math.degrees(rpy[0])
    pitch = math.degrees(rpy[1])

    return roll, pitch


# =========================================================
# 4. SPEED AND DISTANCE SETTINGS
# =========================================================

LOW_SPEED = 110
MEDIUM_SPEED = 160
MAX_SPEED = 200
TURN_SPEED = 160

TRIM_FACTOR = 1.00

STOP_DISTANCE = 18.0
SLOW_DISTANCE = 32.0

CENTER_CLEAR_DISTANCE = 40.0
SIDE_CLEAR_DISTANCE = 90.0

TURN_90_MS = 630
TURN_180_MS = 1070

ROLL_LIMIT = 25.0
PITCH_LIMIT = 30.0
SAFE_TILT_ANGLE = 10.0

current_speed = MEDIUM_SPEED

no_echo_streak = 0

stuck_ref_distance = -1.0
stuck_start_time = robot.getTime()


# =========================================================
# 5. MOTOR CONTROL
# =========================================================

def set_left_side(pwm, forward):
    speed = pwm_to_velocity(pwm, left_max_velocity)
    velocity = speed if forward else -speed

    for motor in left_motors:
        motor.setVelocity(velocity)


def set_right_side(pwm, forward, apply_trim=False):
    if apply_trim:
        pwm = int(pwm * TRIM_FACTOR + 0.5)

    pwm = max(0, min(255, pwm))

    speed = pwm_to_velocity(pwm, right_max_velocity)
    velocity = speed if forward else -speed

    for motor in right_motors:
        motor.setVelocity(velocity)


def stop_car():
    for motor in left_motors + right_motors:
        motor.setVelocity(0.0)


def forward_car(speed):
    set_right_side(speed, True, True)
    set_left_side(speed, True)


def backward_car(speed):
    set_right_side(speed, False, True)
    set_left_side(speed, False)


def turn_right(speed):
    set_right_side(speed, False)
    set_left_side(speed, True)


def turn_left(speed):
    set_right_side(speed, True)
    set_left_side(speed, False)


# =========================================================
# 6. SERVO-CONTROLLED SENSOR SCANNING
# =========================================================

CENTER_ANGLE = 90
RIGHT_ANGLE = 30
LEFT_ANGLE = 150

def look_at(angle):

    # Arduino servo angle -> Webots servo position
    target_position = math.radians(angle - CENTER_ANGLE)

    scan_servo.setPosition(target_position)

    # Wait for servo movement (300 ms)
    if not step_wait(300):
        return -1.0

    return stable_distance_cm()


def look_forward():
    return look_at(CENTER_ANGLE)

def scan_surroundings():
    stop_car()

    print("Scanning CENTER")
    center_dist = look_at(CENTER_ANGLE)

    print("Scanning RIGHT")
    right_dist = look_at(RIGHT_ANGLE)

    print("Scanning LEFT")
    left_dist = look_at(LEFT_ANGLE)

    print("Returning to CENTER")
    look_at(CENTER_ANGLE)

    return center_dist, right_dist, left_dist

# =========================================================
# 7. SMART TURNING
# =========================================================

def pivot_turn_right_smart(target_angle, backup_time):

    stop_car()
    step_wait(100)

    if mpu_available:

        turned_angle = 0.0
        start_time = robot.getTime()
        last_time = robot.getTime()

        turn_right(TURN_SPEED)

        while turned_angle < target_angle - 2.5:

            if robot.step(TIME_STEP) == -1:
                stop_car()
                return False

            now = robot.getTime()
            dt = now - last_time
            last_time = now

            turned_angle += abs(get_gyro_z_dps()) * dt

            if now - start_time > 3.5:
                stop_car()
                print("RIGHT turn timeout")
                return False

    else:
        turn_right(TURN_SPEED)
        if not step_wait(backup_time):
            stop_car()
            return False

    stop_car()
    step_wait(200)

    reset_heading()
    return True


def pivot_turn_left_smart(target_angle, backup_time):

    stop_car()
    step_wait(100)

    if mpu_available:

        turned_angle = 0.0
        start_time = robot.getTime()
        last_time = robot.getTime()

        turn_left(TURN_SPEED)

        while turned_angle < target_angle - 2.5:

            if robot.step(TIME_STEP) == -1:
                stop_car()
                return False

            now = robot.getTime()
            dt = now - last_time
            last_time = now

            turned_angle += abs(get_gyro_z_dps()) * dt

            if now - start_time > 4.0:
                stop_car()
                print("LEFT turn timeout")
                return False

    else:
        turn_left(TURN_SPEED)
        if not step_wait(backup_time):
            stop_car()
            return False

    stop_car()
    step_wait(200)

    reset_heading()
    return True


# =========================================================
# 8. TILT DETECTION
# =========================================================

def is_tilted():

    if not mpu_available:
        return False

    bad = 0

    for _ in range(5):

        angles = read_tilt_angles()

        if angles is None:
            return False

        roll, pitch = angles

        if abs(roll) >= ROLL_LIMIT or abs(pitch) >= PITCH_LIMIT:
            bad += 1

        if not step_wait(5):
            return False

    return bad >= 4


# =========================================================
# 9. TILT RECOVERY
# =========================================================

def recover_from_tilt():

    global current_speed

    stop_car()
    print("TILT DANGER!")

    start_time = robot.getTime()

    while robot.getTime() - start_time < 5.0:

        if robot.step(TIME_STEP) == -1:
            stop_car()
            return False

        angles = read_tilt_angles()

        if angles is None:
            stop_car()
            print("IMU ERROR!")
            return False

        roll, pitch = angles

        if abs(roll) < SAFE_TILT_ANGLE and abs(pitch) < SAFE_TILT_ANGLE:

            stop_car()
            step_wait(200)

            if not pivot_turn_right_smart(90.0, TURN_90_MS):
                stop_car()
                return False

            current_speed = 110
            forward_car(current_speed)
            return True

        # Continuously reverse while checking tilt.
        backward_car(100)

    stop_car()
    print("Fallback: LEFT 180")

    if not pivot_turn_left_smart(180.0, TURN_180_MS):
        stop_car()
        return False

    current_speed = 110
    forward_car(current_speed)

    return True


# =========================================================
# 10. OBSTACLE AVOIDANCE
# =========================================================

def avoid_obstacle():

    global current_heading
    global stuck_start_time
    global stuck_ref_distance

    stop_car()
    step_wait(150)

    # Reverse for exactly 300 ms, as in the Arduino code.
    backward_car(MEDIUM_SPEED)
    step_wait(300)

    stop_car()
    step_wait(150)

    
    print("Scanning surroundings...")

    center_dist, right_dist, left_dist = scan_surroundings()

    print(
        "Center:", center_dist,
        "Right:", right_dist,
        "Left:", left_dist
    )

  

    # Invalid readings are treated as zero.
    if center_dist < 0:
        center_dist = 0

    if right_dist < 0:
        right_dist = 0

    if left_dist < 0:
        left_dist = 0

    path_selected = False

    # CENTER has priority.
    if center_dist >= CENTER_CLEAR_DISTANCE:

        print("CENTER clear. Moving straight.")
        forward_car(current_speed)
        path_selected = True

    elif right_dist >= SIDE_CLEAR_DISTANCE:

        print("RIGHT clear. Turning 60 degrees.")

        if not pivot_turn_right_smart(60.0, 420):
            stop_car()
            return

        path_selected = True

    elif left_dist >= SIDE_CLEAR_DISTANCE:

        print("LEFT clear. Turning 60 degrees.")

        if not pivot_turn_left_smart(60.0, 420):
            stop_car()
            return

        path_selected = True

    if path_selected:

        reset_heading()
        stuck_start_time = robot.getTime()
        stuck_ref_distance = -1.0
        return

    print("No direction has required clearance.")
    print("Continuing original fallback logic.")

    # FALLBACK 1: RIGHT 90 degrees.
    print("Turning 90 RIGHT")

    if not pivot_turn_right_smart(90.0, TURN_90_MS):
        stop_car()
        return

    step_wait(150)

    front_dist, _, _ = scan_surroundings()

    print("Front after right turn:", front_dist)

    if front_dist >= CENTER_CLEAR_DISTANCE:

        print("RIGHT path clear. Advancing.")

        reset_heading()
        stuck_start_time = robot.getTime()
        stuck_ref_distance = front_dist
        return

    # FALLBACK 2: LEFT 180 degrees.
    print("Right blocked. Turning 180 LEFT.")

    if not pivot_turn_left_smart(180.0, TURN_180_MS):
        stop_car()
        return

    step_wait(150)

    scan_surroundings()
    front_dist = look_forward()

    print("Front after 180 LEFT:", front_dist)

    if front_dist >= CENTER_CLEAR_DISTANCE:

        print("Path clear after 180 turn.")

        reset_heading()
        stuck_start_time = robot.getTime()
        stuck_ref_distance = front_dist
        return

    # FALLBACK 3: LEFT 90 degrees.
    print("Still blocked. Turning another 90 LEFT.")

    if not pivot_turn_left_smart(90.0, TURN_90_MS):
        stop_car()
        return

    step_wait(150)

    front_dist, _, _ = scan_surroundings()

    print("Front after final LEFT:", front_dist)

    if front_dist >= CENTER_CLEAR_DISTANCE:

        print("Path clear. Escaping dead end.")

        reset_heading()
        stuck_start_time = robot.getTime()
        stuck_ref_distance = front_dist
        return

    print("WARNING: No path has 40 cm clearance. SAFE STOP.")
    stop_car()


# =========================================================
# 11. NO-ECHO HANDLING
# =========================================================

def handle_no_echo():

    global no_echo_streak

    no_echo_streak += 1

    print("No Echo streak:", no_echo_streak)

    if no_echo_streak < 2:

        stop_car()
        step_wait(60)
        return

    print("No Echo: Assume open road.")
    forward_car(MEDIUM_SPEED)


# =========================================================
# 12. INITIALIZATION
# =========================================================

print("====================================")
print(" SPECTRE-32 WEBOTS CONTROLLER")
print("====================================")

print("Left motors:", left_motor_names)
print("Right motors:", right_motor_names)
print("Distance sensor: ds_center")
print("Servo motor: scan_servo")

print("Left max velocity:", left_max_velocity)
print("Right max velocity:", right_max_velocity)

stop_car()

if mpu_available:
    calibrate_gyro()

reset_heading()

stuck_start_time = robot.getTime()

print("SPECTRE-32 READY")

step_wait(1000)


# =========================================================
# 13. MAIN CONTROL LOOP
# =========================================================

while robot.step(TIME_STEP) != -1:

    # TILT CHECK HAS FIRST PRIORITY.
    if mpu_available and is_tilted():

        if not recover_from_tilt():
            stop_car()
            step_wait(2000)

        continue

    # Read front distance.
    distance = look_forward()

    if distance < 0:

        print("Front distance: NO ECHO")
        handle_no_echo()
        continue

    print("Front distance:", round(distance, 1), "cm")

    no_echo_streak = 0

    # STUCK DETECTION.
    if (
        stuck_ref_distance >= 0
        and abs(distance - stuck_ref_distance) <= 3.0
    ):

        if robot.getTime() - stuck_start_time >= 3.0:

            print("Possible stuck condition detected.")

            stuck_start_time = robot.getTime()
            stuck_ref_distance = distance

            avoid_obstacle()
            continue

    else:

        stuck_ref_distance = distance
        stuck_start_time = robot.getTime()

    # OBSTACLE CHECK.
    if distance <= STOP_DISTANCE:

        print("Obstacle detected!")
        avoid_obstacle()
        continue

    # SPEED CONTROL.
    if distance <= SLOW_DISTANCE:

        current_speed = LOW_SPEED

    elif distance <= 50.0:

        current_speed = MEDIUM_SPEED

    else:

        current_speed = MAX_SPEED

    # HEADING UPDATE.
    update_heading()

    # MOVE FORWARD.
    forward_car(current_speed)

    step_wait(30)


# =========================================================
# END
# =========================================================

stop_car()
print("SPECTRE-32 controller stopped.")