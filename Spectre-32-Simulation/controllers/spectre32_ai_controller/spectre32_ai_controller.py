from controller import Supervisor
import socket
import json
import math
import statistics
import random



# =========================================================
# SPECTRE-32 : PPO AI TRAINING CONTROLLER (CLEAN & FIXED)
# Automatic Servo Scan + Gyro Turning + Safety Stop + TCP
# PPO Actions: 0=Forward, 1=Left, 2=Right
# =========================================================

robot = Supervisor()
TIME_STEP = 16

HOST = "127.0.0.1"
PORT = 5005

robot_node = robot.getSelf()
if robot_node is None:
    raise RuntimeError("Supervisor must be enabled in Webots (set supervisor TRUE in .wbt).")

translation_field = robot_node.getField("translation")
rotation_field = robot_node.getField("rotation")

initial_translation = translation_field.getSFVec3f()
initial_rotation = rotation_field.getSFRotation()
goal_node = robot.getFromDef("GOAL_B")
if goal_node is None:
    raise RuntimeError("DEF GOAL_B not found in Webots world (.wbt).")
goal_translation_field = goal_node.getField("translation")
initial_goal_translation = goal_translation_field.getSFVec3f()

GOAL_POSITIONS = [
    initial_goal_translation,
    [-7.5,  7.5, 0.005],   # উপরের বাম কোনা
    [-7.5, -6.5, 0.005],   # নিচের বাম কোনা
    [ 7.5, -6.5, 0.005],   # নিচের ডান কোনা
    [ 0.0,  7.0, 0.005],   # উপরের মাঝখান
    [ 0.0, -2.0, 0.005],   # অ্যারেনার মাঝখান
]
goal_index = 0




# =========================================================
# 1. MOTORS
# =========================================================

left_motor_names = ["wheel1", "wheel3"]
right_motor_names = ["wheel2", "wheel4"]


def get_required_device(name):
    device = robot.getDevice(name)
    if device is None:
        raise RuntimeError("Webots device not found: " + name)
    return device


left_motors = []
right_motors = []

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

left_max_velocity = min(m.getMaxVelocity() for m in left_motors)
right_max_velocity = min(m.getMaxVelocity() for m in right_motors)


# =========================================================
# 2. SPEED & SAFETY SETTINGS
# =========================================================

MEDIUM_SPEED = 160
TURN_SPEED = 160

MAX_PWM = 255
TRIM_FACTOR = 1.00


def pwm_to_velocity(pwm, max_velocity):
    pwm = max(0, min(MAX_PWM, pwm))
    return (pwm / 255.0) * max_velocity


MOVE_SPEED = pwm_to_velocity(MEDIUM_SPEED, left_max_velocity)
RIGHT_MOVE_SPEED = pwm_to_velocity(int(MEDIUM_SPEED * TRIM_FACTOR + 0.5), right_max_velocity)
TURN_LEFT_SPEED = pwm_to_velocity(TURN_SPEED, left_max_velocity)
TURN_RIGHT_SPEED = pwm_to_velocity(TURN_SPEED, right_max_velocity)

# Emergency collision guard (keeps robot from crashing hard into walls)
STOP_DISTANCE_CM = 18.0
MAX_SENSOR_DISTANCE_CM = 200.0


# =========================================================
# 3. MOTOR CONTROL
# =========================================================

def set_left_side(speed):
    for motor in left_motors:
        motor.setVelocity(speed)


def set_right_side(speed):
    for motor in right_motors:
        motor.setVelocity(speed)


def stop():
    for motor in left_motors + right_motors:
        motor.setVelocity(0.0)


def forward_car():
    set_left_side(MOVE_SPEED)
    set_right_side(RIGHT_MOVE_SPEED)


def turn_left():
    set_left_side(-TURN_LEFT_SPEED)
    set_right_side(TURN_RIGHT_SPEED)


def turn_right():
    set_left_side(TURN_LEFT_SPEED)
    set_right_side(-TURN_RIGHT_SPEED)


# =========================================================
# 4. DISTANCE SENSOR + SERVO
# =========================================================

sensor = get_required_device("ds_center")
sensor.enable(TIME_STEP)

servo = get_required_device("scan_servo")
servo.setVelocity(8.0)  # Faster sweep: 120 deg takes ~262 ms (17 steps)

CENTER_ANGLE = 0.0
RIGHT_ANGLE = -1.0472
LEFT_ANGLE = 1.0472

SERVO_SETTLE_STEPS = 18
SENSOR_SAMPLES = 2


def wait_steps(count):
    for _ in range(count):
        if robot.step(TIME_STEP) == -1:
            return False
    return True


def read_distance():
    value = sensor.getValue()
    if not math.isfinite(value) or value < 0:
        return -1.0

    distance = value * 100.0
    if distance > MAX_SENSOR_DISTANCE_CM:
        return -1.0

    return distance


def stable_distance_cm():
    readings = []
    for _ in range(SENSOR_SAMPLES):
        if robot.step(TIME_STEP) == -1:
            return -1.0
        distance = read_distance()
        if distance > 0:
            readings.append(distance)

    if not readings:
        return -1.0

    return float(statistics.median(readings))


def scan_at(angle):
    servo.setPosition(angle)
    if not wait_steps(SERVO_SETTLE_STEPS):
        return -1.0
    return stable_distance_cm()


def scan_directions():
    stop()

    center = scan_at(CENTER_ANGLE)
    right = scan_at(RIGHT_ANGLE)
    left = scan_at(LEFT_ANGLE)

    servo.setPosition(CENTER_ANGLE)
    if not wait_steps(SERVO_SETTLE_STEPS):
        return None

    print(
        "SCAN | Center:", round(center, 1),
        "Right:", round(right, 1),
        "Left:", round(left, 1)
    )

    return {
        "center": center,
        "right": right,
        "left": left
    }


def get_goal_info():
    rx, ry, _ = translation_field.getSFVec3f()
    gx, gy, _ = goal_translation_field.getSFVec3f()

    goal_dist = math.hypot(gx - rx, gy - ry)
    target_angle = math.atan2(gy - ry, gx - rx)

    if mpu_available and imu is not None:
        robot_yaw = imu.getRollPitchYaw()[2]
    else:
        ax, ay, az, angle = rotation_field.getSFRotation()
        robot_yaw = angle if az >= 0 else -angle

    diff = math.atan2(math.sin(target_angle - robot_yaw), math.cos(target_angle - robot_yaw))
    goal_angle_deg = math.degrees(diff)
    return float(goal_dist), float(goal_angle_deg)


def get_observation(force_full_scan=False):
    center = read_distance()
    goal_dist, goal_angle = get_goal_info()

    if not force_full_scan and (center < 0 or center > 45.0):
        return {
            "center": center,
            "right": -1.0,
            "left": -1.0,
            "goal_dist": goal_dist,
            "goal_angle": goal_angle,
        }

    scan = scan_directions()
    if scan is None:
        raise RuntimeError("Sensor scan failed.")
    scan["goal_dist"] = goal_dist
    scan["goal_angle"] = goal_angle
    return scan




# =========================================================
# 5. GYRO + IMU
# =========================================================

gyro = None
imu = None
mpu_available = False
gyro_z_offset = 0.0

try:
    gyro = get_required_device("gyro")
    imu = get_required_device("imu")
    gyro.enable(TIME_STEP)
    imu.enable(TIME_STEP)
    mpu_available = True
except Exception as error:
    print("Gyro/IMU unavailable:", error)


def calibrate_gyro():
    global gyro_z_offset
    if not mpu_available:
        return

    values = []
    print("Gyro calibration. Keep robot still.")
    for _ in range(80):
        if robot.step(TIME_STEP) == -1:
            return
        gz = gyro.getValues()[2]
        if math.isfinite(gz):
            values.append(gz)

    if values:
        gyro_z_offset = sum(values) / len(values)
    print("Gyro calibration complete:", gyro_z_offset)


def get_gyro_z_dps():
    if not mpu_available:
        return 0.0
    gz = gyro.getValues()[2] - gyro_z_offset
    dps = math.degrees(gz)
    if abs(dps) < 0.6:
        return 0.0
    return dps


# =========================================================
# 6. GYRO TURNING
# =========================================================

TURN_TARGET_ANGLE = 60.0
TURN_TOLERANCE = 2.5

TURN_BACKUP_MS = 420
LEFT_TURN_TIMEOUT = 4.0
RIGHT_TURN_TIMEOUT = 3.5


def pivot_turn(direction, target_angle=TURN_TARGET_ANGLE):
    stop()
    if not wait_steps(4):
        return False

    if not mpu_available:
        print("Gyro unavailable. Using timed turn.")
        if direction == "left":
            turn_left()
        else:
            turn_right()

        success = wait_steps(max(1, int(math.ceil(TURN_BACKUP_MS / TIME_STEP))))
        stop()
        return success

    turned_angle = 0.0
    start_time = robot.getTime()
    last_time = start_time
    timeout = 6.5 if target_angle > 100.0 else (LEFT_TURN_TIMEOUT if direction == "left" else RIGHT_TURN_TIMEOUT)


    if direction == "left":
        turn_left()
    else:
        turn_right()

    while turned_angle < target_angle - TURN_TOLERANCE:
        if robot.step(TIME_STEP) == -1:
            stop()
            return False

        now = robot.getTime()
        dt = now - last_time
        last_time = now
        turned_angle += abs(get_gyro_z_dps()) * dt

        if now - start_time > timeout:
            print(direction.upper(), "turn timeout. Backing up...")
            set_left_side(-MOVE_SPEED)
            set_right_side(-RIGHT_MOVE_SPEED)
            wait_steps(22)
            stop()
            return True

    stop()
    print(direction.upper(), "turn completed:", round(turned_angle, 2))
    return wait_steps(8)


# =========================================================
# 7. PPO ACTION EXECUTION (FREE LEARNING + SAFETY STOP)
# =========================================================

ACTION_DURATION = 40


def execute_forward():
    servo.setPosition(CENTER_ANGLE)
    forward_car()

    for _ in range(ACTION_DURATION):
        if robot.step(TIME_STEP) == -1:
            stop()
            return False

        distance = read_distance()
        if 0 < distance <= 45.0:
            stop()
            print("EMERGENCY STOP (<= 45.0 cm).")
            return True

    
    return True


def execute_action(action):
    if action == 0:
        print("PPO ACTION: FORWARD")
        success = execute_forward()
    elif action == 1:
        print("PPO ACTION: LEFT 60")
        success = pivot_turn("left", 60.0)
    elif action == 2:
        print("PPO ACTION: RIGHT 60")
        success = pivot_turn("right", 60.0)
    elif action == 3:
        print("PPO ACTION: LEFT 90")
        success = pivot_turn("left", 90.0)
    elif action == 4:
        print("PPO ACTION: RIGHT 90")
        success = pivot_turn("right", 90.0)
    elif action == 5:
        print("PPO ACTION: U-TURN 180")
        success = pivot_turn("right", 180.0)


    else:
        stop()
        raise ValueError("Invalid PPO action: " + str(action))

    return success



# =========================================================
# 8. ROBOT RESET
# =========================================================

def reset_robot(advance_goal=False):
    global goal_index
    stop()
    translation_field.setSFVec3f(initial_translation)
    rotation_field.setSFRotation(initial_rotation)
    robot_node.resetPhysics()

    if advance_goal:
        goal_index += 1
        next_goal = GOAL_POSITIONS[goal_index % len(GOAL_POSITIONS)]
        goal_translation_field.setSFVec3f(next_goal)
        print(f"GOAL COMPLETED! MOVING GOAL_B TO: ({next_goal[0]:.2f}, {next_goal[1]:.2f})")
    else:
        current_goal = GOAL_POSITIONS[goal_index % len(GOAL_POSITIONS)]
        goal_translation_field.setSFVec3f(current_goal)
        print(f"KEEPING GOAL_B AT: ({current_goal[0]:.2f}, {current_goal[1]:.2f})")

    servo.setPosition(CENTER_ANGLE)
    if not wait_steps(SERVO_SETTLE_STEPS):
        return False

    stop()
    return True




# =========================================================
# 9. TCP SERVER
# =========================================================

server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
server.bind((HOST, PORT))
server.listen(1)
server.settimeout(0.1)


def send_response(connection, response):
    data = (json.dumps(response) + "\n").encode("utf-8")
    connection.sendall(data)


# =========================================================
# 10. INITIALIZATION
# =========================================================

print("====================================")
print(" SPECTRE-32 PPO AI CONTROLLER")
print("====================================")
print("PPO Actions: 0=Forward, 1=Left, 2=Right")
print("Emergency Stop distance:", STOP_DISTANCE_CM, "cm")
print("Gyro available:", mpu_available)

stop()
if mpu_available:
    calibrate_gyro()

print("SPECTRE-32 PPO BRIDGE READY")
print("Waiting for AI Training...")
print("TCP:", HOST, PORT)


# =========================================================
# 11. MAIN TCP LOOP
# =========================================================

connection = None

try:
    while robot.step(TIME_STEP) != -1:
        try:
            connection, address = server.accept()
        except socket.timeout:
            continue

        print("PPO connected:", address)
        connection.settimeout(None)
        buffer = b""

        with connection:
            while robot.step(TIME_STEP) != -1:
                try:
                    chunk = connection.recv(4096)
                except OSError:
                    break

                if not chunk:
                    break

                buffer += chunk

                while b"\n" in buffer:
                    line, buffer = buffer.split(b"\n", 1)
                    if not line.strip():
                        continue

                    try:
                        request = json.loads(line.decode("utf-8"))
                        command = request.get("command")

                        if command == "reset":
                            advance_goal = bool(request.get("advance_goal", False))
                            success = reset_robot(advance_goal)
                            if not success:
                                response = {"status": "error", "message": "Robot reset failed"}
                            else:
                                response = {"status": "ok", "observation": get_observation()}

                        elif command == "step":
                            action = int(request.get("action", -1))
                            success = execute_action(action)
                            if not success:
                                response = {"status": "error", "message": "Action execution failed"}
                            else:
                                response = {
                                    "status": "ok",
                                    "observation": get_observation(),
                                    "action_rejected": False
                                }

                        elif command == "unstuck":
                            print("UNSTUCK: Backing up and scanning...")
                            set_left_side(-MOVE_SPEED)
                            set_right_side(-RIGHT_MOVE_SPEED)
                            wait_steps(25)
                            stop()
                            response = {
                                "status": "ok",
                                "observation": get_observation(force_full_scan=True)
                            }

                        else:
                            response = {"status": "error", "message": "Unknown command"}


                        send_response(connection, response)

                    except Exception as error:
                        print("TCP request error:", error)
                        try:
                            send_response(connection, {"status": "error", "message": str(error)})
                        except OSError:
                            break

        stop()
        print("PPO disconnected.")
        connection = None

finally:
    stop()
    if connection is not None:
        try:
            connection.close()
        except OSError:
            pass
    server.close()
    print("SPECTRE-32 PPO CONTROLLER STOPPED")