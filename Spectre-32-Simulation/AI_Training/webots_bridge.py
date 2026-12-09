
from controller import Supervisor
import socket
import json
import math
import time

# ==========================================
# SPECTRE-32 WEBOTS TCP BRIDGE
# ==========================================

robot = Supervisor()

TIME_STEP = 16
HOST = "127.0.0.1"
PORT = 5005

# Motor configuration
left_names = ["wheel1", "wheel3"]
right_names = ["wheel2", "wheel4"]

left_motors = []
right_motors = []

def get_device(name):
    device = robot.getDevice(name)

    if device is None:
        raise RuntimeError("Device not found: " + name)

    return device


for name in left_names:
    motor = get_device(name)
    motor.setPosition(float("inf"))
    motor.setVelocity(0.0)
    left_motors.append(motor)

for name in right_names:
    motor = get_device(name)
    motor.setPosition(float("inf"))
    motor.setVelocity(0.0)
    right_motors.append(motor)


# Distance sensors
center = get_device("ds_center")
right = get_device("ds_right")
left = get_device("ds_left")

for sensor in [center, right, left]:
    sensor.enable(TIME_STEP)


MAX_SPEED = min(
    motor.getMaxVelocity()
    for motor in left_motors + right_motors
)

MOVE_SPEED = MAX_SPEED * 0.35
TURN_SPEED = MAX_SPEED * 0.30

ACTION_DURATION = 10


# ==========================================
# SUPERVISOR RESET CONFIGURATION
# ==========================================

robot_node = robot.getSelf()

translation_field = robot_node.getField("translation")
rotation_field = robot_node.getField("rotation")

initial_translation = translation_field.getSFVec3f()
initial_rotation = rotation_field.getSFRotation()


def stop():
    for motor in left_motors + right_motors:
        motor.setVelocity(0.0)


def set_motors(left_speed, right_speed):

    for motor in left_motors:
        motor.setVelocity(left_speed)

    for motor in right_motors:
        motor.setVelocity(right_speed)


# ==========================================
# SENSOR READING
# ==========================================

def read_distance(sensor):

    value = sensor.getValue()

    if not math.isfinite(value) or value < 0:
        return -1.0

    # Webots lookupTable values are in metres.
    return value * 100.0


def get_observation():

    return {
        "center": read_distance(center),
        "right": read_distance(right),
        "left": read_distance(left)
    }


# ==========================================
# SIMULATION RESET
# ==========================================

def reset_robot():

    stop()

    translation_field.setSFVec3f(initial_translation)
    rotation_field.setSFRotation(initial_rotation)

    robot_node.resetPhysics()

    for _ in range(3):
        if robot.step(TIME_STEP) == -1:
            return False

    stop()

    return True


# ==========================================
# ACTION EXECUTION
# ==========================================

def execute_action(action):

    if action == 0:
        # Forward
        set_motors(MOVE_SPEED, MOVE_SPEED)

    elif action == 1:
        # Turn left
        set_motors(-TURN_SPEED, TURN_SPEED)

    elif action == 2:
        # Turn right
        set_motors(TURN_SPEED, -TURN_SPEED)

    else:
        stop()
        raise ValueError("Unknown action")

    for _ in range(ACTION_DURATION):

        if robot.step(TIME_STEP) == -1:
            stop()
            return False

    stop()
    return True


# ==========================================
# TCP SERVER
# ==========================================

server = socket.socket(
    socket.AF_INET,
    socket.SOCK_STREAM
)

server.setsockopt(
    socket.SOL_SOCKET,
    socket.SO_REUSEADDR,
    1
)

server.bind((HOST, PORT))
server.listen(1)
server.settimeout(0.1)

print("================================")
print("SPECTRE-32 WEBOTS BRIDGE")
print("================================")
print("Waiting for AI Training Program...")
print("Address:", HOST, PORT)


try:

    while robot.step(TIME_STEP) != -1:

        try:
            connection, address = server.accept()

        except socket.timeout:
            continue

        print("AI Training connected:", address)

        connection.settimeout(None)
        buffer = b""

        with connection:

            while robot.step(TIME_STEP) != -1:

                chunk = connection.recv(4096)

                if not chunk:
                    break

                buffer += chunk

                while b"\n" in buffer:

                    line, buffer = buffer.split(
                        b"\n", 1
                    )

                    try:

                        request = json.loads(
                            line.decode("utf-8")
                        )

                        command = request.get("command")

                        if command == "reset":

                            success = reset_robot()

                            if not success:
                                break

                            response = {
                                "status": "ok",
                                "observation": get_observation()
                            }

                        elif command == "step":

                            action = int(
                                request.get("action", -1)
                            )

                            success = execute_action(action)

                            if not success:
                                break

                            response = {
                                "status": "ok",
                                "observation": get_observation()
                            }

                        else:

                            response = {
                                "status": "error",
                                "message": "Unknown command"
                            }

                    except Exception as error:

                        response = {
                            "status": "error",
                            "message": str(error)
                        }

                    connection.sendall(
                        (
                            json.dumps(response) + "\n"
                        ).encode("utf-8")
                    )

        stop()
        print("AI Training disconnected.")

finally:

    stop()
    server.close()

    print("SPECTRE-32 BRIDGE STOPPED")

