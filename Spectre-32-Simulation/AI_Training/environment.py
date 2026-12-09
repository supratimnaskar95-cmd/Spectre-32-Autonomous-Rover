import socket
import json
import numpy as np
import gymnasium as gym
from gymnasium import spaces


class Spectre32Env(gym.Env):
    metadata = {"render_modes": []}

    def __init__(self):
        super().__init__()

        self.HOST = "127.0.0.1"
        self.PORT = 5005
        self.TIMEOUT = 60

        self.MAX_DISTANCE = 200.0
        self.COLLISION_DISTANCE = 18.0
        self.SCAN_DISTANCE = 45.0

        self.MAX_GOAL_DISTANCE = 25.0   # meters (arena scale)
        self.GOAL_REACHED_RADIUS = 0.45 # meters (45 cm radius)

        self.MAX_STEPS = 600
        self.current_step = 0

        # 0=Forward, 1=Left 60, 2=Right 60, 3=Left 90, 4=Right 90, 5=U-Turn 180
        self.action_space = spaces.Discrete(6)

        # Normalized [center, right, left, goal_dist, goal_angle]
        # Sensor & goal_dist in [0.0, 1.0], goal_angle in [-1.0, 1.0]
        self.observation_space = spaces.Box(
            low=np.array([0.0, 0.0, 0.0, 0.0, -1.0], dtype=np.float32),
            high=np.array([1.0, 1.0, 1.0, 1.0, 1.0], dtype=np.float32),
            dtype=np.float32
        )

        self.sock = None
        self.buffer = b""
        self.prev_obs = None
        self.prev_goal_dist = None
        self.turn_streak = 0
        

    # -----------------------------------------------------
    # TCP CONNECTION
    # -----------------------------------------------------

    def connect(self):
        if self.sock is not None:
            return

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.settimeout(self.TIMEOUT)

        try:
            self.sock.connect((self.HOST, self.PORT))
        except OSError:
            self.sock.close()
            self.sock = None
            raise RuntimeError(
                "Cannot connect to Webots Bridge. "
                "Start the Webots simulation first."
            )

        self.buffer = b""
        print("Connected to SPECTRE-32 Webots Bridge.")

    def receive_response(self):
        while b"\n" not in self.buffer:
            chunk = self.sock.recv(4096)
            if not chunk:
                raise ConnectionError("Webots Bridge disconnected.")
            self.buffer += chunk

        line, self.buffer = self.buffer.split(b"\n", 1)
        return json.loads(line.decode("utf-8"))

    def send_request(self, message):
        self.connect()
        data = (json.dumps(message) + "\n").encode("utf-8")
        self.sock.sendall(data)

        response = self.receive_response()
        if response.get("status") != "ok":
            raise RuntimeError(
                "Webots Bridge error: "
                + str(response.get("message", "Unknown error"))
            )

        return response

    # -----------------------------------------------------
    # NORMALIZE OBSERVATION
    # -----------------------------------------------------

    def normalize_distance(self, distance):
        try:
            distance = float(distance)
        except (TypeError, ValueError):
            return 1.0

        # No Echo or invalid reading = open road
        if not np.isfinite(distance) or distance <= 0:
            return 1.0

        distance = min(distance, self.MAX_DISTANCE)
        return distance / self.MAX_DISTANCE

    def process_observation(self, observation):
        center = self.normalize_distance(observation.get("center", -1))
        right = self.normalize_distance(observation.get("right", -1))
        left = self.normalize_distance(observation.get("left", -1))

        raw_goal_dist = float(observation.get("goal_dist", self.MAX_GOAL_DISTANCE))
        raw_goal_angle = float(observation.get("goal_angle", 0.0))

        norm_goal_dist = float(np.clip(raw_goal_dist / self.MAX_GOAL_DISTANCE, 0.0, 1.0))
        norm_goal_angle = float(np.clip(raw_goal_angle / 180.0, -1.0, 1.0))

        obs_array = np.array(
            [center, right, left, norm_goal_dist, norm_goal_angle],
            dtype=np.float32
        )
        return obs_array, raw_goal_dist, raw_goal_angle

    # -----------------------------------------------------
    # RESET
    # -----------------------------------------------------

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        advance_goal = bool(self.prev_goal_dist is not None and self.prev_goal_dist <= self.GOAL_REACHED_RADIUS)
        self.current_step = 0
        self.turn_streak = 0

        response = self.send_request({"command": "reset", "advance_goal": advance_goal})
        observation, raw_goal_dist, _ = self.process_observation(response["observation"])
        self.prev_obs = observation.copy()
        self.prev_goal_dist = raw_goal_dist
        

        return observation, {}


    # -----------------------------------------------------
    # STEP & GOAL-GUIDED REWARD SYSTEM
    # -----------------------------------------------------

    def step(self, action):
        action = int(action)
        if not self.action_space.contains(action):
            raise ValueError("Invalid PPO action: " + str(action))

        # Distances BEFORE taking the action
        prev_center = float(self.prev_obs[0]) * self.MAX_DISTANCE
        prev_right = float(self.prev_obs[1]) * self.MAX_DISTANCE
        prev_left = float(self.prev_obs[2]) * self.MAX_DISTANCE
        prev_goal_angle = float(self.prev_obs[4]) * 180.0

        response = self.send_request({"command": "step", "action": action})
        action_rejected = response.get("action_rejected", False)
        observation, goal_dist_m, goal_angle_deg = self.process_observation(response["observation"])

        self.current_step += 1

        # Distances AFTER taking the action
        center_cm = float(observation[0]) * self.MAX_DISTANCE
        right_cm = float(observation[1]) * self.MAX_DISTANCE
        left_cm = float(observation[2]) * self.MAX_DISTANCE

        terminated = False
        truncated = False
        goal_reached = False

        # =====================================================
        # GOAL-ORIENTED + OBSTACLE-AWARE PPO REWARD SYSTEM
        # =====================================================
        progress = self.prev_goal_dist - goal_dist_m
        heading_bonus = 0.3 * (1.0 - abs(goal_angle_deg) / 180.0)
        step_penalty = -0.05

        if action == 0:
            self.turn_streak = 0
        else:
            self.turn_streak += 1

        if goal_dist_m <= self.GOAL_REACHED_RADIUS:
            # 1. Reached GOAL_B!
            reward = 100.0
            terminated = True
            goal_reached = True

        elif center_cm <= self.COLLISION_DISTANCE:
            # 2. Collision / too close to obstacle
            reward = -20.0
            terminated = True

        elif action_rejected:
            reward = -2.0

        elif prev_center > self.SCAN_DISTANCE:
            # Open road ahead
            if action == 0:
                reward = (progress * 15.0) + heading_bonus + step_penalty
            else:
                angle_improved = abs(prev_goal_angle) - abs(goal_angle_deg)
                reward = (angle_improved / 60.0) - 0.35 + step_penalty

        else:
            # Obstacle detected ahead (<= 45 cm)
            if action == 0:
                reward = -3.0
            elif prev_left >= 60.0 or prev_right >= 60.0:
                if action == 1:
                    reward = (3.5 if prev_goal_angle > 0 else 2.5) if prev_left >= prev_right else -1.5
                elif action == 2:
                    reward = (3.5 if prev_goal_angle <= 0 else 2.5) if prev_right >= prev_left else -1.5
                else:
                    reward = -2.0
            else:
                if action in (3, 4):
                    reward = 4.5 if center_cm > self.SCAN_DISTANCE else 2.0
                elif action == 5:
                    reward = 3.5 if center_cm > self.SCAN_DISTANCE else 0.5
                else:
                    reward = -2.0

        # এক জায়গায় দাঁড়িয়ে বারবার ঘুরপাক খেলে পেনাল্টি
        if not terminated and self.turn_streak > 4:
            reward -= 1.5

        

        if self.current_step >= self.MAX_STEPS:
            truncated = True

        self.prev_obs = observation.copy()
        self.prev_goal_dist = goal_dist_m

        action_names = {
            0: "FORWARD",
            1: "LEFT 60",
            2: "RIGHT 60",
            3: "LEFT 90",
            4: "RIGHT 90",
            5: "U-TURN 180"
        }

        print("\n========== SPECTRE-32 ==========")
        print("Step:", self.current_step, "| Goal Reached:", goal_reached)
        print("Action:", action_names[action])
        print(f"Center: {center_cm:.1f} cm | Right: {right_cm:.1f} cm | Left: {left_cm:.1f} cm")
        print(f"Goal Dist: {goal_dist_m:.2f} m | Goal Angle: {goal_angle_deg:.1f} deg")
        print("Reward:", round(reward, 3), "| Collision:", terminated and not goal_reached)
        print("================================\n")

        info = {
            "center_distance_cm": center_cm,
            "right_distance_cm": right_cm,
            "left_distance_cm": left_cm,
            "goal_distance_m": goal_dist_m,
            "goal_angle_deg": goal_angle_deg,
            "goal_reached": goal_reached,
            "obstacle_detected": center_cm <= self.SCAN_DISTANCE,
            "action": action,
            "action_rejected": action_rejected
        }

        return observation, reward, terminated, truncated, info

    # -----------------------------------------------------
    # CLOSE
    # -----------------------------------------------------

    def close(self):
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None
            self.buffer = b""
        print("SPECTRE-32 Environment closed.")
