import numpy as np
import os
import sys

from stable_baselines3 import PPO
from stable_baselines3.common.monitor import Monitor

PROJECT_DIR = r"D:\C_Arduino\Echo\Spectre-32-Simulation"
AI_DIR = os.path.join(PROJECT_DIR, "AI_Training")

sys.path.insert(0, AI_DIR)

from environment import Spectre32Env

CHECKPOINT_PATH = os.path.join(
    AI_DIR,
    "models",
    "spectre32_fresh_final.zip"
)

env = Spectre32Env()


print("Loading fresh 100,000-step PPO model...")

model = PPO.load(
    CHECKPOINT_PATH,
    env=env,
    device="cpu"
)

print("Model loaded successfully!")
print("Starting robot test...")

try:
        obs, info = env.reset()
        prev_obs = obs.copy()
        stuck_count = 0
        uturn_count = 0
        turn_count = 0



        while True:

            if stuck_count >= 3:
                print("Stuck! Backing up and turning away...")
                res = env.unwrapped.send_request({"command": "unstuck"})
                obs = env.unwrapped.process_observation(res["observation"])
                env.unwrapped.prev_obs = obs.copy()
                turn_act = 3 if obs[2] >= obs[1] else 4
                obs, _, _, _, _ = env.step(turn_act)
                prev_obs = obs.copy()
                stuck_count = 0
                continue
        
            else:
               action, _ = model.predict(obs, deterministic=True)

            if action == 5:
                    uturn_count += 1
                    if uturn_count >= 2:
                        print("Loop detected! Taking 90-deg turn...")
                        action = 3 if obs[2] >= obs[1] else 4
                        uturn_count = 0
            else:
                    uturn_count = 0
            if action != 0:
                turn_count += 1
                if turn_count >= 4:
                   print("Turn loop detected! Breaking out with U-TURN...")
                   action = 5
                   turn_count = 0
            else:
                turn_count = 0


            obs, reward, terminated, truncated, info = env.step(action)

            if np.allclose(obs, prev_obs, atol=0.01) and obs[0] < 0.98:

                stuck_count += 1
            else:
               stuck_count = 0
            prev_obs = obs.copy()

            


except KeyboardInterrupt:
    print("Robot test stopped.")

finally:
    env.close()

