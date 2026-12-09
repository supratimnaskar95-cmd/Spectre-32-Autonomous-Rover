import os
import sys
from stable_baselines3 import PPO

PROJECT_DIR = r"D:\C_Arduino\Echo\Spectre-32-Simulation"
AI_DIR = os.path.join(PROJECT_DIR, "AI_Training")
sys.path.insert(0, AI_DIR)

from environment import Spectre32Env

MODEL_PATH = os.path.join(AI_DIR, "models", "spectre32_gps_nav_final.zip")

env = Spectre32Env()
model = PPO.load(MODEL_PATH, env=env, device="cpu")

TEST_EPISODES = 10
success_count = 0

try:
    for ep in range(1, TEST_EPISODES + 1):
        obs, _ = env.reset()
        done = False
        total_reward = 0.0

        while not done:
            # deterministic=True মানে কোনো এলোমেলো চাল নয়, সেরা সিদ্ধান্ত নেবে
            action, _ = model.predict(obs, deterministic=True)
            obs, reward, terminated, truncated, info = env.step(action)
            total_reward += reward
            done = terminated or truncated

        if info.get("goal_reached"):
            success_count += 1
            status = "GOAL REACHED!"
        elif terminated:
            status = "COLLISION"
        else:
            status = "TIMEOUT (600 steps)"

        print(f"Episode {ep}/{TEST_EPISODES} -> {status} | Total Reward: {total_reward:.2f}")

    print(f"\n==========================================")
    print(f"FINAL SCORE: {success_count}/{TEST_EPISODES} Goals Reached ({(success_count/TEST_EPISODES)*100:.0f}%)")
    print(f"==========================================")

except KeyboardInterrupt:
    print("\nTest stopped by user.")

finally:
    env.close()
