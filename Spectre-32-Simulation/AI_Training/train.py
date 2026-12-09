import os
import sys
import torch

from stable_baselines3 import PPO
from stable_baselines3.common.monitor import Monitor
from stable_baselines3.common.callbacks import CheckpointCallback

# ==========================================
# SPECTRE-32 GPS POINT-TO-POINT PPO TRAINING
# 100,000 TIMESTEPS
# ==========================================

PROJECT_DIR = r"D:\C_Arduino\Echo\Spectre-32-Simulation"
AI_DIR = os.path.join(PROJECT_DIR, "AI_Training")

sys.path.insert(0, AI_DIR)

from environment import Spectre32Env

MODEL_DIR = os.path.join(AI_DIR, "models")
CHECKPOINT_DIR = os.path.join(AI_DIR, "checkpoints")
LOG_DIR = os.path.join(AI_DIR, "logs")

for folder in [MODEL_DIR, CHECKPOINT_DIR, LOG_DIR]:
    os.makedirs(folder, exist_ok=True)

TOTAL_TIMESTEPS = 160000

print("====================================")
print(" SPECTRE-32 GPS NAV PPO TRAINING")
print("====================================")
print("PyTorch:", torch.__version__)
print("CUDA available:", torch.cuda.is_available())
print("Training target:", TOTAL_TIMESTEPS)

env = Monitor(Spectre32Env())

model = PPO.load(
    os.path.join(MODEL_DIR, "spectre32_gps_nav_final.zip"),
    env=env,
    device="cpu",
    tensorboard_log=LOG_DIR
)


checkpoint_callback = CheckpointCallback(
    save_freq=20000,
    save_path=CHECKPOINT_DIR,
    name_prefix="spectre32_gps_nav"
)

try:
    print("\nWaiting for Webots Bridge connection...")
    print("Make sure Webots Training World is running.")

    model.learn(
        total_timesteps=TOTAL_TIMESTEPS,
        callback=checkpoint_callback,
        reset_num_timesteps=True,
        progress_bar=False
    )

    model.save(
        os.path.join(MODEL_DIR, "spectre32_gps_nav_final")
    )

    print("\nTraining completed successfully!")
    print("Final timesteps:", model.num_timesteps)

except KeyboardInterrupt:
    print("\nTraining interrupted.")

    model.save(
        os.path.join(MODEL_DIR, "spectre32_gps_nav_interrupted")
    )

finally:
    env.close()

print("Training program finished.")
