import os
import torch
import torch.nn as nn
from stable_baselines3 import PPO

AI_DIR = r"D:\C_Arduino\Echo\Spectre-32-Simulation\AI_Training"
MODEL_PATH = os.path.join(AI_DIR, "models", "spectre32_gps_nav_final.zip")
OUT_PATH = os.path.join(AI_DIR, "ai_brain.ino")

print("Loading PPO model:", MODEL_PATH)
model = PPO.load(MODEL_PATH, device="cpu")

layers = []
for m in model.policy.mlp_extractor.policy_net:
    if isinstance(m, nn.Linear):
        layers.append((m.weight.detach().numpy(), m.bias.detach().numpy(), "tanh"))
    elif isinstance(m, nn.ReLU):
        layers[-1] = (layers[-1][0], layers[-1][1], "relu")

act_layer = model.policy.action_net
layers.append((act_layer.weight.detach().numpy(), act_layer.bias.detach().numpy(), "linear"))

def format_array(name, arr):
    flat = arr.flatten()
    vals = ", ".join(f"{v:.6f}f" for v in flat)
    return f"const float {name}[{len(flat)}] = {{{vals}}};\n"

with open(OUT_PATH, "w", encoding="utf-8") as f:
    f.write("// Auto-generated from spectre32_gps_nav_final.zip\n")
    f.write("#include <math.h>\n\n")
    for idx, (w, b, act) in enumerate(layers):
        f.write(f"// Layer {idx}: in={w.shape[1]}, out={w.shape[0]}, act={act}\n")
        f.write(format_array(f"W{idx}", w))
        f.write(format_array(f"B{idx}", b))
        f.write("\n")

    in_dim = layers[0][0].shape[1]
    out_dim = layers[-1][0].shape[0]
    f.write(f"""
int predictAIAction(float center_cm, float right_cm, float left_cm, float goal_dist_m, float goal_angle_deg) {{
  float norm_c = (center_cm <= 0.0f) ? 1.0f : fminf(center_cm, 200.0f) / 200.0f;
  float norm_r = (right_cm  <= 0.0f) ? 1.0f : fminf(right_cm,  200.0f) / 200.0f;
  float norm_l = (left_cm   <= 0.0f) ? 1.0f : fminf(left_cm,   200.0f) / 200.0f;
  float norm_gd = fminf(fmaxf(goal_dist_m / 15.0f, 0.0f), 1.0f);
  float norm_ga = fminf(fmaxf(goal_angle_deg / 180.0f, -1.0f), 1.0f);

  float x[{in_dim}] = {{ norm_c, norm_r, norm_l, norm_gd, norm_ga }};
""")
    prev_var = "x"
    prev_size = in_dim
    for idx, (w, b, act) in enumerate(layers):
        out_size = w.shape[0]
        cur_var = f"h{idx}"
        f.write(f"  float {cur_var}[{out_size}];\n")
        f.write(f"  for (int i = 0; i < {out_size}; i++) {{\n")
        f.write(f"    float sum = B{idx}[i];\n")
        f.write(f"    for (int j = 0; j < {prev_size}; j++) sum += W{idx}[i * {prev_size} + j] * {prev_var}[j];\n")
        if act == "tanh":
            f.write(f"    {cur_var}[i] = tanhf(sum);\n")
        elif act == "relu":
            f.write(f"    {cur_var}[i] = (sum > 0.0f) ? sum : 0.0f;\n")
        else:
            f.write(f"    {cur_var}[i] = sum;\n")
        f.write("  }\n")
        prev_var = cur_var
        prev_size = out_size

    f.write(f"""
  int best_action = 0;
  float best_val = {prev_var}[0];
  for (int i = 1; i < {out_dim}; i++) {{
    if ({prev_var}[i] > best_val) {{
      best_val = {prev_var}[i];
      best_action = i;
    }}
  }}
  return best_action;
}}
""")

print("SUCCESS! Generated:", OUT_PATH)
