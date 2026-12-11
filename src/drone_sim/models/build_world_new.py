import math
import json
from pathlib import Path

# ============================================================
# FILE PATHS
# ============================================================

package_root = Path(__file__).resolve().parent.parent
parameters_path = package_root / 'tether_package' / 'parameters' / 'tether_parameters.json'
models_dir = package_root / 'models'
worlds_dir = package_root / 'worlds'
sdf_path = models_dir / 'tether.sdf'
world_path = worlds_dir / 'my_world.sdf'

models_dir.mkdir(exist_ok=True)
worlds_dir.mkdir(exist_ok=True)

def clamp_min(value, minimum):
    return max(float(value), minimum)

with open(parameters_path, 'r') as f:
    params = json.load(f)

length = clamp_min(params.get("length", 0.05), 0.01)

radius = clamp_min(params.get("radius", 0.003), 0.001) + 0.20

theta = math.radians(5)

num_links = math.pi / math.atan(
    (length * math.cos(theta)) / (2 * radius)
)

phi = ((num_links - 2) * 180) / num_links

p = (length*math.sin(theta))*num_links

print(f"Angle phi: {phi:.2f} deg")
print(f"Links per turn: {num_links:.2f} and pitch: {p:.4f}")
