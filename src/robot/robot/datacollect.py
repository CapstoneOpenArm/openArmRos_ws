from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
print(f"REPO: {REPO}")
DEFAULT_URDF = REPO / "src/openarm_description/assets/robot/openarm_v1.0/urdf/example/v1.urdf"
print(f"DEFAULT_URDF: {DEFAULT_URDF}")