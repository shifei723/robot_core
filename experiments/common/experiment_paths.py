"""Repository paths shared by experiment entry points; no ROS import or cwd change."""
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
EXPERIMENTS_ROOT = ROOT / 'experiments'
PLANNER_ROOT = ROOT / 'navigation/HAVEN-Planner'


def configure_imports():
    """Keep cross-scenario helpers importable without copying their implementation."""
    for name in ('common', 'indoor_navigation', 'dynamic_navigation',
                 'height_adaptation', 'perception_frs'):
        path = str(EXPERIMENTS_ROOT / name)
        if path not in sys.path:
            sys.path.append(path)
