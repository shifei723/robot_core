"""Configuration shared by the maintained raw-sensor experiment entry points."""
import json, os
from pathlib import Path
PACKAGE = Path(__file__).resolve().parents[2]
ROOT = Path(os.environ.get('PERCEPTION_ROOT', str(PACKAGE.parents[1]))).resolve()
OUT = Path(os.environ.get('PERCEPTION_OUTPUT', str(ROOT/'output/raw_sensor_eval_20261204'))).resolve()
MANIFEST = json.loads((PACKAGE/'manifest.json').read_text())
CONFIG = json.loads(Path(os.environ['PERCEPTION_DATASETS']).read_text()) if os.environ.get('PERCEPTION_DATASETS') else MANIFEST
SCENES = {k: str(ROOT/v['path']) for k,v in CONFIG['datasets'].items()}
RATE = float(os.environ.get('PERCEPTION_RATE', '.2'))
DOMAIN_FIRST = int(os.environ.get('PERCEPTION_DOMAIN_FIRST', '96'))
DOMAIN_SECOND = int(os.environ.get('PERCEPTION_DOMAIN_SECOND', '97'))
