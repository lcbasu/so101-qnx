"""Put bridge/ on sys.path so the tests import so101_bridge from the source tree."""

import sys
from pathlib import Path

BRIDGE_DIR = Path(__file__).resolve().parent.parent
if str(BRIDGE_DIR) not in sys.path:
    sys.path.insert(0, str(BRIDGE_DIR))
