import sys
from pathlib import Path

# The modules are run from src/ (python -m ...), so the tests import them the same way.
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
