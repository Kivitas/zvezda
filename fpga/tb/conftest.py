"""Make ``golden``, ``common`` and ``zvezda`` importable by pytest and by the simulator process.

The cocotb runner passes ``sys.path`` to the simulator as PYTHONPATH, so this covers both sides.
"""
import sys
from pathlib import Path

_TB = Path(__file__).resolve().parent
for _p in (_TB, _TB.parent, _TB.parent.parent / "core"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))
