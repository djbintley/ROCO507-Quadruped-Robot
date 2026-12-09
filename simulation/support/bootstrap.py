"""Reuse the existing local runtime and small, unchanged legacy utilities."""
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
LEGACY = HERE
sys.path.insert(0, str(LEGACY))
# In a virtual environment prefer its installed NumPy and other packages; use
# the existing simulator package folder only for dependencies not installed there.
if sys.prefix != sys.base_prefix:
    sys.path.append(str(LEGACY / "packages"))
else:
    sys.path.insert(0, str(LEGACY / "packages"))

