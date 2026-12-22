"""Shared setup for the host tests."""
import sys
from pathlib import Path

# Ensure host/ is on sys.path so project imports work
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
