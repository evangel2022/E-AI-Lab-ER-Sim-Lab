"""Small shared helpers for P2."""
from __future__ import annotations

import math


def wrap_angle(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi
