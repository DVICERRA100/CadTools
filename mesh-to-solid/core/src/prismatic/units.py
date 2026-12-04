"""Units and size-relative tolerances. The core works in millimetres throughout."""

import math

CM_TO_MM = 10.0
MM_TO_CM = 0.1


def scaled_tolerance(diagonal_mm, relative=1e-5, floor_mm=1e-6):
    """A length tolerance proportional to part size, so a 5 mm part and a 500 mm part
    behave the same. `diagonal_mm` is the part's bounding-box diagonal."""
    if not math.isfinite(diagonal_mm) or diagonal_mm < 0:
        raise ValueError('diagonal must be finite and non-negative')
    if not math.isfinite(relative) or relative < 0:
        raise ValueError('relative must be finite and non-negative')
    if not math.isfinite(floor_mm) or floor_mm < 0:
        raise ValueError('floor must be finite and non-negative')
    return max(diagonal_mm * relative, floor_mm)
