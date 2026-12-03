"""Units and size-relative tolerances. The core works in millimetres throughout."""

CM_TO_MM = 10.0
MM_TO_CM = 0.1


def scaled_tolerance(diagonal_mm, relative=1e-5, floor_mm=1e-6):
    """A length tolerance proportional to part size, so a 5 mm part and a 500 mm part
    behave the same. `diagonal_mm` is the part's bounding-box diagonal."""
    if diagonal_mm < 0:
        raise ValueError('diagonal must be non-negative')
    return max(diagonal_mm * relative, floor_mm)
