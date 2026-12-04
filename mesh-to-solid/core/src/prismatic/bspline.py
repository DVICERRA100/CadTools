"""B-spline basis functions."""

import numpy as np


def basis(knots, degree, x, count):
    """All B-spline basis functions of `degree` at x: only degree + 1 are non-zero, found
    with the usual triangular recurrence (Piegl & Tiller, algorithm A2.2)."""
    row = np.zeros(count)
    span = int(np.clip(np.searchsorted(knots, x, side='right') - 1, degree, count - 1))
    n = [1.0] + [0.0] * degree
    left, right = [0.0] * (degree + 1), [0.0] * (degree + 1)
    for j in range(1, degree + 1):
        left[j] = x - knots[span + 1 - j]
        right[j] = knots[span + j] - x
        saved = 0.0
        for r in range(j):
            denom = right[r + 1] + left[j - r]
            temp = n[r] / denom if denom != 0.0 else 0.0
            n[r] = saved + right[r + 1] * temp
            saved = left[j - r] * temp
        n[j] = saved
    row[span - degree:span + 1] = n
    return row


def basis_many(knots, degree, xs, count):
    """basis() for an array of parameters at once: (len(xs), count)."""
    xs = np.atleast_1d(np.asarray(xs, dtype=float))
    if len(xs) == 0:
        return np.zeros((0, count))
    span = np.clip(np.searchsorted(knots, xs, side='right') - 1, degree, count - 1)
    n = np.zeros((len(xs), degree + 1))
    n[:, 0] = 1.0
    left = np.zeros((len(xs), degree + 1))
    right = np.zeros((len(xs), degree + 1))
    knots = np.asarray(knots)
    for j in range(1, degree + 1):
        left[:, j] = xs - knots[span + 1 - j]
        right[:, j] = knots[span + j] - xs
        saved = np.zeros(len(xs))
        for r in range(j):
            denom = right[:, r + 1] + left[:, j - r]
            temp = np.divide(n[:, r], denom, out=np.zeros_like(denom), where=denom != 0.0)
            n[:, r] = saved + right[:, r + 1] * temp
            saved = left[:, j - r] * temp
        n[:, j] = saved
    out = np.zeros((len(xs), count))
    cols = span[:, None] - degree + np.arange(degree + 1)[None, :]
    np.put_along_axis(out, cols, n, axis=1)
    return out


def basis_and_deriv_many(knots, degree, xs, count):
    """Return (B, dB/dx) each of shape (len(xs), count) for an array of parameters."""
    xs = np.atleast_1d(np.asarray(xs, dtype=float))
    m = len(xs)
    if m == 0:
        return np.zeros((0, count)), np.zeros((0, count))
    knots = np.asarray(knots, dtype=float)
    span = np.clip(np.searchsorted(knots, xs, side='right') - 1, degree, count - 1)
    n = np.zeros((m, degree + 1))
    n[:, 0] = 1.0
    left = np.zeros((m, degree + 1))
    right = np.zeros((m, degree + 1))
    n_prev = None
    for j in range(1, degree + 1):
        if j == degree:
            n_prev = n[:, :degree].copy()
        left[:, j] = xs - knots[span + 1 - j]
        right[:, j] = knots[span + j] - xs
        saved = np.zeros(m)
        for r in range(j):
            denom = right[:, r + 1] + left[:, j - r]
            temp = np.divide(n[:, r], denom, out=np.zeros_like(denom), where=denom != 0.0)
            n[:, r] = saved + right[:, r + 1] * temp
            saved = left[:, j - r] * temp
        n[:, j] = saved
    out = np.zeros((m, count))
    dout = np.zeros((m, count))
    cols = span[:, None] - degree + np.arange(degree + 1)[None, :]
    np.put_along_axis(out, cols, n, axis=1)
    if degree >= 1:
        dn = np.zeros((m, degree + 1))
        for r in range(degree + 1):
            if r > 0:
                denom_l = knots[span + r] - knots[span + r - degree]
                dn[:, r] += degree * np.divide(
                    n_prev[:, r - 1], denom_l, out=np.zeros(m), where=denom_l != 0.0
                )
            if r < degree:
                denom_r = knots[span + r + 1] - knots[span + r + 1 - degree]
                dn[:, r] -= degree * np.divide(
                    n_prev[:, r], denom_r, out=np.zeros(m), where=denom_r != 0.0
                )
        np.put_along_axis(dout, cols, dn, axis=1)
    return out, dout

