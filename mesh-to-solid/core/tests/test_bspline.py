import numpy as np
import pytest

from prismatic.bspline import basis, basis_many
from prismatic.topology import Spline


def test_basis_partition_of_unity_and_matches_basis_many():
    knots = np.array([0.0, 0.0, 0.0, 0.0, 0.25, 0.5, 0.75, 1.0, 1.0, 1.0, 1.0])
    degree, count = 3, 7
    xs = np.linspace(0.0, 1.0, 41)
    many = basis_many(knots, degree, xs, count)
    assert many.shape == (len(xs), count)
    assert np.allclose(many.sum(axis=1), 1.0, atol=1e-14)
    assert (many >= -1e-15).all()
    for i, x in enumerate(xs):
        single = basis(knots, degree, float(x), count)
        assert np.allclose(single, many[i], atol=1e-14)
    # Clamped endpoints interpolate first and last control points.
    assert many[0, 0] == pytest.approx(1.0)
    assert many[-1, -1] == pytest.approx(1.0)


def test_basis_repeated_interior_knots_zero_over_zero():
    # Multiplicity 3 at u = 0.5 triggers 0/0 terms in Cox-de Boor recurrence.
    knots = np.array([0.0, 0.0, 0.0, 0.0, 0.5, 0.5, 0.5, 1.0, 1.0, 1.0, 1.0])
    degree, count = 3, 7
    xs = np.array([0.0, 0.25, 0.5, 0.75, 1.0])
    many = basis_many(knots, degree, xs, count)
    assert np.isfinite(many).all()
    assert np.allclose(many.sum(axis=1), 1.0, atol=1e-14)
    for i, x in enumerate(xs):
        row = basis(knots, degree, float(x), count)
        assert np.isfinite(row).all()
        assert np.allclose(row, many[i], atol=1e-14)


def test_basis_many_scalar_and_empty_and_spline_at_scalar():
    knots = np.array([0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0])
    ctrl = np.array([[0.0, 0.0, 0.0], [1.0, 2.0, 0.0], [2.0, 2.0, 0.0], [3.0, 0.0, 0.0]])
    row = basis_many(knots, 3, 0.5, 4)
    assert row.shape == (1, 4)
    assert np.allclose(row[0], basis(knots, 3, 0.5, 4))

    empty = basis_many(knots, 3, np.array([]), 4)
    assert empty.shape == (0, 4)

    sp = Spline(ctrl, 3, knots)
    pt = sp.at(0.5)
    assert pt.shape == (1, 3)
    assert np.allclose(pt, sp.at(np.array([0.5])))
